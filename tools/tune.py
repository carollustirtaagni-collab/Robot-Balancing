"""Alat tuning serial robot balancing (Blackpill F411, USB CDC VID 0483).

  python tools/tune.py "ser" "kp 60" "kd 1" "?"     kirim perintah
  python tools/tune.py "kp 60" --log 15 --name t06  kirim, rekam 15 s ke logs/t06.csv, analisis
  python tools/tune.py --analyze logs/t05.csv       analisis ulang log lama
Tambah --all untuk semua jendela 0,24 s (default: hanya jendela yang terganggu).
"""
import argparse, csv, os, re, statistics, sys, time

LOGS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs")
MM_PER_COUNT = 65 * 3.1416 / 937  # roda 65 mm, ~937 count/putaran (11 PPR x 21.3 x 4) -> perkiraan
DT = 0.02                         # firmware log tiap 4 tick = 20 ms


def open_port():
    import serial, serial.tools.list_ports as lp
    port = next((p.device for p in lp.comports() if p.vid == 0x0483), None)
    if not port:
        sys.exit("Blackpill tidak terdeteksi: colok USB-C (lepas dulu 5V buck dari pin 5V!)")
    s = serial.Serial(port, 115200, timeout=0.02)
    time.sleep(0.2)
    s.reset_input_buffer()
    return s


def read_for(s, sec):
    end, b = time.time() + sec, b""
    while time.time() < end:
        b += s.read(4096)
    return b.decode(errors="replace")


def analyze(rows, show_all=False):
    """rows: list of (angle, u, speed). Return text report."""
    ang, u, spd = ([r[i] for r in rows] for i in range(3))
    dur = len(rows) * DT
    fall = next((i * DT for i, x in enumerate(ang) if abs(x) > 40), None)
    m = statistics.mean(ang)
    zc = sum(1 for x, y in zip(ang, ang[1:]) if (x - m) * (y - m) < 0)
    out = [f"{dur:.1f} s | motor aktif {sum(x != 0 for x in u) * DT:.1f} s | "
           f"jatuh {'t=%.2f s' % fall if fall is not None else 'tidak'}",
           f"sudut mean {m:+.2f} sd {statistics.pstdev(ang):.2f} min {min(ang):+.1f} max {max(ang):+.1f} | "
           f"osilasi ~{zc / 2 / dur:.1f} Hz",
           f"u mean {statistics.mean(u):+.0f} min {min(u):+.0f} max {max(u):+.0f} | "
           f"saturasi {sum(abs(x) >= 1023 for x in u) / len(u):.0%}"]
    pos, P = 0.0, []
    for x in spd:  # speed = count/tick kedua roda; 4 tick per sampel; /2 -> rata-rata roda
        pos += x * 4 / 2 * MM_PER_COUNT
        P.append(pos)
    n = 12
    for i in range(0, len(rows), n):
        a, uu, s = ang[i:i + n], u[i:i + n], spd[i:i + n]
        if show_all or max(map(abs, a)) > 2 or max(map(abs, s)) > 2:
            out.append(f"t={i * DT:5.2f}  sudut {min(a):+6.1f}..{max(a):+6.1f}  u {min(uu):+5.0f}..{max(uu):+5.0f}"
                       f"  speed {min(s):+5.1f}..{max(s):+5.1f}  posisi {P[i + len(a) - 1]:+5.0f} mm")
    out.append(f"posisi akhir {P[-1]:+.0f} mm dari awal")
    return "\n".join(out)


def load_csv(path):
    with open(path) as f:
        return [(float(r["angle"]), float(r["u"]), float(r["speed"])) for r in csv.DictReader(f)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmds", nargs="*")
    ap.add_argument("--log", type=float, default=0)
    ap.add_argument("--name")
    ap.add_argument("--analyze")
    ap.add_argument("--all", action="store_true")
    a = ap.parse_args()

    if a.analyze:
        print(analyze(load_csv(a.analyze), a.all))
        return

    s = open_port()
    for c in a.cmds:
        s.write((c + "\n").encode())
        print(f"> {c}: {read_for(s, 0.35).strip()}")
    if not a.log:
        return
    s.write(b"log\n")
    raw = read_for(s, a.log)
    s.write(b"log\n")
    read_for(s, 0.3)
    rows = []
    for line in raw.splitlines():
        p = line.strip().split(",")
        if len(p) == 3:
            try:
                rows.append(tuple(map(float, p)))
            except ValueError:
                pass
    if not rows:
        sys.exit("tidak ada data log")
    if a.name:
        os.makedirs(LOGS, exist_ok=True)
        path = os.path.join(LOGS, a.name + ".csv")
        with open(path, "w") as f:
            f.write("t,angle,u,speed\n")
            for i, r in enumerate(rows):
                f.write(f"{i * DT:.2f},{r[0]},{r[1]},{r[2]}\n")
        print(f"log: {os.path.normpath(path)}")
    print(analyze(rows, a.all))


if __name__ == "__main__":
    main()
