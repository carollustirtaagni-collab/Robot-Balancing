"""Rekam log balancing + encoder kiri/kanan tiap 1 s, lalu analisis per sesi balancing.
  python tools/record_lr.py 60 t19_nama
Output: logs/<nama>.csv (t,angle,u,speed) dan logs/<nama>_enc.csv (t,encL,encR,zero)."""
import os, re, sys, time, statistics
import serial, serial.tools.list_ports as lp

dur = float(sys.argv[1]) if len(sys.argv) > 1 else 60
name = sys.argv[2] if len(sys.argv) > 2 else "rec"
logs = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs")
port = next((p.device for p in lp.comports() if p.vid == 0x0483), None)
if not port:
    sys.exit("Blackpill tidak terdeteksi")
s = serial.Serial(port, 115200, timeout=0.02)
time.sleep(0.2)
s.reset_input_buffer()

rows, enc, buf = [], [], b""
t0 = time.time()
s.write(b"log\n")
next_q = t0 + 1
while time.time() - t0 < dur:
    try:
        if time.time() >= next_q:
            s.write(b"?\n")
            next_q += 1
        buf += s.read(4096)
    except serial.SerialException:  # USB putus (noise motor / kabel): simpan yang sudah terekam
        print(f"USB terputus di t={time.time() - t0:.1f} s, data sampai titik ini disimpan")
        break
    *lines, buf = buf.split(b"\n")
    now = time.time() - t0
    for ln in lines:
        t = ln.decode(errors="replace").strip()
        m = re.search(r"zero=(-?[\d.]+).*encL=(-?\d+) encR=(-?\d+)", t)
        if m:
            enc.append((now, int(m[2]), int(m[3]), float(m[1])))
            continue
        p = t.split(",")
        if len(p) == 3:
            try:
                rows.append((now,) + tuple(map(float, p)))
            except ValueError:
                pass
try:
    s.write(b"log\n")
except serial.SerialException:
    pass

os.makedirs(logs, exist_ok=True)
with open(os.path.join(logs, name + ".csv"), "w") as f:
    f.write("t,angle,u,speed\n")
    for r in rows:
        f.write("%.3f,%s,%s,%s\n" % r)
with open(os.path.join(logs, name + "_enc.csv"), "w") as f:
    f.write("t,encL,encR,zero\n")
    for e in enc:
        f.write("%.2f,%d,%d,%.2f\n" % e)

# sesi balancing = rentang u != 0 yang berturut-turut (jeda < 0.5 s digabung)
sess, cur, last = [], [], -9
for r in rows:
    if r[2] != 0:
        if r[0] - last > 0.5 and cur:
            sess.append(cur); cur = []
        cur.append(r); last = r[0]
if cur:
    sess.append(cur)
print(f"rekam {dur:.0f} s, {len(rows)} sampel, {len(enc)} bacaan encoder")
for i, se in enumerate(sess, 1):
    a = [r[1] for r in se]
    T = se[-1][0] - se[0][0]
    if T < 1:
        continue
    m = statistics.mean(a)
    print(f"\nSESI {i}: t={se[0][0]:.1f}-{se[-1][0]:.1f} s ({T:.1f} s), akhir sudut {a[-1]:+.1f}")
    for w0 in range(0, int(T) + 1, 5):
        seg = [r for r in se if w0 <= r[0] - se[0][0] < w0 + 5]
        if len(seg) < 20:
            continue
        aa = [r[1] for r in seg]
        mm = statistics.mean(aa)
        zc = sum(1 for x, y in zip(aa, aa[1:]) if (x - mm) * (y - mm) < 0)
        segT = seg[-1][0] - seg[0][0] or 1
        sp = statistics.mean(r[3] for r in seg)
        print(f"  +{w0:2d}-{w0+5:2d}s sudut mean {mm:+.2f} sd {statistics.pstdev(aa):.2f} rng {min(aa):+.1f}..{max(aa):+.1f}"
              f"  osc {zc/2/segT:.1f}Hz  speed {sp:+.2f}  |u|max {max(abs(r[2]) for r in seg):.0f}")
    e = [x for x in enc if se[0][0] <= x[0] <= se[-1][0]]
    if len(e) >= 2:
        dl, dr = e[-1][1] - e[0][1], e[-1][2] - e[0][2]
        print(f"  encoder: kiri {dl:+d}  kanan {dr:+d}  selisih {dl-dr:+d}  zero {e[0][3]:+.2f}")
