"""Tunggu board reset (port hilang lalu muncul lagi, maks 5 menit), kirim parameter, lalu rekam.
  python tools/wait_reset_then.py 75 t23_nama "kp 50" "kd 1.8" ...
"""
import os, subprocess, sys, time
import serial, serial.tools.list_ports as lp

dur, name, cmds = sys.argv[1], sys.argv[2], sys.argv[3:]
here = os.path.dirname(os.path.abspath(__file__))


def present():
    return any(p.vid == 0x0483 for p in lp.comports())


t0 = time.time()
gone = not present()
while time.time() - t0 < 300:
    if not present():
        gone = True
    elif gone:
        break
    time.sleep(0.2)
else:
    sys.exit("timeout: board tidak reset dalam 5 menit")
print(f"board terdeteksi lagi setelah {time.time() - t0:.0f} s", flush=True)

# tunggu sampai firmware merespons (setup menunggu kalibrasi gyro: robot harus tidur & diam)
end = time.time() + 120
while time.time() < end:
    try:
        r = subprocess.run([sys.executable, os.path.join(here, "tune.py"), *cmds],
                           capture_output=True, text=True, timeout=20)
        if "kp=" in r.stdout:
            print(r.stdout.strip().splitlines()[-1], flush=True)
            break
    except Exception:
        pass
    time.sleep(1)
else:
    sys.exit("firmware tidak merespons")
subprocess.run([sys.executable, os.path.join(here, "record_lr.py"), dur, name])
