#!/usr/bin/env python3
"""Bench tool for the AMR drive board (Pico 2 firmware).

Run on the Pi with the Pico plugged in over USB. Put the robot on blocks
(wheels off the ground) for everything except `monitor`.

  python3 amr_bench.py monitor              live status (state, volts, wheels, gyro x y z)
  python3 amr_bench.py dircheck             find the right motor/encoder direction flags
  python3 amr_bench.py spin FL 250 2        raw PWM on one wheel (-1000..1000) for N s
  python3 amr_bench.py vel 5 5 3            closed-loop wheel speed test (rad/s) for N s
  python3 amr_bench.py estop                guided e-stop latch test
  python3 amr_bench.py tune 30 100 60 27    set gains kp ki ks kv (add --save to keep)
  python3 amr_bench.py send "?"             send any command and print replies

Needs pyserial:  sudo apt install python3-serial
"""
import argparse
import sys
import threading
import time
from collections import deque

try:
    import serial
except ImportError:
    sys.exit("pyserial missing: sudo apt install python3-serial")

WHEELS = ["FL", "RL", "FR", "RR"]
FLAG_NAMES = {
    0x0001: "CMD_TIMEOUT", 0x0002: "LOW_BATT", 0x0004: "NFAULT", 0x0008: "NO_VMOT",
    0x0010: "IMU_OK", 0x0020: "ADS_OK", 0x0040: "OPEN_LOOP", 0x0080: "CFG_FLASH",
    0x0100: "GYRO_CAL",
}


def decode_flags(v):
    return " ".join(n for b, n in FLAG_NAMES.items() if v & b) or "-"


class Board:
    def __init__(self, port, verbose=False):
        try:
            self.ser = serial.Serial(port, 115200, timeout=0.1)
        except serial.SerialException as e:
            sys.exit(f"can't open {port}: {e}\nIs the Pico plugged in? Try: ls /dev/ttyACM*")
        self.verbose = verbose
        self.latest = {}
        self.events = deque(maxlen=200)
        self.lock = threading.Lock()
        self.running = True
        self.t = threading.Thread(target=self._reader, daemon=True)
        self.t.start()
        time.sleep(0.3)

    def _reader(self):
        buf = b""
        while self.running:
            try:
                buf += self.ser.read(512)
            except serial.SerialException:
                print("\nserial port went away")
                self.running = False
                return
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                if not line:
                    continue
                tag = line.split(" ", 1)[0]
                with self.lock:
                    if tag in ("ENC", "IMU", "STS", "CTL"):
                        self.latest[tag] = line.split()
                    else:
                        self.events.append((time.time(), line))
                        if self.verbose or tag in ("EVT", "ERR"):
                            print(f"  < {line}")

    def send(self, cmd):
        self.ser.write((cmd + "\n").encode())

    def wait_for(self, prefix, timeout=1.0, since=None):
        since = since or time.time()
        end = time.time() + timeout
        while time.time() < end:
            with self.lock:
                for t, line in self.events:
                    if t >= since - 0.05 and line.startswith(prefix):
                        return line
            time.sleep(0.01)
        return None

    def cmd(self, cmd, expect="OK", timeout=1.0):
        t = time.time()
        self.send(cmd)
        ok = self.wait_for(expect, timeout, since=t)
        err = self.wait_for("ERR", 0.01, since=t)
        return ok, err

    # parsed views ------------------------------------------------------
    def status(self):
        with self.lock:
            s = self.latest.get("STS")
        if not s:
            return None
        return {"state": s[2], "vbat": float(s[3]), "vmot": float(s[4]),
                "amps": [float(x) for x in s[5:9]], "flags": int(s[9], 16), "enc_err": int(s[10])}

    def enc(self):
        with self.lock:
            e = self.latest.get("ENC")
        if not e:
            return None
        return [int(x) for x in e[2:6]], [float(x) for x in e[6:10]]

    def imu(self):
        with self.lock:
            m = self.latest.get("IMU")
        return [float(x) for x in m[2:8]] if m else None

    def ctl(self):
        with self.lock:
            c = self.latest.get("CTL")
        return ([float(x) for x in c[2:6]], [float(x) for x in c[6:10]]) if c else None

    def arm(self):
        ok, err = self.cmd("A")
        if not ok:
            st = self.status()
            why = err or "no reply"
            extra = f" (VBAT {st['vbat']:.2f} V, VMOT {st['vmot']:.2f} V)" if st else ""
            raise SystemExit(f"arm failed: {why}{extra}. Battery on? E-stop released?")

    def safe_stop(self):
        try:
            self.send("S")
            self.send("D")
            time.sleep(0.1)
        except Exception:
            pass

    def hold(self, cmd, secs, every=0.1, on_tick=None):
        """Send cmd every 100 ms for secs (keeps the firmware watchdog fed)."""
        end = time.time() + secs
        while time.time() < end and self.running:
            self.send(cmd)
            if on_tick:
                on_tick()
            time.sleep(every)

    def close(self):
        self.safe_stop()
        self.running = False
        time.sleep(0.15)
        self.ser.close()


def need_status(b):
    for _ in range(20):
        if b.status():
            return b.status()
        time.sleep(0.1)
    sys.exit("no STS lines from the board. Is the firmware flashed?")


# ---------------------------------------------------------------- commands
def cmd_monitor(b, a):
    need_status(b)
    print("Ctrl-C to quit.\n")
    while True:
        st, e, m = b.status(), b.enc(), b.imu()
        line = f"{st['state']:<8} VBAT {st['vbat']:5.2f} V  VMOT {st['vmot']:5.2f} V  "
        line += "I " + " ".join(f"{x:4.2f}" for x in st["amps"]) + " A  "
        if e:
            line += "cnt " + " ".join(f"{c:7d}" for c in e[0]) + "  w " + " ".join(f"{v:6.2f}" for v in e[1])
        if m:
            line += f"  gyro {m[0]:+.2f} {m[1]:+.2f} {m[2]:+.2f}"
        line += f"  [{decode_flags(st['flags'])}] enc_err {st['enc_err']}"
        print("\r" + line + "   ", end="", flush=True)
        time.sleep(0.2)


def cmd_dircheck(b, a):
    need_status(b)
    print("Wheels must be OFF THE GROUND. Each wheel spins briefly at low power.\n")
    b.send("?")
    time.sleep(0.3)
    cfg = None
    for _, line in list(b.events):
        if line.startswith("CFG motor_inv"):
            p = line.split()
            cfg = ([int(x) for x in p[2:6]], [int(x) for x in p[7:11]])
    if not cfg:
        sys.exit("couldn't read config")
    motor_inv, enc_inv = cfg
    new_m, new_e = list(motor_inv), list(enc_inv)
    b.arm()
    for i, name in enumerate(WHEELS):
        input(f"[{name}] press Enter, then watch the {name} wheel...")
        b.send("R")
        time.sleep(0.1)
        duty = [0, 0, 0, 0]
        duty[i] = a.duty
        start = b.enc()[0][i]
        b.hold("P " + " ".join(str(d) for d in duty), 1.0)
        b.send("S")
        time.sleep(0.4)
        delta = b.enc()[0][i] - start
        ans = input(f"[{name}] did it spin FORWARD (the way the robot drives forward)? [y/n] ").strip().lower()
        fwd = ans.startswith("y")
        if not fwd:
            new_m[i] ^= 1
        if abs(delta) < 20:
            print(f"  !! {name} encoder barely moved ({delta} counts). Check that motor's cable.")
        elif (delta > 0) != fwd:
            new_e[i] ^= 1
        print(f"  {name}: counts {delta:+d} -> motor_inv {new_m[i]}  enc_inv {new_e[i]}")
    b.cmd("D")
    print(f"\nmotor_inv {motor_inv} -> {new_m}\nenc_inv   {enc_inv} -> {new_e}")
    if (new_m, new_e) == (motor_inv, enc_inv):
        print("Already correct, nothing to change.")
        return
    b.cmd("I " + " ".join(map(str, new_m)))
    b.cmd("E " + " ".join(map(str, new_e)))
    if input("Save to flash? [y/n] ").strip().lower().startswith("y"):
        ok, err = b.cmd("W")
        print("saved" if ok else f"save failed: {err}")
    else:
        print("Applied until the next reboot (not saved).")


def cmd_spin(b, a):
    need_status(b)
    i = WHEELS.index(a.wheel.upper())
    duty = [0, 0, 0, 0]
    duty[i] = max(-1000, min(1000, a.duty))
    b.arm()
    b.send("R")

    def tick():
        e, st = b.enc(), b.status()
        if e and st:
            print(f"\r  {a.wheel.upper()} cnt {e[0][i]:7d}  w {e[1][i]:6.2f} rad/s  I {st['amps'][i]:.2f} A   ",
                  end="", flush=True)

    b.hold("P " + " ".join(str(d) for d in duty), a.secs, on_tick=tick)
    print()


def cmd_vel(b, a):
    need_status(b)
    b.arm()
    print("   t   " + "  ".join(f"{w}: tgt  meas  duty" for w in WHEELS))
    t0 = time.time()

    def tick():
        e, c = b.enc(), b.ctl()
        if e and c:
            row = f"{time.time() - t0:5.1f} "
            for i in range(4):
                row += f"  {c[0][i]:5.2f} {e[1][i]:5.2f} {c[1][i]:5.0f}"
            print(row)

    b.hold(f"V {a.left} {a.right}", a.secs, on_tick=tick)
    b.send("S")


def cmd_estop(b, a):
    need_status(b)
    print("E-stop latch test. Wheels OFF THE GROUND.")
    b.arm()
    stop = threading.Event()

    def driver():
        while not stop.is_set():
            b.send("V 2 2")
            time.sleep(0.1)

    th = threading.Thread(target=driver, daemon=True)
    th.start()
    time.sleep(1.0)
    t = time.time()
    print(">>> Wheels should be turning. PRESS the e-stop now.")
    if not b.wait_for("EVT ESTOP", 30, since=t):
        stop.set()
        sys.exit("FAIL: no EVT ESTOP within 30 s. Is the e-stop wired to J2?")
    print("  ESTOP seen. Drivers are asleep.")
    t = time.time()
    print(">>> Now RELEASE the e-stop (the Pi keeps sending drive commands).")
    if not b.wait_for("EVT VMOT_OK", 30, since=t):
        stop.set()
        sys.exit("FAIL: motor rail never came back")
    time.sleep(2.0)
    st, e = b.status(), b.enc()
    moving = any(abs(v) > 0.2 for v in e[1])
    stop.set()
    th.join()
    if st["state"] == "ESTOP" and not moving:
        print("PASS: still latched and wheels stayed stopped after release.")
    else:
        print(f"FAIL: state {st['state']}, wheel speeds {e[1]}")
    b.cmd("D")


def cmd_tune(b, a):
    ok, err = b.cmd(f"K {a.kp} {a.ki} {a.ks} {a.kv}")
    print("gains set" if ok else f"failed: {err}")
    if ok and a.save:
        ok, err = b.cmd("W")
        print("saved to flash" if ok else f"save failed: {err}")


def cmd_send(b, a):
    t = time.time()
    b.send(a.text)
    time.sleep(a.wait)
    with b.lock:
        for tt, line in b.events:
            if tt >= t - 0.05:
                print(line)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", default="/dev/ttyACM0")
    p.add_argument("-v", "--verbose", action="store_true", help="print every non-telemetry line")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("monitor")
    d = sub.add_parser("dircheck")
    d.add_argument("--duty", type=int, default=250)
    s = sub.add_parser("spin")
    s.add_argument("wheel", choices=WHEELS + [w.lower() for w in WHEELS])
    s.add_argument("duty", type=int)
    s.add_argument("secs", type=float)
    v = sub.add_parser("vel")
    v.add_argument("left", type=float)
    v.add_argument("right", type=float)
    v.add_argument("secs", type=float)
    sub.add_parser("estop")
    t = sub.add_parser("tune")
    for k in ("kp", "ki", "ks", "kv"):
        t.add_argument(k, type=float)
    t.add_argument("--save", action="store_true")
    r = sub.add_parser("send")
    r.add_argument("text")
    r.add_argument("--wait", type=float, default=1.0)
    a = p.parse_args()

    b = Board(a.port, a.verbose)
    try:
        {"monitor": cmd_monitor, "dircheck": cmd_dircheck, "spin": cmd_spin, "vel": cmd_vel,
         "estop": cmd_estop, "tune": cmd_tune, "send": cmd_send}[a.cmd](b, a)
    except KeyboardInterrupt:
        print("\nstopping")
    finally:
        b.close()


if __name__ == "__main__":
    main()
