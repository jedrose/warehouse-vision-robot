"""ROS-free core of the AMR base driver.

Talks to the Pico 2 drive firmware over USB serial, turns body velocity commands into
wheel speeds, and integrates wheel odometry (with IMU yaw rate for heading). The ROS node
(base_node.py) is a thin wrapper around this class, so all of this can be tested
without ROS against the firmware simulator.
"""
import math
import threading
import time

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None

WHEELS = ("FL", "RL", "FR", "RR")
FLAG_NAMES = {
    0x0001: "CMD_TIMEOUT", 0x0002: "LOW_BATT", 0x0004: "NFAULT", 0x0008: "NO_VMOT",
    0x0010: "IMU_OK", 0x0020: "ADS_OK", 0x0040: "OPEN_LOOP", 0x0080: "CFG_FLASH",
    0x0100: "GYRO_CAL",
}


def decode_flags(v):
    return [n for b, n in FLAG_NAMES.items() if v & b]


def parse_axes(spec):
    """'x,y,z' / 'z,-x,y' -> [(sensor_index, sign)] for base-frame x, y, z."""
    out = []
    parts = [p.strip().lower() for p in spec.split(",")]
    if len(parts) != 3:
        raise ValueError(f"imu_axes needs 3 entries, got {spec!r}")
    for p in parts:
        sign = -1.0 if p.startswith("-") else 1.0
        axis = p.lstrip("+-")
        if axis not in ("x", "y", "z"):
            raise ValueError(f"bad axis {p!r} in imu_axes")
        out.append(("xyz".index(axis), sign))
    if sorted(i for i, _ in out) != [0, 1, 2]:
        raise ValueError(f"imu_axes must use x, y and z once each: {spec!r}")
    return out


def remap(vec, axes):
    return [vec[i] * s for i, s in axes]


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def wheel_targets(v, w, radius, track, max_wheel):
    """Body (v m/s, w rad/s) -> (left, right) wheel rad/s, scaled down together if over the limit."""
    left = (v - w * track / 2.0) / radius
    right = (v + w * track / 2.0) / radius
    peak = max(abs(left), abs(right))
    if peak > max_wheel > 0:
        k = max_wheel / peak
        left *= k
        right *= k
    return left, right


class BaseCore:
    def __init__(self, port="/dev/ttyACM0", wheel_radius=0.065, track_width=0.20,
                 counts_per_rev=1320.0, max_wheel_rad_s=20.0, cmd_timeout=0.5,
                 heading_source="imu", imu_axes="x,y,z", log=None):
        self.port = port
        self.r = float(wheel_radius)
        self.track = float(track_width)
        self.cpr = float(counts_per_rev)
        self.max_wheel = float(max_wheel_rad_s)
        self.cmd_timeout = float(cmd_timeout)
        self.heading_source = heading_source
        self.axes = parse_axes(imu_axes)
        self.log = log or (lambda level, msg: print(f"[{level}] {msg}"))

        # callbacks, set by the ROS wrapper (called from the reader thread)
        self.on_odom = None      # (x, y, yaw, v, w)
        self.on_imu = None       # (gyro[3], accel[3]) in base frame
        self.on_joints = None    # (pos[4] rad, vel[4] rad/s)
        self.on_status = None    # (dict)
        self.on_event = None     # (str)

        self.lock = threading.Lock()
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self.wheel_pos = [0.0] * 4
        self.wheel_vel = [0.0] * 4
        self.last_counts = None
        self.last_t_ms = None
        self.gyro = [0.0, 0.0, 0.0]
        self.accel = [0.0, 0.0, 0.0]
        self.imu_time = 0.0
        self.status = {"state": "UNKNOWN", "vbat": 0.0, "vmot": 0.0, "amps": [0.0] * 4,
                       "flags": 0, "enc_err": 0}
        self.status_time = 0.0
        self.cmd = (0.0, 0.0)
        self.cmd_time = 0.0
        self.zero_ticks = 0

        self._ser = None
        self._running = False
        self._thread = None
        self._waiters = []
        self._write_lock = threading.Lock()

    # ------------------------------------------------------------ serial plumbing
    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def stop(self):
        try:
            if self.connected():
                self.send("S")
                self.send("D")
                time.sleep(0.05)
        except Exception:
            pass
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass

    def connected(self):
        return self._ser is not None and self._ser.is_open

    def _open(self):
        try:
            self._ser = serial.Serial(self.port, 115200, timeout=0.05)
            self.last_counts = None
            self.log("info", f"connected to drive board on {self.port}")
            return True
        except (serial.SerialException, OSError) as e:
            self._ser = None
            self.log("warn", f"can't open {self.port}: {e} (retrying)")
            return False

    def _reader(self):
        buf = b""
        while self._running:
            if not self.connected():
                if not self._open():
                    time.sleep(1.0)
                    continue
            try:
                chunk = self._ser.read(1024)
            except (serial.SerialException, OSError) as e:
                self.log("error", f"serial error: {e}")
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
                with self.lock:
                    self.status["state"] = "DISCONNECTED"
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                if line:
                    try:
                        self.handle_line(line)
                    except Exception as e:  # never let one bad line kill the reader
                        self.log("warn", f"bad line {line!r}: {e}")

    def send(self, line):
        if not self.connected():
            return False
        try:
            with self._write_lock:
                self._ser.write((line + "\n").encode())
            return True
        except (serial.SerialException, OSError):
            return False

    def request(self, cmd, timeout=0.5):
        """Send a command that replies OK/ERR. Returns (ok, reply_line)."""
        op = cmd.strip()[:1].upper()
        ev = threading.Event()
        slot = {"op": op, "ev": ev, "reply": None}
        with self.lock:
            self._waiters.append(slot)
        if not self.send(cmd):
            with self.lock:
                self._waiters.remove(slot)
            return False, "not connected"
        ev.wait(timeout)
        with self.lock:
            if slot in self._waiters:
                self._waiters.remove(slot)
        reply = slot["reply"]
        if reply is None:
            return False, "no reply"
        return reply.startswith("OK"), reply

    # ------------------------------------------------------------ commands
    def set_cmd_vel(self, v, w):
        with self.lock:
            self.cmd = (float(v), float(w))
            self.cmd_time = time.monotonic()

    def tick(self):
        """Call at ~20 Hz. Streams wheel targets while armed (keeps the firmware watchdog fed)."""
        with self.lock:
            state = self.status["state"]
            fresh = (time.monotonic() - self.cmd_time) < self.cmd_timeout
            v, w = self.cmd if fresh else (0.0, 0.0)
        if state != "ARMED":
            return
        left, right = wheel_targets(v, w, self.r, self.track, self.max_wheel)
        if left == 0.0 and right == 0.0:
            if self.zero_ticks <= 0:
                return  # already told the board to stop; don't spam zeros forever
            self.zero_ticks -= 1
        else:
            self.zero_ticks = 5  # after moving, send a few explicit zeros when the command ends
        self.send(f"V {left:.3f} {right:.3f}")

    def arm(self):
        ok, reply = self.request("A")
        if ok:
            with self.lock:
                self.status["state"] = "ARMED"
                self.cmd = (0.0, 0.0)   # never resume an old command after arming
        return ok, reply

    def disarm(self):
        return self.request("D")

    def reset_odom(self):
        with self.lock:
            self.x = self.y = self.yaw = 0.0

    # ------------------------------------------------------------ telemetry
    def handle_line(self, line):
        tag, _, rest = line.partition(" ")
        if tag == "ENC":
            self._on_enc(rest.split())
        elif tag == "IMU":
            p = [float(x) for x in rest.split()[1:7]]
            gyro, accel = remap(p[0:3], self.axes), remap(p[3:6], self.axes)
            with self.lock:
                self.gyro, self.accel = gyro, accel
                self.imu_time = time.monotonic()
            if self.on_imu:
                self.on_imu(gyro, accel)
        elif tag == "STS":
            p = rest.split()
            st = {"state": p[1], "vbat": float(p[2]), "vmot": float(p[3]),
                  "amps": [float(x) for x in p[4:8]], "flags": int(p[8], 16), "enc_err": int(p[9])}
            with self.lock:
                prev = self.status["state"]
                self.status = st
                self.status_time = time.monotonic()
            if prev != st["state"]:
                self.log("info", f"drive board state: {prev} -> {st['state']}")
            if self.on_status:
                self.on_status(st)
        elif tag in ("OK", "ERR"):
            op = rest[:1].upper() if tag == "OK" else None
            with self.lock:
                for slot in list(self._waiters):
                    # NOT_ARMED only ever answers V/P, so it can't be the reply to A/D/G
                    if (tag == "ERR" and "NOT_ARMED" not in line) or slot["op"] == op:
                        slot["reply"] = line
                        slot["ev"].set()
                        self._waiters.remove(slot)
                        break
            if tag == "ERR" and "NOT_ARMED" not in line:
                self.log("warn", f"drive board: {line}")
        elif tag == "EVT":
            self._on_evt(rest)

    def _on_evt(self, what):
        msgs = {
            "ESTOP": ("warn", "E-STOP: motor power cut. Release the button, then call the arm service."),
            "FAULT": ("error", "DRIVER FAULT (stall, short or overheat). Fix it, then call the arm service."),
            "TIMEOUT": ("warn", "no drive commands for 500 ms, wheels stopped"),
            "VMOT_OK": ("info", "motor power is back. Motors stay off until you call the arm service."),
        }
        if what.startswith("BOOT"):
            with self.lock:
                self.last_counts = None  # firmware restarted: counts went back to 0
                self.status["state"] = "DISARMED"
            self.log("warn", f"drive board booted ({what})")
        elif what.startswith("BATT_CUTOFF"):
            with self.lock:
                self.status["state"] = "DISARMED"
                self.cmd = (0.0, 0.0)
            self.log("error", "BATTERY LOW: motors cut off (under 9.6 V). Charge the battery. "
                              "The board and Pi still draw from it, so unplug it if you're done.")
        elif what.startswith("STALL"):
            wheel = what.split()[1] if len(what.split()) > 1 else "?"
            with self.lock:
                self.status["state"] = "FAULT"
                self.cmd = (0.0, 0.0)
            self.log("error", f"STALL on {wheel}: it was pushing hard but its encoder read ~0 or "
                              f"the wrong way, so all motors stopped. Check the {wheel} encoder "
                              f"wires and that the wheel isn't jammed, then call the arm service.")
        elif what.split()[0] in msgs:
            level, msg = msgs[what.split()[0]]
            if what.startswith(("ESTOP", "FAULT")):
                with self.lock:
                    self.status["state"] = what.split()[0]
                    self.cmd = (0.0, 0.0)
            self.log(level, msg)
        if self.on_event:
            self.on_event(what)

    def _on_enc(self, p):
        t_ms = int(p[0])
        counts = [int(x) for x in p[1:5]]
        vel = [float(x) for x in p[5:9]]
        k = 2.0 * math.pi / self.cpr
        with self.lock:
            prev, prev_t = self.last_counts, self.last_t_ms
            self.last_counts, self.last_t_ms = counts, t_ms
            self.wheel_vel = vel
            if prev is None or prev_t is None:
                return
            dt = (t_ms - prev_t) / 1000.0
            d = [(c - pc) * k for c, pc in zip(counts, prev)]
            # firmware reboot, counts reset (R) or a stall in the stream: re-baseline, don't integrate
            limit = (self.max_wheel * 2.0 + 5.0) * max(dt, 0.02)
            if dt <= 0 or dt > 1.0 or any(abs(x) > limit for x in d):
                return
            for i in range(4):
                self.wheel_pos[i] += d[i]
            dl = self.r * (d[0] + d[1]) / 2.0
            dr = self.r * (d[2] + d[3]) / 2.0
            ds = (dl + dr) / 2.0
            imu_ok = self.heading_source == "imu" and (time.monotonic() - self.imu_time) < 0.2
            if imu_ok:
                dyaw = self.gyro[2] * dt
                self.w = self.gyro[2]
            else:
                dyaw = (dr - dl) / self.track
                self.w = self.r * ((vel[2] + vel[3]) - (vel[0] + vel[1])) / 2.0 / self.track
            mid = self.yaw + dyaw / 2.0
            self.x += ds * math.cos(mid)
            self.y += ds * math.sin(mid)
            self.yaw = math.atan2(math.sin(self.yaw + dyaw), math.cos(self.yaw + dyaw))
            self.v = self.r * (vel[0] + vel[1] + vel[2] + vel[3]) / 4.0
            out = (self.x, self.y, self.yaw, self.v, self.w)
            joints = (list(self.wheel_pos), list(vel))
        if self.on_odom:
            self.on_odom(*out)
        if self.on_joints:
            self.on_joints(*joints)
