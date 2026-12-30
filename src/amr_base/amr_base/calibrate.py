"""Calibration helper for the real robot. Run it while the robot software is running
(the auto-start service, bringup.launch.py or base.launch.py), robot on the floor.

  ros2 run amr_base calibrate imu        which way the IMU sits    -> imu_axes
  ros2 run amr_base calibrate straight   wheel size                -> wheel_radius
  ros2 run amr_base calibrate spin       effective wheel spacing   -> track_width

Do them in that order. Each one asks before moving and before saving to
~/amr_ws/src/amr_base/config/base.yaml. Ctrl+C or the e-stop stops it at any time.
"""
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import Twist
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from amr_base.core import parse_axes
from amr_base import calib_math as cm

PARAMS = os.path.expanduser("~/amr_ws/src/amr_base/config/base.yaml")
INSTALLED = os.path.expanduser("~/amr_ws/install/amr_base/share/amr_base/config/base.yaml")


class Calib(Node):
    def __init__(self):
        super().__init__("amr_calibrate")
        self.lock = threading.Lock()
        self.imu = []            # (t, gyro[3], accel[3]) in the robot frame (current imu_axes)
        self.joints = None       # (names, positions)
        self.scan = None
        self.state = "UNKNOWN"
        self.create_subscription(Imu, "imu/data_raw", self._imu, qos_profile_sensor_data)
        self.create_subscription(JointState, "joint_states", self._joints, 10)
        self.create_subscription(LaserScan, "scan", self._scan, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "amr_base/state", self._state, latched)
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self.arm_cli = self.create_client(Trigger, "amr_base/arm")
        self.param_cli = self.create_client(GetParameters, "amr_base/get_parameters")

    # ---------------------------------------------------------------- subscriptions
    def _imu(self, m):
        g = [m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z]
        a = [m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]
        with self.lock:
            self.imu.append((time.monotonic(), g, a))
            if len(self.imu) > 5000:
                del self.imu[:1000]

    def _joints(self, m):
        with self.lock:
            self.joints = (list(m.name), list(m.position))

    def _scan(self, m):
        with self.lock:
            self.scan = m

    def _state(self, m):
        with self.lock:
            self.state = m.data

    # ---------------------------------------------------------------- helpers
    def call(self, cli, req, timeout=5.0):
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < timeout:
            time.sleep(0.02)
        return fut.result() if fut.done() else None

    def base_params(self):
        req = GetParameters.Request()
        req.names = ["imu_axes", "wheel_radius", "track_width", "heading_source"]
        res = self.call(self.param_cli, req)
        if res is None:
            sys.exit("Can't reach amr_base. Is the robot software running? "
                     "(journalctl -u amr-bringup -f, or start bringup.launch.py)")
        v = res.values
        return {"imu_axes": v[0].string_value, "wheel_radius": v[1].double_value,
                "track_width": v[2].double_value, "heading_source": v[3].string_value}

    def imu_since(self, t):
        with self.lock:
            return [s for s in self.imu if s[0] >= t]

    def still_accel(self, secs=2.0):
        t = time.monotonic()
        time.sleep(secs)
        samples = self.imu_since(t)
        if len(samples) < 20:
            sys.exit("Not getting IMU data on /imu/data_raw. Is the IMU plugged in (IMU_OK)?")
        return cm.mean_vec([s[2] for s in samples]), cm.mean_vec([s[1] for s in samples])

    def sides(self):
        with self.lock:
            j = self.joints
        if j is None:
            sys.exit("No /joint_states from amr_base. Is the Pico connected?")
        return cm.side_angles(*j)

    def get_state(self):
        with self.lock:
            return self.state

    def laser_forward_angle(self):
        """Scan angle (laser frame) that points along the robot's +x, from the URDF via TF."""
        try:
            q = self.tf_buf.lookup_transform("laser", "base_link", Time()).transform.rotation
        except Exception:
            print("(no TF from base_link to laser yet, assuming the LiDAR faces forward)")
            return 0.0
        vx = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        vy = 2.0 * (q.x * q.y + q.w * q.z)
        return math.atan2(vy, vx)

    def ensure_armed(self):
        if self.get_state() == "ARMED":
            return
        if not ask("The motors aren't armed. Arm them now?"):
            sys.exit("Not armed, stopping.")
        res = self.call(self.arm_cli, Trigger.Request())
        if res is None or not res.success:
            sys.exit(f"Arming failed: {res.message if res else 'no reply'}")
        t0 = time.monotonic()
        while self.get_state() != "ARMED" and time.monotonic() - t0 < 2.0:
            time.sleep(0.05)

    def stop(self):
        for _ in range(10):
            self.cmd.publish(Twist())
            time.sleep(0.05)

    def drive(self, lin, ang, done, timeout):
        """Publishes cmd_vel at 20 Hz until done() is true. Stops on timeout or if disarmed."""
        t0 = time.monotonic()
        tw = Twist()
        tw.linear.x, tw.angular.z = float(lin), float(ang)
        try:
            while not done():
                if self.get_state() != "ARMED":
                    self.stop()
                    sys.exit(f"Robot went {self.get_state()} (e-stop, stall or battery?). Stopped.")
                if time.monotonic() - t0 > timeout:
                    self.stop()
                    sys.exit("Took too long, stopped. Is a wheel stuck or slipping?")
                self.cmd.publish(tw)
                time.sleep(0.05)
        finally:
            self.stop()
        time.sleep(1.0)   # let it coast to a stop; keep measuring through it


def ask(q):
    try:
        return input(q + " [y/n] ").strip().lower().startswith("y")
    except EOFError:
        return False


def save(key, value):
    """Offers to write key: value into base.yaml (keeps the comment on the line)."""
    print(f"\n  {key}: {value}")
    if not os.path.exists(PARAMS):
        print(f"  (couldn't find {PARAMS}; put that line in base.yaml yourself)")
        return
    if not ask(f"Save it to {PARAMS}?"):
        print("  Not saved.")
        return
    with open(PARAMS) as f:
        text = f.read()
    with open(PARAMS, "w") as f:
        f.write(cm.set_yaml_value(text, key, value))
    print("  Saved.")
    if not os.path.islink(INSTALLED):
        print("  Then rebuild it: cd ~/amr_ws && colcon build --symlink-install --packages-select amr_base")
    print("  Restart the robot software to use it: sudo systemctl restart amr-bringup "
          "(or Ctrl+C the launch and start it again)")


# ---------------------------------------------------------------- the three calibrations
def do_imu(n):
    p = n.base_params()
    axes = parse_axes(p["imu_axes"])
    print(f"Current imu_axes: \"{p['imu_axes']}\". No motors needed for this one.\n")
    input("1/2  Put the robot flat on the floor and don't touch it. Press Enter...")
    level, gyro_bias = n.still_accel()
    level = cm.unbase(level, axes)
    print(f"     sensor accel x {level[0]:+.2f}  y {level[1]:+.2f}  z {level[2]:+.2f} m/s^2")
    input("2/2  Lift the FRONT (LiDAR end) 3-5 cm, e.g. a book under the front wheels, "
          "and hold it still. Press Enter...")
    up, _ = n.still_accel()
    up = cm.unbase(up, axes)
    print(f"     sensor accel x {up[0]:+.2f}  y {up[1]:+.2f}  z {up[2]:+.2f} m/s^2")
    try:
        spec = cm.find_imu_axes(level, up)
    except ValueError as e:
        sys.exit(f"\n{e}")
    print("\nRobot x (forward), y (left), z (up) come from these sensor axes:")
    save("imu_axes", f'"{spec}"')
    if spec == p["imu_axes"]:
        print("  (That's what it already was.)")


def do_straight(n):
    p = n.base_params()
    r = p["wheel_radius"]
    print(f"Current wheel_radius: {r:.4f} m.")
    print("The robot drives about 1 m forward at 0.15 m/s. It needs a wall or a box straight "
          "ahead, 1.5-4 m away, to measure against with the LiDAR (or a tape measure).")
    if not ask("Clear path ahead and the e-stop in reach?"):
        return
    use_lidar = False
    with n.lock:
        scan = n.scan
    center = n.laser_forward_angle()
    start_range = None
    if scan is not None:
        start_range = cm.forward_range(scan.ranges, scan.angle_min, scan.angle_increment, center)
        if start_range is not None and 1.3 < start_range < 5.0:
            use_lidar = True
            print(f"LiDAR sees something {start_range:.2f} m ahead: using it to measure.")
    if not use_lidar:
        print("No wall 1.3-5 m ahead in the LiDAR, so measure the distance with a tape: "
              "put a mark at the front wheel's axle now.")
        input("Press Enter when the mark is down...")
    n.ensure_armed()
    l0, r0 = n.sides()
    target_ang = 1.0 / r
    n.drive(0.15, 0.0, lambda: sum(n.sides()) / 2 - (l0 + r0) / 2 >= target_ang, timeout=15)
    l1, r1 = n.sides()
    if use_lidar:
        with n.lock:
            scan = n.scan
        end_range = cm.forward_range(scan.ranges, scan.angle_min, scan.angle_increment, center)
        if end_range is None:
            sys.exit("Lost the wall in the LiDAR. Try again with a bigger flat target.")
        real = start_range - end_range
        print(f"LiDAR: {start_range:.3f} m -> {end_range:.3f} m, so it moved {real:.3f} m.")
    else:
        try:
            real = float(input("Measured distance the front axle moved, in metres (e.g. 1.02): "))
        except ValueError:
            sys.exit("Not a number.")
    odom = r * ((l1 - l0) + (r1 - r0)) / 2
    try:
        new_r = cm.radius_from_straight(l1 - l0, r1 - r0, real)
    except ValueError as e:
        sys.exit(str(e))
    print(f"Odometry said {odom:.3f} m. Wheel radius {r:.4f} -> {new_r:.4f} m.")
    if not 0.8 < new_r / r < 1.2:
        print("That's more than 20% off, which is suspicious (wheel slip? wrong target?). "
              "Run it again before saving.")
    save("wheel_radius", f"{new_r:.4f}")


def do_spin(n):
    p = n.base_params()
    r, track = p["wheel_radius"], p["track_width"]
    print(f"Current track_width: {track:.3f} m (wheel_radius {r:.4f} m: run 'straight' first).")
    print("The robot spins in place 2 turns one way, then 2 turns back, slowly. "
          "It needs about 1 m of clear space around it.")
    if not ask("Clear space and the e-stop in reach?"):
        return
    input("Leave it still on the floor for 2 s to measure the gyro offset. Press Enter...")
    _, bias = n.still_accel()
    n.ensure_armed()
    spins = []
    for direction in (1, -1):
        l0, r0 = n.sides()
        t_start = time.monotonic()
        state = {"yaw": 0.0, "last": t_start}

        def turned():
            for t, g, _ in n.imu_since(state["last"]):
                if t > state["last"]:
                    state["yaw"] += (g[2] - bias[2]) * (t - state["last"])
                    state["last"] = t
            return abs(state["yaw"]) >= 2 * 2 * math.pi

        n.drive(0.0, 0.8 * direction, turned, timeout=40)
        turned()   # include the coast-down
        l1, r1 = n.sides()
        spins.append((l1 - l0, r1 - r0, state["yaw"]))
        print(f"  spun {math.degrees(state['yaw']):+.0f} deg (gyro), wheels L {l1 - l0:+.2f} R {r1 - r0:+.2f} rad")
    try:
        new_track = cm.track_from_spins(spins, r)
    except ValueError as e:
        sys.exit(str(e))
    print(f"Effective track width {track:.3f} -> {new_track:.3f} m.")
    print("(Wider than the tape-measured spacing is normal for skid-steer: the wheels scrub sideways.)")
    save("track_width", f"{new_track:.3f}")


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else ""
    jobs = {"imu": do_imu, "straight": do_straight, "spin": do_spin}
    if what not in jobs:
        print(__doc__)
        sys.exit(1)
    rclpy.init()
    n = Calib()
    th = threading.Thread(target=rclpy.spin, args=(n,), daemon=True)
    th.start()
    time.sleep(1.0)   # collect some messages
    try:
        jobs[what](n)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        try:
            n.stop()
        except Exception:
            pass
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
