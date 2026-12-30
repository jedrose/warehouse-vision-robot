"""ROS2 node for the AMR drive board.

Subscribes:  cmd_vel (geometry_msgs/Twist)
Publishes:   odom (nav_msgs/Odometry) + TF odom -> base_footprint
             imu/data_raw (sensor_msgs/Imu, gyro + accel, no orientation)
             joint_states (sensor_msgs/JointState, 4 wheels)
             battery (sensor_msgs/BatteryState)
             ~/state (std_msgs/String: DISARMED / ARMED / ESTOP / FAULT / DISCONNECTED)
             diagnostics (diagnostic_msgs/DiagnosticArray, 1 Hz)
Services:    ~/arm, ~/disarm, ~/reset_odom, ~/gyro_cal (std_srvs/Trigger)

Safety: the node never re-arms by itself after an e-stop or fault. Call ~/arm.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.executors import ExternalShutdownException

from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, BatteryState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from tf2_ros import TransformBroadcaster

from amr_base.core import BaseCore, decode_flags, yaw_to_quat

BIG = 1e6  # "don't trust this axis" covariance


def diag6(*d):
    """6x6 row-major covariance with the given diagonal (all floats, which rclpy insists on)."""
    m = [0.0] * 36
    for i, v in enumerate(d):
        m[i * 7] = float(v)
    return m


POSE_COV = diag6(0.01, 0.01, BIG, BIG, BIG, 0.05)
TWIST_COV = diag6(0.005, 0.005, BIG, BIG, BIG, 0.02)


class BaseNode(Node):
    def __init__(self):
        super().__init__("amr_base")
        p = {
            "port": "/dev/ttyACM0",
            "wheel_radius": 0.065,
            "track_width": 0.20,
            "counts_per_rev": 1320.0,
            "max_wheel_rad_s": 20.0,
            "cmd_timeout": 0.5,
            "heading_source": "imu",
            "imu_axes": "x,y,z",
            "publish_tf": True,
            "odom_frame": "odom",
            "base_frame": "base_footprint",
            "imu_frame": "imu_link",
            "wheel_joints": ["fl_wheel_joint", "rl_wheel_joint", "fr_wheel_joint", "rr_wheel_joint"],
            "arm_on_start": False,
        }
        for k, v in p.items():
            self.declare_parameter(k, v)

        def g(name):
            return self.get_parameter(name).value

        self.odom_frame, self.base_frame, self.imu_frame = g("odom_frame"), g("base_frame"), g("imu_frame")
        self.publish_tf = bool(g("publish_tf"))
        self.joint_names = list(g("wheel_joints"))
        self.arm_on_start = bool(g("arm_on_start"))
        self._armed_once = False

        self.core = BaseCore(
            port=g("port"), wheel_radius=g("wheel_radius"), track_width=g("track_width"),
            counts_per_rev=g("counts_per_rev"), max_wheel_rad_s=g("max_wheel_rad_s"),
            cmd_timeout=g("cmd_timeout"), heading_source=g("heading_source"),
            imu_axes=g("imu_axes"), log=self._log)

        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.imu_pub = self.create_publisher(Imu, "imu/data_raw", 10)
        self.joint_pub = self.create_publisher(JointState, "joint_states", 10)
        self.batt_pub = self.create_publisher(BatteryState, "battery", 10)
        # latched, so anything that subscribes later (e.g. the calibrate tool) gets the current state
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, "~/state", latched)
        self.diag_pub = self.create_publisher(DiagnosticArray, "diagnostics", 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self._last_state = None

        self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
        self.create_service(Trigger, "~/arm", self._srv_arm)
        self.create_service(Trigger, "~/disarm", self._srv_disarm)
        self.create_service(Trigger, "~/reset_odom", self._srv_reset_odom)
        self.create_service(Trigger, "~/gyro_cal", self._srv_gyro_cal)

        self.core.on_odom = self._pub_odom
        self.core.on_imu = self._pub_imu
        self.core.on_joints = self._pub_joints
        self.core.on_status = self._pub_status
        self.core.start()

        self.create_timer(0.05, self.core.tick)       # 20 Hz wheel commands
        self.create_timer(1.0, self._pub_diagnostics)
        if self.arm_on_start:
            self.create_timer(0.5, self._maybe_arm_on_start)
        self.get_logger().info(
            f"amr_base up: port {g('port')}, wheel r {g('wheel_radius')} m, track {g('track_width')} m, "
            f"heading from {g('heading_source')}. Call ~/arm to enable the motors.")

    # ------------------------------------------------------------ logging bridge
    def _log(self, level, msg):
        lg = self.get_logger()
        {"info": lg.info, "warn": lg.warning, "error": lg.error}.get(level, lg.info)(msg)

    # ------------------------------------------------------------ inputs
    def _on_cmd_vel(self, msg):
        self.core.set_cmd_vel(msg.linear.x, msg.angular.z)

    def _maybe_arm_on_start(self):
        if self._armed_once:
            return
        st = self.core.status["state"]
        if st == "DISARMED":
            ok, reply = self.core.arm()
            self._armed_once = ok
            self.get_logger().info(f"arm_on_start: {reply}")
        elif st in ("ESTOP", "FAULT", "ARMED"):
            self._armed_once = True  # never auto-arm out of an e-stop or fault

    def _srv_arm(self, req, res):
        ok, reply = self.core.arm()
        res.success = ok
        if ok:
            res.message = reply
        elif "LOW_BATT" in reply:
            res.message = f"{reply} (battery under 9.9 V, charge it)"
        else:
            res.message = f"{reply} (e-stop released? battery on?)"
        return res

    def _srv_disarm(self, req, res):
        ok, reply = self.core.disarm()
        res.success, res.message = ok, reply
        return res

    def _srv_reset_odom(self, req, res):
        self.core.reset_odom()
        res.success, res.message = True, "odometry reset to 0,0,0"
        return res

    def _srv_gyro_cal(self, req, res):
        ok, reply = self.core.request("G")
        res.success, res.message = ok, (reply + " (keep the robot still for 1 s)") if ok else reply
        return res

    # ------------------------------------------------------------ outputs
    def _pub_odom(self, x, y, yaw, v, w):
        now = self.get_clock().now().to_msg()
        q = yaw_to_quat(yaw)
        o = Odometry()
        o.header.stamp = now
        o.header.frame_id = self.odom_frame
        o.child_frame_id = self.base_frame
        o.pose.pose.position.x = x
        o.pose.pose.position.y = y
        o.pose.pose.orientation.x, o.pose.pose.orientation.y = q[0], q[1]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = q[2], q[3]
        o.pose.covariance = POSE_COV
        o.twist.twist.linear.x = v
        o.twist.twist.angular.z = w
        o.twist.covariance = TWIST_COV
        self.odom_pub.publish(o)
        if self.tf:
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.rotation.x, t.transform.rotation.y = q[0], q[1]
            t.transform.rotation.z, t.transform.rotation.w = q[2], q[3]
            self.tf.sendTransform(t)

    def _pub_imu(self, gyro, accel):
        m = Imu()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.imu_frame
        m.orientation_covariance[0] = -1.0  # no orientation estimate
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gyro
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = accel
        m.angular_velocity_covariance = [3e-4, 0.0, 0.0, 0.0, 3e-4, 0.0, 0.0, 0.0, 3e-4]
        m.linear_acceleration_covariance = [1e-2, 0.0, 0.0, 0.0, 1e-2, 0.0, 0.0, 0.0, 1e-2]
        self.imu_pub.publish(m)

    def _pub_joints(self, pos, vel):
        j = JointState()
        j.header.stamp = self.get_clock().now().to_msg()
        j.name = self.joint_names
        j.position = [float(x) for x in pos]
        j.velocity = [float(x) for x in vel]
        self.joint_pub.publish(j)

    def _pub_status(self, st):
        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.voltage = st["vbat"]
        b.present = st["vbat"] > 6.0
        b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        cell = st["vbat"] / 3.0  # 3S pack, rough linear estimate 3.3 V..4.2 V per cell
        b.percentage = float(min(1.0, max(0.0, (cell - 3.3) / 0.9))) if b.present else float("nan")
        self.batt_pub.publish(b)
        if st["state"] != self._last_state:
            self._last_state = st["state"]
            self.state_pub.publish(String(data=st["state"]))

    def _pub_diagnostics(self):
        st = dict(self.core.status)
        d = DiagnosticStatus()
        d.name = "amr_base: drive board"
        d.hardware_id = self.core.port
        state = st["state"]
        flags = decode_flags(st["flags"])
        if state in ("FAULT", "DISCONNECTED", "UNKNOWN"):
            d.level = DiagnosticStatus.ERROR
        elif state == "ESTOP" or "LOW_BATT" in flags:
            d.level = DiagnosticStatus.WARN
        else:
            d.level = DiagnosticStatus.OK
        d.message = state + (" LOW_BATT" if "LOW_BATT" in flags else "")
        vals = {"state": state, "vbat": f"{st['vbat']:.2f}", "vmot": f"{st['vmot']:.2f}",
                "current_A": " ".join(f"{a:.2f}" for a in st["amps"]), "flags": " ".join(flags) or "-",
                "encoder_errors": str(st["enc_err"]), "odom_x": f"{self.core.x:.3f}",
                "odom_y": f"{self.core.y:.3f}", "odom_yaw_deg": f"{math.degrees(self.core.yaw):.1f}"}
        d.values = [KeyValue(key=k, value=v) for k, v in vals.items()]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [d]
        self.diag_pub.publish(arr)

    def destroy_node(self):
        self.core.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BaseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
