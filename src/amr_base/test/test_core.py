"""Unit tests for the ROS-free core (no ROS or hardware needed): python3 -m pytest test/"""
import math
import time

import pytest

from amr_base.core import BaseCore, parse_axes, remap, wheel_targets, yaw_to_quat

R, TRACK, CPR = 0.065, 0.20, 1320.0


def counts(rad):
    return int(round(rad / (2 * math.pi) * CPR))


def test_wheel_targets_straight_and_spin():
    l, r = wheel_targets(0.26, 0.0, R, TRACK, 20.0)
    assert l == pytest.approx(4.0) and r == pytest.approx(4.0)
    l, r = wheel_targets(0.0, 1.0, R, TRACK, 20.0)
    assert l == pytest.approx(-0.1 / R) and r == pytest.approx(0.1 / R)


def test_wheel_targets_scale_keeps_curvature():
    l, r = wheel_targets(2.0, 4.0, R, TRACK, 20.0)
    assert max(abs(l), abs(r)) == pytest.approx(20.0)
    l0, r0 = wheel_targets(2.0, 4.0, R, TRACK, 1e9)
    assert l / r == pytest.approx(l0 / r0)


def test_axes_parse_and_remap():
    ax = parse_axes("y,-x,z")
    assert remap([1.0, 2.0, 3.0], ax) == [2.0, -1.0, 3.0]
    for bad in ("x,y", "x,x,z", "x,y,w"):
        with pytest.raises(ValueError):
            parse_axes(bad)


def test_quat():
    q = yaw_to_quat(math.pi / 2)
    assert q[2] == pytest.approx(math.sqrt(0.5)) and q[3] == pytest.approx(math.sqrt(0.5))


def feed_straight(core, dist, steps=50):
    rad = dist / R
    for k in range(steps + 1):
        c = counts(rad * k / steps)
        core.handle_line(f"ENC {1000 + 20 * k} {c} {c} {c} {c} 1.0 1.0 1.0 1.0")


def test_odometry_straight_wheels():
    core = BaseCore(heading_source="wheels", track_width=TRACK)
    feed_straight(core, 1.0)
    assert core.x == pytest.approx(1.0, abs=0.002) and abs(core.y) < 1e-6 and abs(core.yaw) < 1e-6


def test_odometry_spin_wheels():
    core = BaseCore(heading_source="wheels", track_width=TRACK)
    arc = (math.pi / 2) * TRACK / 2  # each side travels this far for a 90 deg spin
    rad = arc / R
    for k in range(51):
        c = counts(rad * k / 50)
        core.handle_line(f"ENC {1000 + 20 * k} {-c} {-c} {c} {c} 0 0 0 0")
    assert core.yaw == pytest.approx(math.pi / 2, abs=0.01)
    assert abs(core.x) < 1e-3 and abs(core.y) < 1e-3


def test_odometry_imu_heading():
    core = BaseCore(heading_source="imu", track_width=TRACK)
    core.handle_line("ENC 1000 0 0 0 0 0 0 0 0")
    for k in range(1, 51):  # wheels say straight, gyro says turning 0.5 rad/s for 1 s
        core.handle_line("IMU 0 0 0 0.5 0 0 9.8")
        c = counts(0.5 / R * k / 50)
        core.handle_line(f"ENC {1000 + 20 * k} {c} {c} {c} {c} 0 0 0 0")
    assert core.yaw == pytest.approx(0.5, abs=0.02)


def test_reboot_and_reset_do_not_jump_pose():
    core = BaseCore(heading_source="wheels")
    feed_straight(core, 0.5)
    x = core.x
    core.handle_line("EVT BOOT 0.1.0")
    core.handle_line("ENC 50 0 0 0 0 0 0 0 0")       # counts restarted at 0
    core.handle_line("ENC 70 3 3 3 3 0 0 0 0")
    assert core.x == pytest.approx(x + 3 / CPR * 2 * math.pi * R, abs=1e-6)
    core.handle_line("ENC 90 900000 900000 900000 900000 0 0 0 0")  # absurd jump: ignored
    assert core.x == pytest.approx(x + 3 / CPR * 2 * math.pi * R, abs=1e-6)


def test_status_and_estop_event():
    core = BaseCore()
    core.handle_line("STS 100 ARMED 12.30 12.29 0.10 0.10 0.10 0.10 0x0030 0")
    assert core.status["state"] == "ARMED" and core.status["vbat"] == pytest.approx(12.3)
    core.set_cmd_vel(0.3, 0.0)
    core.handle_line("EVT ESTOP")
    assert core.status["state"] == "ESTOP" and core.cmd == (0.0, 0.0)


def test_stall_event():
    core = BaseCore()
    logs = []
    core.log = lambda level, msg: logs.append((level, msg))
    core.handle_line("STS 100 ARMED 12.30 12.29 0.10 0.10 0.10 0.10 0x0030 0")
    core.set_cmd_vel(0.3, 0.0)
    core.handle_line("EVT STALL RL")
    assert core.status["state"] == "FAULT" and core.cmd == (0.0, 0.0)
    assert logs[-1][0] == "error" and "RL" in logs[-1][1]


def test_battery_cutoff_event():
    core = BaseCore()
    logs = []
    core.log = lambda level, msg: logs.append((level, msg))
    core.handle_line("STS 100 ARMED 9.50 9.49 0.10 0.10 0.10 0.10 0x0032 0")
    core.set_cmd_vel(0.3, 0.0)
    core.handle_line("EVT BATT_CUTOFF")
    assert core.status["state"] == "DISARMED" and core.cmd == (0.0, 0.0)
    assert logs[-1][0] == "error" and "BATTERY" in logs[-1][1]


def test_tick_only_sends_when_armed():
    core = BaseCore()
    sent = []
    core.send = lambda line: sent.append(line) or True
    core.set_cmd_vel(0.26, 0.0)
    core.tick()
    assert sent == []                       # state unknown/disarmed: nothing sent
    core.status["state"] = "ARMED"
    core.tick()
    assert sent[-1] == "V 4.000 4.000"
    core.cmd_time = time.monotonic() - 1.0  # stale cmd_vel
    for _ in range(10):
        core.tick()
    zeros = [s for s in sent if s == "V 0.000 0.000"]
    assert len(zeros) == 5                  # a few explicit zeros, then quiet
