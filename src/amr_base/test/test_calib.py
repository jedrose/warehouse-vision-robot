import itertools
import math

import pytest

from amr_base import calib_math as cm
from amr_base.core import parse_axes, remap

G = 9.80665


def orientations():
    """All 24 ways an IMU can sit with its axes along the robot's (right-handed only)."""
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1, -1), repeat=3):
            # robot axis k = signs[k] * sensor axis perm[k]
            m = [[0] * 3 for _ in range(3)]
            for k in range(3):
                m[k][perm[k]] = signs[k]
            det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                   - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                   + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
            if det == 1:
                yield perm, signs


def robot_to_sensor(vec, perm, signs):
    raw = [0.0, 0.0, 0.0]
    for k in range(3):
        raw[perm[k]] = vec[k] * signs[k]
    return raw


@pytest.mark.parametrize("perm,signs", list(orientations()))
def test_find_imu_axes_every_orientation(perm, signs):
    tilt = math.radians(8)
    level = robot_to_sensor([0.05, -0.03, G], perm, signs)                     # a little noise
    up = robot_to_sensor([G * math.sin(tilt), 0.02, G * math.cos(tilt)], perm, signs)
    spec = cm.find_imu_axes(level, up)
    axes = parse_axes(spec)
    got = remap(robot_to_sensor([1.0, 2.0, 3.0], perm, signs), axes)
    assert got == pytest.approx([1.0, 2.0, 3.0])


def test_imu_axes_needs_a_real_tilt_and_gravity():
    with pytest.raises(ValueError, match="Lift it more"):
        cm.find_imu_axes([0, 0, G], [0.1, 0, G])
    with pytest.raises(ValueError, match="gravity"):
        cm.find_imu_axes([0.1, 0.2, 0.3], [0.1, 0.2, 0.3])


def test_unbase_undoes_remap():
    axes = parse_axes("y,-z,x")
    raw = [0.3, -1.2, 9.7]
    assert cm.unbase(remap(raw, axes), axes) == pytest.approx(raw)


def test_track_from_spins():
    r, track = 0.065, 0.27
    yaw = 4 * math.pi
    d = yaw * track / 2 / r                      # wheel angle each side for that yaw
    spins = [(-d, d, yaw), (d * 1.02, -d * 1.02, -yaw * 1.02)]
    assert cm.track_from_spins(spins, r) == pytest.approx(track)
    with pytest.raises(ValueError, match="disagree"):
        cm.track_from_spins([(d, -d, yaw)], r)


def test_radius_from_straight():
    assert cm.radius_from_straight(15.0, 15.4, 1.0) == pytest.approx(1.0 / 15.2)
    with pytest.raises(ValueError):
        cm.radius_from_straight(0.1, 0.1, 1.0)


def test_side_angles_by_name_and_order():
    names = ["fl_wheel_joint", "rl_wheel_joint", "fr_wheel_joint", "rr_wheel_joint"]
    assert cm.side_angles(names, [1, 3, 5, 7]) == (2, 6)
    assert cm.side_angles(list(reversed(names)), [7, 5, 3, 1]) == (2, 6)


def test_forward_range():
    n = 720
    inc = 2 * math.pi / n
    ranges = [3.0] * n
    for k in range(n):                         # a wall 2.0 m dead ahead (angle 0)
        a = -math.pi + k * inc
        if abs(a) < math.radians(10):
            ranges[k] = 2.0 / math.cos(a)
    assert cm.forward_range(ranges, -math.pi, inc, 0.0) == pytest.approx(2.0, abs=0.005)
    assert cm.forward_range(ranges, -math.pi, inc, math.pi) == pytest.approx(3.0)
    assert cm.forward_range([float("inf")] * n, -math.pi, inc, 0.0) is None


def test_set_yaml_value_keeps_comments():
    with open(__file__.replace("test/test_calib.py", "config/base.yaml")) as f:
        text = f.read()
    out = cm.set_yaml_value(text, "imu_axes", '"y,-z,x"')
    assert 'imu_axes: "y,-z,x"          # base x,y,z' in out
    out = cm.set_yaml_value(out, "track_width", "0.271")
    assert "track_width: 0.271          # m," in out
    assert out.count("\n") == text.count("\n")
    with pytest.raises(KeyError):
        cm.set_yaml_value(text, "nope", "1")
