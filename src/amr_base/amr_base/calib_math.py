"""Math for the calibration tool (no ROS imports), so it can be unit-tested on a PC."""
import math
import re
import statistics

AXIS_NAMES = "xyz"


def unbase(vec, axes):
    """Undo core.remap: a vector published in the robot frame back to the raw sensor axes.

    axes is core.parse_axes(imu_axes): for robot x, y, z, the (sensor index, sign) it came from.
    """
    raw = [0.0, 0.0, 0.0]
    for k, (i, s) in enumerate(axes):
        raw[i] = vec[k] * s
    return raw


def mean_vec(samples):
    n = len(samples)
    if n == 0:
        raise ValueError("no IMU samples (is the robot software running?)")
    return [sum(s[k] for s in samples) / n for k in range(3)]


def _fmt(i, s):
    return ("-" if s < 0 else "") + AXIS_NAMES[i]


def find_imu_axes(level, front_up, min_g=7.0, min_tilt=0.8):
    """Works out imu_axes from two still accelerometer averages in raw sensor axes (m/s^2).

    level:    robot flat on the floor. The axis reading about +-9.8 points up/down: robot z.
    front_up: front end lifted a few cm. The other axis that changed most is robot x
              (nose up tips the robot's +x towards the sky, so that reading goes up).
    Robot y = z cross x. Returns e.g. "y,-z,x" (robot x, y, z in sensor axes).
    """
    mags = [abs(a) for a in level]
    zi = max(range(3), key=lambda i: mags[i])
    if mags[zi] < min_g:
        raise ValueError(f"gravity only reads {mags[zi]:.1f} m/s^2 on any axis. Is the IMU working?")
    zs = 1 if level[zi] > 0 else -1
    delta = [b - a for a, b in zip(level, front_up)]
    xi = max((i for i in range(3) if i != zi), key=lambda i: abs(delta[i]))
    if abs(delta[xi]) < min_tilt:
        raise ValueError(f"lifting the front only changed the readings by {abs(delta[xi]):.2f} m/s^2. "
                         "Lift it more (about 3-5 cm) and hold it still.")
    xs = 1 if delta[xi] > 0 else -1
    ex = [0, 0, 0]
    ex[xi] = xs
    ez = [0, 0, 0]
    ez[zi] = zs
    ey = [ez[1] * ex[2] - ez[2] * ex[1], ez[2] * ex[0] - ez[0] * ex[2], ez[0] * ex[1] - ez[1] * ex[0]]
    yi = next(i for i in range(3) if ey[i] != 0)
    return f"{_fmt(xi, xs)},{_fmt(yi, ey[yi])},{_fmt(zi, zs)}"


def side_angles(names, positions):
    """Left and right wheel angle (rad, average of the two wheels per side) from a JointState."""
    idx = {}
    for i, n in enumerate(names):
        for key in ("fl", "rl", "fr", "rr"):
            if n.startswith(key):
                idx[key] = i
    if len(idx) == 4:
        p = [positions[idx[k]] for k in ("fl", "rl", "fr", "rr")]
    else:
        p = list(positions[:4])   # driver order is FL, RL, FR, RR
    return (p[0] + p[1]) / 2.0, (p[2] + p[3]) / 2.0


def track_from_spins(spins, wheel_radius):
    """Effective track width from in-place spins.

    spins: list of (d_left_rad, d_right_rad, yaw_rad) per spin, yaw from the gyro.
    For skid-steer this comes out wider than the tape-measured track, because the wheels
    scrub sideways while turning. That's expected, and it's the number odometry needs.
    """
    num = den = 0.0
    for dl, dr, yaw in spins:
        diff = wheel_radius * (dr - dl)
        if abs(yaw) < 1.0:
            raise ValueError("the robot barely turned")
        if diff * yaw <= 0:
            raise ValueError("the wheels and the gyro disagree on which way it spun. "
                             "Check imu_axes (run 'calibrate imu') and the motor direction flags.")
        num += abs(diff)
        den += abs(yaw)
    return num / den


def radius_from_straight(d_left, d_right, real_dist):
    """Wheel radius from a straight drive: real distance / average wheel angle."""
    ang = (d_left + d_right) / 2.0
    if ang <= 0.5:
        raise ValueError("the wheels barely turned (or turned backwards)")
    return real_dist / ang


def forward_range(ranges, angle_min, angle_increment, center, half_width=math.radians(3.0),
                  rmin=0.15, rmax=8.0):
    """Median LiDAR range in a narrow cone around `center` (rad, laser frame). None if no hits."""
    hits = []
    for k, r in enumerate(ranges):
        a = angle_min + k * angle_increment
        d = math.atan2(math.sin(a - center), math.cos(a - center))
        if abs(d) <= half_width and rmin < r < rmax and math.isfinite(r):
            hits.append(r)
    return statistics.median(hits) if len(hits) >= 3 else None


def set_yaml_value(text, key, value):
    """Replaces 'key: old  # comment' with 'key: value  # comment' in a params file. Raises if missing."""
    pat = re.compile(r"^(\s*" + re.escape(key) + r":\s*)([^#\n]*?)(\s*(#.*)?)$", re.M)
    if not pat.search(text):
        raise KeyError(key)
    return pat.sub(lambda m: m.group(1) + value + m.group(3), text, count=1)
