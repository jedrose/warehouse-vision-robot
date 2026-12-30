# amr_base

ROS 2 Jazzy driver for the drive board (Pico 2 firmware in [`firmware/`](../../firmware)). It turns `/cmd_vel` into wheel speeds and publishes odometry, IMU and battery data.

| | Topic / service | Type |
|---|---|---|
| in | `cmd_vel` | geometry_msgs/Twist (linear.x m/s, angular.z rad/s) |
| out | `odom` + TF `odom -> base_footprint` | nav_msgs/Odometry, 50 Hz |
| out | `imu/data_raw` | sensor_msgs/Imu (gyro + accel, no orientation), 50 Hz |
| out | `joint_states` | sensor_msgs/JointState, 4 wheels |
| out | `battery` | sensor_msgs/BatteryState, 10 Hz |
| out | `amr_base/state` | std_msgs/String: DISARMED, ARMED, ESTOP, FAULT, DISCONNECTED |
| out | `diagnostics` | diagnostic_msgs/DiagnosticArray, 1 Hz |
| srv | `amr_base/arm`, `amr_base/disarm`, `amr_base/reset_odom`, `amr_base/gyro_cal` | std_srvs/Trigger |

**Safety:** the node never re-arms on its own after an e-stop or driver fault. Release the button, then call `amr_base/arm`. `cmd_vel` older than 0.5 s stops the wheels, and the firmware has its own 500 ms watchdog behind that.

## Install

Build the workspace as shown in the [main README](../../README.md#getting-started).

## Run

For the full robot (model + LiDAR + mapping) use `amr_bringup` instead. To run just the base:

```
ros2 launch amr_base base.launch.py
ros2 service call /amr_base/arm std_srvs/srv/Trigger        # second terminal
ros2 run teleop_twist_keyboard teleop_twist_keyboard        # third terminal; press z a few times to slow down
```

Useful checks: `ros2 topic echo /amr_base/state`, `ros2 topic hz /odom`, `ros2 run rqt_robot_monitor rqt_robot_monitor`.

Only one program can hold the serial port, so stop the node before running `amr_bench.py`.

## Parameters (config/base.yaml)

Keep decimal points on numbers: ROS treats `1` as an int and rejects it for a float parameter.

| Param | Default | Notes |
|---|---|---|
| `port` | /dev/ttyACM0 | Pico's USB serial |
| `wheel_radius` | 0.065 | m |
| `track_width` | 0.20 | m, **placeholder: measure it** |
| `counts_per_rev` | 1320.0 | firmware decodes 4x |
| `max_wheel_rad_s` | 20.0 | wheel commands scale down together past this, so turns keep their shape |
| `cmd_timeout` | 0.5 | s |
| `heading_source` | imu | `imu` (gyro z) or `wheels`. Use imu: skid-steer wheels slip when turning |
| `imu_axes` | "x,y,z" | which sensor axis is the robot's x, y, z (see below) |
| `base_frame` | base_footprint | root of the robot model in amr_bringup |
| `publish_tf` | true | turn off once robot_localization publishes odom -> base_footprint |
| `arm_on_start` | false | true = arm once at startup only, never out of an e-stop |

## Calibration (do these once, in order)

With the robot on the floor and the robot software running (auto-start service or `bringup.launch.py`), run these from a second terminal. Each one asks before it moves and before it saves the result into `config/base.yaml`. Ctrl+C or the e-stop stops it.

```
ros2 run amr_base calibrate imu        # which way the GY-521 sits -> imu_axes (no motors)
ros2 run amr_base calibrate straight   # drives ~1 m forward -> wheel_radius
ros2 run amr_base calibrate spin       # 2 turns each way in place -> track_width
```

1. **imu** reads gravity with the robot flat, then with the front lifted 3-5 cm (a book under the front wheels), and works out `imu_axes` from that.
2. **straight** measures the real distance with the LiDAR if there's a wall or box 1.5-4 m straight ahead, otherwise it asks you to tape-measure how far the front axle moved. New radius = real distance / wheel angle.
3. **spin** compares the gyro's rotation with the wheels' and gives the *effective* track width. It comes out wider than the tape-measured spacing because skid-steer wheels scrub sideways in a turn, and it's the number odometry needs. Keep the URDF's `track_width` as the real measured spacing (it only draws the model). Run `straight` before `spin`, since spin uses the wheel radius.

Restart the robot software after saving (`sudo systemctl restart amr-bringup`). The math is in `amr_base/calib_math.py` and covered by `test/test_calib.py`, including all 24 ways the IMU can be mounted.

## Tests

`python3 -m pytest test` covers kinematics, odometry, IMU remapping, reboot handling, the command logic and the calibration math, with no ROS or hardware needed.
