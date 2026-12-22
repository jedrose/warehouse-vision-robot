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

1. **IMU axes.** The GY-521 plugs into a vertical socket, so it probably stands on its edge and its z axis isn't pointing up. Run `python3 amr_bench.py monitor` (node stopped) and do three slow hand motions. For each one, note which gyro number (x, y or z) moves and whether it goes + or -:
   - spin the robot counter-clockwise, seen from above: that axis is the robot's **z**
   - tip the nose down: that axis is the robot's **y**
   - roll it so the left side lifts: that axis is the robot's **x**

   Then `imu_axes` is "x-entry,y-entry,z-entry", with a minus wherever the reading went negative. Example: the spin moved gyro x negative, nose-down moved z positive, and the roll moved y positive, so use `imu_axes: "y,z,-x"`. Heading only needs the z entry right; the other two matter later for robot_localization.
2. **Wheel radius.** Drive straight about 2 m with teleop and tape-measure it. New radius = 0.065 x measured / odom x.
3. **Track width.** Set `heading_source: wheels`, spin in place 3 full turns (watch a tape mark on the floor), and compare with the odom yaw. New track = 0.20 x odom turns / real turns. Skid-steer's effective track is usually wider than the tape measure says. Then switch back to `heading_source: imu`.

## Tests

`python3 -m pytest test` covers kinematics, odometry, IMU remapping, reboot handling and the command logic, with no ROS or hardware needed.
