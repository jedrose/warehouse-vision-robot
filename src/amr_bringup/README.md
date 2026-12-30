# amr_bringup

The robot model, one launch file to bring the whole robot up, and LiDAR mapping with slam_toolbox.

```
map -> odom                (slam_toolbox)
odom -> base_footprint     (amr_base, wheel odometry + gyro heading)
base_footprint -> base_link -> fl/rl/fr/rr wheels, laser, imu_link, drive_board   (robot_state_publisher, from the URDF)
```

| Launch | What it starts |
|---|---|
| `description.launch.py` | robot model only (`fake_joints:=true` fakes the wheel angles) |
| `bringup.launch.py` | model + amr_base + RPLIDAR + Foxglove bridge |
| `slam.launch.py` | bringup + slam_toolbox mapping |

Launch arguments: `pico_port` (default /dev/ttyACM0), `lidar_port` (/dev/ttyUSB0), `lidar` (true), `lidar_launch` (rplidar.launch.py), `foxglove` (true), and on slam.launch.py `slam_params`.

## Install

Build the workspace as shown in the [main README](../../README.md#getting-started). That also installs the LiDAR driver, slam_toolbox and the Foxglove bridge.

**Recommended: stable port names.** Otherwise the Pico and LiDAR can swap `/dev/tty*` names between boots:

```
sudo cp ~/amr_ws/src/amr_bringup/udev/99-amr.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/amr_pico /dev/rplidar          # after replugging both
```

Then add `pico_port:=/dev/amr_pico lidar_port:=/dev/rplidar` to the launch commands below.

## Start it automatically on boot

Once the robot is on the chassis you don't want a terminal tied up running the launch. This makes `bringup.launch.py` (with the stable port names above) start every time the Pi boots:

```
bash ~/amr_ws/src/amr_bringup/systemd/install_autostart.sh
```

It never arms the motors by itself, so you still SSH in and call the arm service. Day to day:

| What | Command |
|---|---|
| Watch its output (what used to be the launch window) | `journalctl -u amr-bringup -f` |
| Stop it (needed before `amr_bench.py` or `slam.launch.py`, which want the same ports) | `sudo systemctl stop amr-bringup` |
| Start it again | `sudo systemctl start amr-bringup` |
| After a `git pull` or `colcon build` | `sudo systemctl restart amr-bringup` |
| Turn auto-start off for good | `bash ~/amr_ws/src/amr_bringup/systemd/install_autostart.sh --remove` |

It waits up to 30 s for `/dev/amr_pico` and `/dev/rplidar`, picks up any `export ROS_...` lines from `~/.bashrc` (such as `ROS_DOMAIN_ID`) so your terminals can see its topics, and restarts itself 5 s after a crash.

## Watch it from the laptop (Foxglove)

1. Install the [Foxglove](https://foxglove.dev/download) desktop app on the laptop and sign in.
2. On the Pi, `bringup.launch.py` and `slam.launch.py` both start the bridge on port 8765.
3. In Foxglove: Open connection > Foxglove WebSocket > `ws://<pi-address>:8765`.
4. Add a **3D** panel. Set the display frame to `base_footprint` for now, and `map` once SLAM is running. Turn on `/scan`, `/tf` and `/map`. If the robot model doesn't appear, add a URDF layer in the panel settings using the `/robot_description` topic.

### Drive it from Foxglove

The bridge lets Foxglove publish and call services too, so you can drive without a keyboard terminal:

1. Add a **Call Service** panel: service `/amr_base/arm`, request `{}`, button text "Arm". Add a second one for `/amr_base/disarm`.
2. Add a **Teleop** panel. In its settings set the topic to `/cmd_vel` and the **publish rate to 10 Hz** (the default is too slow: amr_base stops the wheels when `cmd_vel` is older than 0.5 s). Up/down = `linear-x` 0.2 / -0.2, left/right = `angular-z` 0.6 / -0.6.
3. Optional: a **Plot** panel with `/battery.voltage`, and a **Raw Messages** panel on `/amr_base/state`.

Hold an arrow to drive, the same as holding a key in teleop_twist_keyboard. Then use the layout menu to save it, so it comes back next time.

## First test: LiDAR + model (no drive board needed)

```
ros2 launch amr_bringup bringup.launch.py
ros2 run joint_state_publisher joint_state_publisher      # 2nd terminal, only while the drive board isn't connected
```

amr_base will log that it can't open the Pico port and keep retrying. That's fine.

**Check the LiDAR direction.** Put a box about half a metre in front of the robot's flat (front) end. In Foxglove with the frame set to `base_footprint`, its scan points should be in front of the model. If they show up behind, set `lidar_yaw` to `${pi}` in `urdf/amr.urdf.xacro`, then rebuild and relaunch.

## Make a map

1. Robot at its starting spot, e-stop released.
2. `ros2 launch amr_bringup slam.launch.py`
3. Second terminal: `ros2 service call /amr_base/arm std_srvs/srv/Trigger`
4. Third terminal: `ros2 run teleop_twist_keyboard teleop_twist_keyboard`. Press **z about 8 times first**: teleop starts at 0.5 m/s, and about 0.2 m/s maps far better with the A1's 7 Hz scans. Turn slowly too.
5. Drive the area slowly, overlap where you've been, and finish back at the start so slam_toolbox can close the loop. Watch the map fill in on Foxglove.
6. Save it:
   ```
   mkdir -p ~/maps
   ros2 run nav2_map_server map_saver_cli -f ~/maps/warehouse
   ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$HOME/maps/warehouse'}"
   ```
   The first command gives `warehouse.pgm` + `warehouse.yaml` (for Nav2). The second saves the pose graph so you can extend the map later.
7. Copy it to the laptop: `scp <user>@<pi-address>:~/maps/warehouse.* .`

## Things to measure (edit urdf/amr.urdf.xacro)

Everything marked MEASURE is an estimate from the chassis specs.

| Property | Default | What |
|---|---|---|
| `track_width` | 0.200 | left-right wheel centres. **Keep it equal to `track_width` in amr_base's base.yaml** |
| `wheelbase` | 0.180 | front-rear axle centres |
| `wheel_width` | 0.055 | tyre width (looks only) |
| `deck_height` | 0.110 | ground to deck top |
| `lidar_x`, `lidar_z` | 0.075, 0.190 | LiDAR head centre from the robot centre / scan plane height from the ground |
| `lidar_yaw` | 0.0 | `${pi}` if the scan is backwards (see above) |

## Keep tall parts out of the scan

The LiDAR sees anything on the robot that reaches its scan plane (about 19 cm off the ground). slam_toolbox ignores hits closer than 15 cm, but the e-stop mushroom at the back is farther than that. If it sticks up into the plane, it shows as a permanent blob behind the robot. Keep the e-stop and anything else tall below the LiDAR head, or raise the LiDAR riser a bit.
