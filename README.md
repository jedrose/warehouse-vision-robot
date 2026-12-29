# Warehouse Vision Robot

A small four-wheel robot that maps a warehouse with LiDAR. The long-term goal is for it to drive the aisles on its own and scan inventory barcodes.

It runs ROS 2 Jazzy on a Raspberry Pi 5. A custom drive board with a Raspberry Pi Pico 2 handles the motors, encoders and e-stop.

![Drive board, top side](hardware/AMR_DriveBoard_v2/layout/board_top.png)

## Status

The robot hasn't driven on the floor yet, but all four wheels now run under closed-loop speed control on the bench. Last updated December 29, 2026.

| Part | State |
|---|---|
| LiDAR | Working on the Pi, publishing `/scan` at about 7 Hz |
| Drive board | Rev A built and powered up. The 5 V supply (5.22 V with no load), the e-stop and the Pico's 3.3 V all check out. All four motors are wired in and working. It can power the Pi 5 over USB-C (5.0 V at the Pi when idle), but the Pi drops to about 4.85 V and resets under heavy load, so for now the Pi runs from its own charger while a better USB-C cable is tested |
| Firmware | Running on the board. With the wheels off the ground, all four hold a 3 rad/s target (within about 0.3 rad/s), encoders count both ways, and the e-stop test passes (motors stop and stay latched until re-armed). A stall check stops all motors if a wheel is pushing hard but its encoder reads nothing, and a low-battery cutoff stops them below 9.6 V. Direction flags are set with `amr_bench.py dircheck` and saved in the Pico's flash. The MPU6050 IMU is detected and its gyro reads near zero at rest |
| ROS 2 driver, robot model | Running on the Pi: odometry at 50 Hz, LiDAR scans at about 7 Hz, and keyboard driving (`teleop_twist_keyboard`) works with the wheels off the ground. Not driven on the floor yet |
| Mapping (SLAM) | Written, not yet run on the robot |
| Autonomous navigation (Nav2) | Not started |
| Barcode scanning | Not started |

## How it fits together

```mermaid
flowchart LR
    laptop[Laptop: teleop, Foxglove] <-->|Wi-Fi| pi
    lidar[RPLIDAR A1M8] -->|USB| pi[Raspberry Pi 5: ROS 2]
    pi <-->|USB serial| pico[Pico 2 on the drive board]
    imu[MPU6050 IMU] --> pico
    pico --> drivers[4x DRV8874] --> motors[4 gearmotors]
    motors -->|encoders| pico
```

The Pi sends left and right wheel speeds. The Pico holds those speeds and reports encoder counts, IMU readings and battery voltage. The Pi turns that into odometry and uses it with the LiDAR to build a map.

The e-stop cuts motor power in hardware. Releasing it does not restart the motors: they stay off until the Pi arms the board again.

## What's in the repo

| Folder | Contents |
|---|---|
| [`firmware/`](firmware) | Pico 2 firmware, serial protocol, bench test tool, PC simulation |
| [`src/amr_base/`](src/amr_base) | ROS 2 driver: `cmd_vel` in, odometry, IMU and battery out |
| [`src/amr_bringup/`](src/amr_bringup) | Robot model, launch files, SLAM mapping |
| [`hardware/AMR_DriveBoard_v2/`](hardware/AMR_DriveBoard_v2) | KiCad project and fabrication files for the drive board |

## Main parts

- Raspberry Pi 5 (8 GB), Ubuntu 24.04
- XiaoR Geek DIFF chassis: four XR520Y gearmotors (1:30, with encoders) and 130 mm wheels
- RPLIDAR A1M8
- GY-521 (MPU6050) IMU
- 3S Li-ion battery with a 20 A BMS
- Normally closed e-stop button

## Getting started

1. **Board:** order and assemble it from the [hardware README](hardware/AMR_DriveBoard_v2/README.md).
2. **Firmware:** flash the Pico and follow the bring-up steps in the [firmware README](firmware/README.md). Keep the wheels off the ground.
3. **ROS 2:** with [Jazzy](https://docs.ros.org/en/jazzy/Installation.html) installed on the Pi, clone this repo and build it:

   ```bash
   git clone https://github.com/jedrose/warehouse-vision-robot.git ~/amr_ws
   cd ~/amr_ws
   rosdep install --from-paths src --ignore-src -y
   colcon build --symlink-install
   source install/setup.bash
   ```

4. **Map a room:** follow the [bringup README](src/amr_bringup/README.md).

## Tests

Neither needs ROS or a robot:

```bash
# Firmware against a simulated robot
cd firmware/test
g++ -std=gnu++17 -O2 -Istubs -x c++ sim_main.cpp -o sim && ./sim

# Odometry and driver logic (from the repo root)
cd src/amr_base
python3 -m pytest test
```

## License

[MIT](LICENSE)
