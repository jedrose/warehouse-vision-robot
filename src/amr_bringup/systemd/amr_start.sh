#!/bin/bash
# Run by amr-bringup.service when the Pi boots (see install_autostart.sh).
# Waits up to 30 s for the Pico and the LiDAR to show up, then starts the robot software.

for _ in $(seq 30); do
  [ -e /dev/amr_pico ] && [ -e /dev/rplidar ] && break
  sleep 1
done
[ -e /dev/amr_pico ] || echo "no /dev/amr_pico yet (amr_base keeps retrying until the Pico is plugged in)"
[ -e /dev/rplidar ] || echo "no /dev/rplidar: the LiDAR isn't plugged in"

# Same ROS settings as your terminal (ROS_DOMAIN_ID etc.), if ~/.bashrc sets any.
eval "$(grep -E '^[[:space:]]*export[[:space:]]+(ROS_|RMW_)' "$HOME/.bashrc" 2>/dev/null)"

source /opt/ros/jazzy/setup.bash
source "$HOME/amr_ws/install/setup.bash"
exec ros2 launch amr_bringup bringup.launch.py pico_port:=/dev/amr_pico lidar_port:=/dev/rplidar
