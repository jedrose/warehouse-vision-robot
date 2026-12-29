#!/bin/bash
# Makes the robot software (bringup.launch.py) start by itself when the Pi boots.
#
#   bash ~/amr_ws/src/amr_bringup/systemd/install_autostart.sh            install and start it now
#   bash ~/amr_ws/src/amr_bringup/systemd/install_autostart.sh --remove   undo
#
# Afterwards:
#   journalctl -u amr-bringup -f          watch its output (what used to be window 1)
#   sudo systemctl stop amr-bringup       stop it (needed before amr_bench.py or slam.launch.py)
#   sudo systemctl start amr-bringup      start it again
#   sudo systemctl restart amr-bringup    after a git pull / colcon build
# It never arms the motors by itself: you still call the arm service.
set -e

if [ "$(id -u)" = 0 ]; then
  echo "Run this as your normal user, not with sudo (it asks for sudo itself)."
  exit 1
fi

UNIT=/etc/systemd/system/amr-bringup.service

if [ "$1" = "--remove" ]; then
  sudo systemctl disable --now amr-bringup 2>/dev/null || true
  sudo rm -f "$UNIT"
  sudo systemctl daemon-reload
  echo "Auto-start removed."
  exit 0
fi

START="$HOME/amr_ws/src/amr_bringup/systemd/amr_start.sh"
if [ ! -f "$HOME/amr_ws/install/setup.bash" ]; then
  echo "Build the workspace first: cd ~/amr_ws && colcon build --symlink-install"
  exit 1
fi
chmod +x "$START"

sudo tee "$UNIT" > /dev/null <<UNITEOF
[Unit]
Description=AMR robot software (amr_bringup bringup.launch.py)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=$USER
Environment=HOME=$HOME
ExecStart=$START
KillSignal=SIGINT
TimeoutStopSec=20
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
UNITEOF

sudo systemctl daemon-reload
sudo systemctl enable --now amr-bringup
sleep 3
systemctl --no-pager --lines=0 status amr-bringup | head -3
echo
echo "Done. It starts on every boot. Watch it with:  journalctl -u amr-bringup -f"
