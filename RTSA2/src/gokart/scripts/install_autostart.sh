#!/usr/bin/env bash
# OPTIONAL: start the go-kart automatically when the Jetson boots.
# Only do this after kart_start.sh works by hand.
#   bash install_autostart.sh          install and switch on
#   bash install_autostart.sh remove   switch off and remove
SERVICE=/etc/systemd/system/gokart.service
if [ "$1" = "remove" ]; then
  sudo systemctl disable --now gokart.service; sudo rm -f "$SERVICE"; sudo systemctl daemon-reload
  echo "autostart removed"; exit 0
fi
sudo tee "$SERVICE" >/dev/null <<UNIT
[Unit]
Description=Autonomous go-kart (camera, lidar, steering)
After=network.target nvargus-daemon.service
Wants=nvargus-daemon.service

[Service]
User=$USER
Environment=HOME=$HOME
ExecStart=$HOME/ros2_ws/src/gokart/scripts/kart_start.sh
Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable --now gokart.service
echo "autostart installed. Useful commands:"
echo "  systemctl status gokart        is it running?"
echo "  journalctl -u gokart -f        watch its log"
echo "  sudo systemctl stop gokart     stop it (until the next boot)"
