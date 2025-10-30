#!/usr/bin/env bash
set -e
echo "=== RTSA Manager Node Setup ==="
sudo tee /etc/systemd/system/rtsa-manager.service > /dev/null <<'EOF'
[Unit]
Description=RTSA Manager Node
After=network-online.target

[Service]
ExecStart=/usr/bin/bash -c "source /opt/ros/jazzy/setup.bash && source ~/rts_ws/install/setup.bash && ros2 launch rts_bringup manager.launch.py"
User=rtsa
Restart=on-failure

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable rtsa-manager.service
echo "✅ Manager node ready."
