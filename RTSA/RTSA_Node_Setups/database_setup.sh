#!/usr/bin/env bash
set -e
echo "=== RTSA Database Node Setup ==="
sudo tee /etc/systemd/system/rtsa-db.service > /dev/null <<'EOF'
[Unit]
Description=RTSA Database Node
After=network-online.target

[Service]
ExecStart=/usr/bin/bash -c "source /opt/ros/jazzy/setup.bash && source ~/rts_ws/install/setup.bash && ros2 run rts_database db_logger"
User=rtsa
Restart=on-failure

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable rtsa-db.service
echo "✅ Database node ready."
