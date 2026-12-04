#!/usr/bin/env bash
set -e
echo "=== RTSA Image Processing Node Setup ==="
sudo tee /etc/systemd/system/rtsa-image.service > /dev/null <<'EOF'
[Unit]
Description=RTSA Image Processing Node
After=network-online.target

[Service]
ExecStart=/usr/bin/bash -c "source /opt/ros/jazzy/setup.bash && source ~/rts_ws/install/setup.bash && ros2 launch rts_stitcher fusion_edge.launch.py"
User=rtsa
Restart=on-failure

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable rtsa-image.service
echo "✅ Image-processing node ready."
