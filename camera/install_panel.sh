#!/bin/bash
# Run ONCE on the Raspberry Pi: the control page then starts by itself with the Pi.
# The robot still drives only after START is pressed on the page.
set -e
sudo tee /etc/systemd/system/robot-panel.service > /dev/null <<EOF
[Unit]
Description=Robot control page
After=network.target

[Service]
User=$USER
ExecStart=/bin/bash -c "source /opt/ros/jazzy/setup.bash; source $HOME/ros2_ws/install/setup.bash; exec /usr/bin/python3 $HOME/camera/robot_panel.py"
Restart=always
RestartSec=3
TimeoutStopSec=10

[Install]
WantedBy=multi-user.target
EOF
sudo systemctl daemon-reload
sudo systemctl enable --now robot-panel
sleep 5
systemctl is-active robot-panel && echo "READY. Open http://$(hostname -I | tr ' ' '\n' | grep '^172' | head -1):8080"
