#!/bin/bash
# Start the real robot from this computer, with the live video at http://127.0.0.1:8080
#   ./run_robot.sh            sensors only, the robot does NOT drive
#   ./run_robot.sh 1          Task 1, lane following, 0.3 m/s
#   ./run_robot.sh 2 0.4      Task 2, obstacle avoidance, 0.4 m/s
# Ctrl+C stops the robot. Keep the robot still for the first 5 seconds.
cd "$(dirname "$0")" || exit 1
export PATH=/usr/bin:$PATH                    # the system Python, not another environment
unset VIRTUAL_ENV PYTHONHOME
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ls /dev/ttyUSB* > /dev/null 2>&1 || { echo "ESP32 not found. Check its USB cable."; exit 1; }
ls /dev/v4l/by-id/*icSpring* > /dev/null 2>&1 || { echo "Webcam not found. Check its USB cable."; exit 1; }
systemctl --user stop camera-view 2> /dev/null   # only one program can use the camera
python3 camera/camera_view.py ros > /dev/null 2>&1 &
video=$!
trap 'kill -9 $video 2> /dev/null' EXIT
if [ -z "$1" ]; then
  ros2 launch robot_bringup robot.launch.py
else
  read -rp "Task $1 at ${2:-0.3} m/s. Robot in the lane, battery connected, hands ready? Press Enter to DRIVE "
  ros2 launch robot_bringup robot.launch.py task:="$1" drive:=true speed:="${2:-0.3}"
fi
