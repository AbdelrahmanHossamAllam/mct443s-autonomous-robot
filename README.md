# MCT443s Autonomous Mobile Robot

A two-wheel robot that follows a taped lane (Task 1) and changes lane around two obstacles (Task 2).
It uses a camera, an IMU, wheel encoders and one HC-SR04 ultrasonic at the front.
The same ROS2 nodes run in the Gazebo simulation and on the real robot (Raspberry Pi 5 and ESP32).
Tested on Ubuntu 24.04 with ROS2 Jazzy and Gazebo Harmonic.

| Folder | Content |
|---|---|
| `ros2_ws/` | ROS2 packages, simulation worlds, launch files and test tools |
| `esp32/` | ESP32 programs: robot, motor PID tuning, sensor test |
| `camera/` | Control page and camera calibration for the real robot |
| `wiring/` | Wiring diagram |
| `results/` | Simulation results and pictures |

## Install and build
```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-robot-localization ros-jazzy-xacro
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run
```bash
ros2 launch robot_bringup simulation.launch.py task:=1             # lane following
ros2 launch robot_bringup simulation.launch.py task:=2 rviz:=true  # obstacle avoidance, with RViz
```
| Argument | Meaning |
|---|---|
| `task` | 1 = one lane, 2 = two lanes with boxes |
| `gui`, `rviz` | show the Gazebo / RViz window |
| `y`, `yaw`, `light` | start offset (m), start angle (rad), brightness |
| `box1_x`, `box2_x` | box positions (m) |
| `drive:=false` | sensors only, the robot waits for `/cmd_vel` |

## Packages (`ros2_ws/src`)
| Package | Purpose |
|---|---|
| `robot_description` | Robot model and **the one config file**, `config/robot_params.yaml` |
| `gazebo_sim` | Track generator, Gazebo bridge, simulated camera, encoders and ultrasonic |
| `robot_driver` | ESP32 link, webcam, motor limits and wheel odometry |
| `localization` | EKF: wheel odometry + IMU |
| `lane_detection` | Tape detection with OpenCV |
| `obstacle_detection` | Filtered ultrasonic distance |
| `lane_change` | Decides when to change lane |
| `motion_controller` | Pure Pursuit, lane-change curve, speed |
| `robot_visualization` | RViz view |
| `robot_bringup` | Starts everything |
| `simulation_tests` | Tests and scoring |

## How the nodes talk
```
camera ─> lane_detection_node ──/lane/pose──> lane_change_decision_node <──/obstacle/front── obstacle_detection_node <── ultrasonic
                 ^                  │                    │
        /odometry/filtered          │          /lane_change/target_y
                 │                  v                    v
encoders ─> wheel_odometry_node   motion_controller_node ──/cmd_vel──> motor_driver_node ──> motors
                 │ /odom            ^
                 v                  │
IMU ─/imu──────> EKF ──/odometry/filtered
```
To show this live: `ros2 node list`, `ros2 topic list`, `ros2 topic echo /lane/pose`, `rqt_graph`.

## Robot equations (differential drive)
R = wheel radius, L = distance between wheels, v = speed, w = turn rate.
```
v = R (w_right + w_left) / 2        w = R (w_right - w_left) / L
x' = v cos(yaw)    y' = v sin(yaw)    yaw' = w
```

## Tests
```bash
tools/run_task_trials.py 1 10 5 ../results/one_ultrasonic_task1   # task, runs, at the same time, folder
tools/run_task_trials.py 2 10 5 ../results/one_ultrasonic_task2
```
Each run uses a different start, light and (Task 2) box position. `summary.csv` holds the scores.
The true position from Gazebo is used only for scoring, never by the robot.

## Real robot

`esp32_link_node` and `webcam_node` replace Gazebo and the simulated sensors. All other nodes stay the same.

![Wiring](wiring/full_wiring.png)

**Control page:** `http://<Pi address>:8080` on a phone or laptop, with live video, wheel RPM, START and STOP. It runs on the Pi (`camera/robot_panel.py`) and starts with it after `~/camera/install_panel.sh` was run once.

**Camera moved or remounted?** Put the robot in the middle of the lane, pointing along it, and run on the Pi: `python3 ~/camera/calibrate_camera.py save`, then `sudo systemctl restart robot-panel`. It measures tilt, height and sideways angle from the two tapes, so the robot must stand exactly straight.

Quick start on the Pi or the laptop: `./run_robot.sh` (sensors only) or `./run_robot.sh 1` (Task 1), with live video on port 8080.

Copy the packages to `~/ros2_ws/src` on the Pi, and `esp32` and `camera` to its home folder. Build the workspace there, then connect the ESP32 and the webcam by USB. Then run on the Pi:

```bash
# Once, with the 12 V battery disconnected: put the main program on the ESP32
cd ~/esp32 && ./upload.sh robot_esp32
python3 check_robot.py           # sensors only
python3 check_robot.py drive     # turns the wheels, WHEELS IN THE AIR

# Every time. Keep the robot still for the first 15 seconds
ros2 launch robot_bringup robot.launch.py                       # sensors only, no driving
ros2 launch robot_bringup robot.launch.py task:=1 drive:=true speed:=0.3
ros2 launch robot_bringup robot.launch.py task:=2 drive:=true speed:=0.3
```

`Ctrl+C` stops the robot. It also stops by itself if the Pi, the USB cable or the ESP32 fails.
