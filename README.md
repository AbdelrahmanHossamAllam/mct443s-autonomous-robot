# MCT443s Autonomous Mobile Robot

[![Build](https://github.com/AbdelrahmanHossamAllam/mct443s-autonomous-robot/actions/workflows/build.yml/badge.svg)](https://github.com/AbdelrahmanHossamAllam/mct443s-autonomous-robot/actions/workflows/build.yml)
![ROS2 Jazzy](https://img.shields.io/badge/ROS2-Jazzy-22314E)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04-E95420)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue)](LICENSE)

A small differential-drive robot that follows a taped lane (Task 1) and changes lane around two boxes (Task 2).
It uses one camera, an IMU, wheel encoders and one ultrasonic sensor. The same control nodes run in the Gazebo
simulation and on the real robot, a Raspberry Pi 5 with an ESP32.

Built for MCT443s Design of Autonomous Systems, Faculty of Engineering, Ain Shams University.

| Robot model in Gazebo | What the robot detects, in RViz |
|---|---|
| ![Robot model](results/report_figures/robot_one_ultrasonic.png) | ![RViz view](results/report_figures/rviz_task2.png) |

## Results

Final version in simulation, 10 runs for each row. Every run had a different start position and light level, and
in Task 2 different box positions.

| Task | Speed | Finished | Time for 10 m | Tape touches | Collisions |
|---|---|---|---|---|---|
| 1, lane following | 0.80 m/s | 10 of 10 | 12.84 to 12.86 s | 0 | 0 |
| 2, two boxes | 0.80 m/s | 10 of 10 | 13.06 to 13.12 s | 0 | 0 |
| 1, lane following | 0.66 m/s | 10 of 10 | 15.42 to 15.44 s | 0 | 0 |
| 2, two boxes | 0.66 m/s | 10 of 10 | 15.70 to 15.82 s | 0 | 0 |

The real robot is limited to 0.66 m/s. It completed both tasks on the real track on 24 December 2026.
The scores of every simulation run are in [results/](results/README.md).

![Paths of the simulated runs](results/report_figures/simulated_paths.png)

## How it works

```mermaid
flowchart LR
    camera([Camera]) --> lane[lane_detection_node]
    encoders([Encoders]) --> odometry[wheel_odometry_node]
    imu([IMU]) --> ekf[ekf_localization_node]
    ultrasonic([Ultrasonic]) --> obstacle[obstacle_detection_node]
    odometry -- /odom --> ekf
    ekf -- /odometry/filtered --> lane
    ekf -- /odometry/filtered --> control[motion_controller_node]
    lane -- /lane/pose --> decision[lane_change_decision_node]
    lane -- /lane/pose --> control
    obstacle -- /obstacle/front --> decision
    obstacle -- /obstacle/front --> control
    decision -- /lane_change/target_y --> control
    control -- /cmd_vel --> driver[motor_driver_node]
    driver -- /motor/cmd_vel --> motors([Motors])
```

| Step | Method |
|---|---|
| Lane detection | Top view, tape filter and line fit with OpenCV |
| State estimation | Extended Kalman Filter on wheel odometry and gyro, corrected sideways by the camera |
| Obstacle detection | Median of the last five ultrasonic readings |
| Decision | State machine: `KEEP_LANE`, `CHANGING`, `BLOCKED` |
| Steering | Pure Pursuit, with a smooth fifth-order curve for lane changes |
| Wheel speed | One PID controller for each wheel, on the ESP32 |

The box positions are never given to the control nodes. Every lane change starts from a sensor reading.

## Quick start

You need Ubuntu 24.04 with [ROS2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html).

```bash
git clone https://github.com/AbdelrahmanHossamAllam/mct443s-autonomous-robot.git
cd mct443s-autonomous-robot/ros2_ws
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-robot-localization ros-jazzy-xacro
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch robot_bringup simulation.launch.py task:=1 rviz:=true   # lane following
ros2 launch robot_bringup simulation.launch.py task:=2 rviz:=true   # obstacle avoidance
```

| Argument | Meaning |
|---|---|
| `task` | 1 = one lane, 2 = two lanes with boxes |
| `gui`, `rviz` | Show the Gazebo or RViz window |
| `y`, `yaw`, `light` | Start offset (m), start angle (rad), brightness |
| `box1_x`, `box2_x` | Box positions (m) |
| `drive:=false` | Sensors only, the robot waits for `/cmd_vel` |

To run the real robot, see [docs/REAL_ROBOT.md](docs/REAL_ROBOT.md).

## Repository structure

| Folder | Content |
|---|---|
| [`ros2_ws/src/`](ros2_ws/src) | The 11 ROS2 packages |
| [`ros2_ws/tools/`](ros2_ws/tools) | Automatic test scripts |
| [`esp32/`](esp32) | ESP32 programs: robot, PID tuning, sensor test |
| [`camera/`](camera) | Control page and camera calibration |
| [`wiring/`](wiring) | Wiring diagram |
| [`results/`](results/README.md) | Simulation scores and pictures |
| [`docs/`](docs) | Guide for the real robot |

<details>
<summary><b>The ROS2 packages</b></summary>

| Package | Purpose |
|---|---|
| `robot_description` | Robot model and the one file with all values, [`robot_params.yaml`](ros2_ws/src/robot_description/config/robot_params.yaml) |
| `gazebo_sim` | Track generator, Gazebo bridge, simulated sensors |
| `robot_driver` | ESP32 link, webcam, motor limits, wheel odometry |
| `localization` | Extended Kalman Filter settings |
| `lane_detection` | Tape detection |
| `obstacle_detection` | Filtered ultrasonic distance |
| `lane_change` | Decides when to change lane |
| `motion_controller` | Pure Pursuit, lane-change curve, speed |
| `robot_visualization` | RViz view |
| `robot_bringup` | Launch files for the simulation and the robot |
| `simulation_tests` | Tests and scoring |

</details>

## Hardware

| Part | Choice |
|---|---|
| Main computer | Raspberry Pi 5, Ubuntu 24.04, ROS2 Jazzy |
| Low-level board | ESP32 |
| Motors and driver | 2 × JGA25-370 (12 V, with encoders), L298N |
| Sensors | USB webcam, MPU6050 IMU, HC-SR04 ultrasonic |

The complete wiring is in [wiring/full_wiring.png](wiring/full_wiring.png).

## Repeat the tests

```bash
cd ros2_ws
tools/run_task_trials.py 1 10 5 ../results/my_task1   # task, runs, runs at the same time, output folder
tools/run_task_trials.py 2 10 5 ../results/my_task2
```

Each folder gets a `summary.csv` with the scores. The true position from Gazebo is used only for scoring, never by
the robot.

## License

[MIT](LICENSE)
