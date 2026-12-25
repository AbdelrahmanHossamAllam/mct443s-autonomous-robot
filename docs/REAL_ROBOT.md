# Running the real robot

`esp32_link_node` and `webcam_node` replace Gazebo and the simulated sensors. All other nodes stay the same.

![Wiring](../wiring/full_wiring.png)

## Control page

`http://<Pi address>:8080` on a phone or laptop, with live video, wheel RPM, START and STOP. It runs on the Pi (`camera/robot_panel.py`) and starts with it after `~/camera/install_panel.sh` was run once.

## Camera moved or remounted?

Put the robot in the middle of the lane, pointing along it, and run on the Pi: `python3 ~/camera/calibrate_camera.py save`, then `sudo systemctl restart robot-panel`. It measures tilt, height and sideways angle from the two tapes, so the robot must stand exactly straight.

## Start the robot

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
