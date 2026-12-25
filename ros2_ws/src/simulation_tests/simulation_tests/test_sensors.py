"""Test sensors: robot stands still; run with task:=2 box1_x:=1.0 box2_x:=0.8.

Usage: test_sensors <png>. Checks rates, noise and ultrasonic distances.
"""
import math
import sys

from robot_description.robot_params import load_params
import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, Imu, Range


def main():
    p = load_params()
    rclpy.init()
    n = Node('test_sensors', parameter_overrides=[Parameter('use_sim_time', value=True)])
    data = {k: [] for k in ('cam', 'imu', 'front')}
    n.create_subscription(Image, '/camera/image_raw', data['cam'].append, 10)
    n.create_subscription(Imu, '/imu', data['imu'].append, 50)
    n.create_subscription(Range, '/ultrasonic/front', data['front'].append, 10)
    while not all(data.values()):
        rclpy.spin_once(n, timeout_sec=0.1)
    for v in data.values():
        v.clear()
    start = n.get_clock().now().nanoseconds
    while n.get_clock().now().nanoseconds - start < 8e9:
        rclpy.spin_once(n, timeout_sec=0.1)
    ok = True

    def check(name, got, low, high):
        nonlocal ok
        good = low <= got <= high
        ok &= good
        print(f'{"PASS" if good else "FAIL"}  {name}: {got:.4f} (allowed {low:.4f} to {high:.4f})')

    img = CvBridge().imgmsg_to_cv2(data['cam'][-1], 'bgr8')
    cv2.imwrite(sys.argv[1], img)
    fps = p['camera']['fps']
    check('camera rate Hz', len(data['cam']) / 8, 0.85 * fps, 1.1 * fps)
    check('camera width', img.shape[1], p['camera']['width'], p['camera']['width'])
    grain = 255 * p['noise']['camera_std']
    check('camera noise grey levels', img[440:470, 300:340].std(), 0.8 * grain, 1.2 * grain)
    check('IMU rate Hz', len(data['imu']) / 8, 85, 110)
    gyro = np.array([m.angular_velocity.z for m in data['imu']])
    check('gyro noise rad/s', gyro.std(), 0.003, 0.007)
    check('gyro bias rad/s', abs(gyro.mean()), 0, 0.012)
    check('gravity m/s2', np.mean([m.linear_acceleration.z for m in data['imu']]), 9.7, 9.9)
    # Expected distances from the known box places in this test
    u, half = p['ultrasonic'], p['track']['box_size'] / 2
    front = 1.0 - half - u['front_x']
    r = np.array([m.range for m in data['front']])
    check('ultrasonic front rate Hz', len(r) / 8, 14, 18)
    check('ultrasonic front median m', float(np.median(r)), front - 0.03, front + 0.03)
    print('test_sensors', 'PASSED' if ok else 'FAILED')
    raise SystemExit(0 if ok else 1)
