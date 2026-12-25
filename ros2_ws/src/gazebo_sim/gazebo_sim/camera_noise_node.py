"""Simulation only: add grain and delay to the Gazebo picture, like a real camera.

Gazebo ignored its own noise setting, so it is done here.

In: /sim/camera   Out: /camera/image_raw   On the robot, the Pi camera node replaces this.
"""
from collections import deque

import cv2
from cv_bridge import CvBridge
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robot_description.node_tools import run
from robot_description.robot_params import load_params
from sensor_msgs.msg import Image


class CameraNoiseNode(Node):
    def __init__(self):
        super().__init__('camera_noise_node')
        p = load_params()
        self.rng, self.bridge = np.random.default_rng(), CvBridge()
        shape = (p['camera']['height'], p['camera']['width'], 3)
        # Ten ready-made grain patterns, picked and shifted at random, to stay fast
        self.grain = [self.rng.normal(0, 255 * p['noise']['camera_std'], shape).astype(np.int16)
                      for _ in range(10)]
        self.delay, self.waiting = p['noise']['camera_delay'], deque()
        self.create_timer(0.005, self.send_ready)
        self.pub = self.create_publisher(Image, '/camera/image_raw', 5)
        self.create_subscription(Image, '/sim/camera', self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8').astype(np.int16)
        grain = np.roll(self.grain[self.rng.integers(10)], self.rng.integers(img.shape[0]), axis=0)
        noisy = cv2.add(img, grain).clip(0, 255).astype(np.uint8)
        out = self.bridge.cv2_to_imgmsg(noisy, 'bgr8')
        out.header = msg.header
        self.waiting.append(out)

    def send_ready(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        while self.waiting:
            stamp = self.waiting[0].header.stamp
            if now - stamp.sec - stamp.nanosec * 1e-9 < self.delay:
                break
            self.pub.publish(self.waiting.popleft())


def main():
    run(CameraNoiseNode)
