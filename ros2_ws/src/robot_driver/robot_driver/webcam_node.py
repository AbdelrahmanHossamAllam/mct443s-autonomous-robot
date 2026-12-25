"""Real robot only: send the USB webcam pictures.

Out: /camera/image_raw   grey, at the size and rate in robot_params.yaml

Lane detection uses only grey. A colour picture is 3 times bigger, and on the Pi more than half
of the colour pictures were lost on the way to lane detection.

Each picture carries the time when it was TAKEN, because lane detection needs it.
If the webcam is missing or its cable comes loose, this node keeps trying to open it.
"""
import glob
import time

import cv2
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.time import Time
from robot_description.node_tools import run
from robot_description.robot_params import load_params
from sensor_msgs.msg import Image


class WebcamNode(Node):
    def __init__(self):
        super().__init__('webcam_node')
        self.c, self.bridge, self.camera = load_params()['camera'], CvBridge(), None
        self.pub = self.create_publisher(Image, '/camera/image_raw', 1)
        self.create_timer(0.001, self.send)  # read() waits for the next picture

    def open(self):
        found = sorted(glob.glob(f'/dev/v4l/by-id/*{self.c["usb_name"]}*index0'))
        camera = cv2.VideoCapture(found[0], cv2.CAP_V4L2) if found else None
        if camera is None or not camera.isOpened():
            self.get_logger().warning('Webcam not found. Check its USB cable.',
                                      throttle_duration_sec=10)
            time.sleep(1)
            return
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, self.c['width'])
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, self.c['height'])
        camera.set(cv2.CAP_PROP_FPS, self.c['fps'])
        camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)      # no old pictures waiting
        camera.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)   # 1 = manual
        camera.set(cv2.CAP_PROP_EXPOSURE, self.c['exposure'] * 10000)  # unit: 0.1 ms
        self.camera = camera
        self.get_logger().info('Webcam open')

    def send(self):
        if self.camera is None:
            self.open()
            return
        ok, picture = self.camera.read()
        if not ok or picture.shape[:2] != (self.c['height'], self.c['width']):
            self.get_logger().error('No correct picture from the webcam')
            self.camera.release()
            self.camera = None
            return
        # The camera driver says when the picture was taken, on the clock "monotonic"
        age = time.monotonic() - self.camera.get(cv2.CAP_PROP_POS_MSEC) / 1000
        if not 0 <= age < 0.5:
            age = 0.0
        grey = cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY)
        msg = self.bridge.cv2_to_imgmsg(grey, 'mono8')
        taken = self.get_clock().now().nanoseconds - int(age * 1e9)
        msg.header.stamp, msg.header.frame_id = Time(nanoseconds=taken).to_msg(), 'camera_link'
        self.pub.publish(msg)


def main():
    run(WebcamNode)
