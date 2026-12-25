"""Lane detection from the camera.

In : /camera/image_raw, /odometry/filtered (only to predict between pictures)
Out: /lane/pose         y = sideways distance from the START lane centre (left is +)
                        yaw = heading compared with the lane
                        covariance[7] is 1.0 when no tape was seen (prediction only)
     /lane/debug_image  top view with detected tape in green

The picture work is in lane_finder_opencv.py.

A picture is already old when it has been processed. So we remember where we thought we were
when it was TAKEN, compare with that, and add the correction to where we are NOW.
"""
from collections import deque
import math

from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped
from lane_detection.lane_finder_opencv import LaneFinder
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robot_description.node_tools import run, yaw_of
from robot_description.robot_params import load_params
from sensor_msgs.msg import Image


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class LaneDetectionNode(Node):
    def __init__(self):
        super().__init__('lane_detection_node')
        self.finder, self.bridge = LaneFinder(load_params()), CvBridge()
        self.y = self.heading = 0.0
        self.started, self.last_odom = False, None
        self.history = deque(maxlen=50)  # last 1 s of [time, y, heading]
        self.stamp = None
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/lane/pose', 10)
        self.debug = self.create_publisher(Image, '/lane/debug_image', 1)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 20)
        self.create_subscription(Image, '/camera/image_raw', self.on_image,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_odom(self, msg):
        """Predict: move the estimate by what the wheels and gyro report."""
        p, yaw = msg.pose.pose.position, yaw_of(msg.pose.pose.orientation)
        if self.last_odom:
            dx, dy = p.x - self.last_odom[0], p.y - self.last_odom[1]
            turn = yaw - self.last_odom[2]
            self.heading += math.atan2(math.sin(turn), math.cos(turn))
            forward = dx * math.cos(yaw) + dy * math.sin(yaw)
            self.y += forward * math.sin(self.heading)
        self.last_odom, self.stamp = (p.x, p.y, yaw), msg.header.stamp
        self.history.append([seconds(self.stamp), self.y, self.heading])

    def on_image(self, msg):
        if not self.history:
            return
        taken = seconds(msg.header.stamp)
        _, y_then, heading_then = min(self.history, key=lambda h: abs(h[0] - taken))
        side, heading, mask = self.finder.find(self.bridge.imgmsg_to_cv2(msg, 'bgr8'))
        seen = side is not None and (not self.started or abs(heading - heading_then) < 0.25)
        if seen:
            lane = self.finder.lane
            side += round((y_then - side) / lane) * lane  # Step 5
            gain = 0.4 if self.started else 1.0           # smooth the picture noise
            dy, dh = gain * (side - y_then), gain * (heading - heading_then)
            self.y += dy
            self.heading += dh
            for h in self.history:
                h[1] += dy
                h[2] += dh
            self.started = True
        out = PoseWithCovarianceStamped()
        out.header.stamp, out.header.frame_id = self.stamp, 'lane'
        out.pose.pose.position.y = self.y
        out.pose.pose.orientation.z = math.sin(self.heading / 2)
        out.pose.pose.orientation.w = math.cos(self.heading / 2)
        out.pose.covariance[7] = 1e-4 if seen else 1.0
        if self.started:
            self.pub.publish(out)
        if self.debug.get_subscription_count():
            view = np.full((*mask.shape, 3), 60, np.uint8)
            view[mask] = (0, 255, 0) if seen else (0, 0, 255)
            self.debug.publish(self.bridge.cv2_to_imgmsg(view, 'bgr8'))


def main():
    run(LaneDetectionNode)
