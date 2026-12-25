"""Test lane detection: weave through the lane and compare lane detection with the true pose.

Usage: test_lane_detection <task> <png>
"""
import math
import sys

from robot_description.node_tools import yaw_of
from robot_description.robot_params import load_params
from lane_detection.lane_finder_opencv import LaneFinder
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image


def main():
    task, p = int(sys.argv[1]), load_params()
    centre = -p['track']['lane_width'] / 2 if task == 2 else 0.0
    rclpy.init()
    n = Node('test_lane_detection', parameter_overrides=[Parameter('use_sim_time', value=True)])
    truth, rows, frames = {}, [], []
    pub = n.create_publisher(Twist, '/cmd_vel', 10)

    def key(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    n.create_subscription(
        Odometry, '/ground_truth/odom', lambda m: truth.__setitem__(key(m.header.stamp), (
            m.pose.pose.position.x, m.pose.pose.position.y - centre,
            yaw_of(m.pose.pose.orientation))), 50)
    n.create_subscription(PoseWithCovarianceStamped, '/lane/pose', lambda m: rows.append((
        key(m.header.stamp), m.pose.pose.position.y, yaw_of(m.pose.pose.orientation),
        m.pose.covariance[7] < 0.5)), 50)
    n.create_subscription(Image, '/camera/image_raw',
                          lambda m: frames.__setitem__(slice(None), [m]), 1)
    while not (truth and rows and frames):
        rclpy.spin_once(n, timeout_sec=0.1)
    start = n.get_clock().now().nanoseconds
    rows.clear()
    while (t := (n.get_clock().now().nanoseconds - start) * 1e-9) < 10.0:
        msg = Twist()
        msg.linear.x, msg.angular.z = 0.3, 0.375 * math.cos(1.5 * t)
        pub.publish(msg)
        rclpy.spin_once(n, timeout_sec=0.02)
    pub.publish(Twist())
    times = np.array(sorted(truth))
    true = np.array([truth[t] for t in times])
    est = np.array(rows, dtype=float)
    ty, tyaw = (np.interp(est[:, 0], times, true[:, i]) for i in (1, 2))
    ey, eyaw = np.abs(est[:, 1] - ty), np.degrees(np.abs(est[:, 2] - tyaw))
    img = CvBridge().imgmsg_to_cv2(frames[0], 'bgr8')
    mask = LaneFinder(p).find(img)[2]
    view = np.full((*mask.shape, 3), 60, np.uint8)
    view[mask] = (0, 255, 0)
    view = cv2.resize(view, (int(480 * view.shape[1] / view.shape[0]), 480),
                      interpolation=cv2.INTER_NEAREST)
    cv2.imwrite(sys.argv[2], np.hstack([img, view]))
    patch = img[440:470, 300:340].astype(float)
    print(f'true sideways range {ty.min():.3f} to {ty.max():.3f} m, distance '
          f'{true[-1, 0]:.2f} m, camera noise {patch.std():.2f} grey levels')
    ok = True
    for name, val, limit in (
            ('mean sideways error mm', 1000 * ey.mean(), 10),
            ('95% sideways error mm', 1000 * np.percentile(ey, 95), 20),
            ('mean heading error deg', eyaw.mean(), 1.0),
            ('pictures without tape %', 100 * (1 - est[:, 3].mean()), 5)):
        ok &= val <= limit
        print(f'{"PASS" if val <= limit else "FAIL"}  {name}: {val:.2f} (limit {limit})')
    print('test_lane_detection', 'PASSED' if ok else 'FAILED')
    raise SystemExit(0 if ok else 1)
