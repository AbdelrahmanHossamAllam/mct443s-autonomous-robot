"""Test track worlds: measure tapes and boxes in an overhead picture. Usage: test_track_worlds <task> <png>."""
import sys

from ament_index_python.packages import get_package_share_directory
from gazebo_sim.world_generator import tape_lines
import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import yaml


def main():
    task = int(sys.argv[1])
    with open(get_package_share_directory('robot_description') + '/config/robot_params.yaml') as f:
        track = yaml.safe_load(f)['track']
    rclpy.init()
    node, frames = Node('test_track_worlds'), []
    node.create_subscription(Image, '/overhead', frames.append, 1)
    while len(frames) < 3:
        rclpy.spin_once(node, timeout_sec=0.2)
    img = CvBridge().imgmsg_to_cv2(frames[-1], 'bgr8')
    cv2.imwrite(sys.argv[2], img)
    h, w = img.shape[:2]
    m_per_px = 2 * 6.0 * np.tan(1.4835 / 2) / w
    dark = img.max(axis=2) < 70
    ok = True

    def check(name, got, want, tol):
        nonlocal ok
        good = abs(got - want) <= tol
        ok &= good
        print(f'{"PASS" if good else "FAIL"}  {name}: {got:.3f} m (want {want:.3f})')

    # x = 1..3 m has no robot or box, so the rows there show only tape
    cols = [int(w / 2 + (x - track['length'] / 2) / m_per_px) for x in (1.0, 3.0)]
    rows = np.where(dark[:, cols[0]:cols[1]].mean(axis=1) > 0.5)[0]
    groups = np.split(rows, np.where(np.diff(rows) > 1)[0] + 1) if len(rows) else []
    found = sorted((h / 2 - (g.mean() + 0.5)) * m_per_px for g in groups)
    want = tape_lines(task, track)
    check('number of tapes', len(found), len(want), 0)
    for a, b in zip(found, want):
        check('tape sideways position', a, b, 0.01)
    if groups:
        xs = np.where(dark[groups[0]].any(axis=0))[0]
        check('tape length', (xs[-1] - xs[0] + 1) * m_per_px, track['length'], 0.03)
    print(f'test_track_worlds task {task}', 'PASSED' if ok else 'FAILED')
    raise SystemExit(0 if ok else 1)
