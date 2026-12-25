"""Small helpers shared by the nodes."""
import math

import rclpy
from rclpy._rclpy_pybind11 import RCLError


def clamp(value, low, high):
    return max(low, min(high, value))


def yaw_of(q):
    """Return the heading angle of a quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def run(node_class):
    """Start a node and close it quietly when ROS shuts down."""
    rclpy.init()
    try:
        rclpy.spin(node_class())
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():  # a real error, not just the shutdown
            raise
    try:
        rclpy.try_shutdown()
    except (KeyboardInterrupt, RCLError):  # already shut down, or Ctrl+C arrived twice
        pass
