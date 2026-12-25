"""Motor driver: limit the wanted speed and stop if commands stop arriving.

If the outer wheel would need more than the motor can give, both speed and turn rate are
reduced together, so the robot keeps the same curve and only drives it slower.

In: /cmd_vel   Out: /motor/cmd_vel
On the robot, the ESP32 replaces this node.
"""
import math

from geometry_msgs.msg import Twist
from rclpy.node import Node
from robot_description.node_tools import clamp, run
from robot_description.robot_params import load_params


class MotorDriverNode(Node):
    def __init__(self):
        super().__init__('motor_driver_node')
        p = load_params()
        self.limits, self.half = p['motor'], p['wheels']['separation'] / 2
        self.wheel_max = p['motor']['max_rpm'] / 60 * 2 * math.pi * p['wheels']['radius']
        self.cmd, self.cmd_time = Twist(), None
        self.pub = self.create_publisher(Twist, '/motor/cmd_vel', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_timer(0.02, self.send)

    def on_cmd(self, msg):
        self.cmd, self.cmd_time = msg, self.get_clock().now()

    def send(self):
        out, m = Twist(), self.limits
        if self.cmd_time and (self.get_clock().now() - self.cmd_time).nanoseconds < 5e8:
            out.linear.x = clamp(self.cmd.linear.x, -m['max_speed'], m['max_speed'])
            out.angular.z = clamp(self.cmd.angular.z, -m['max_yaw_rate'], m['max_yaw_rate'])
            fastest = abs(out.linear.x) + abs(out.angular.z) * self.half
            scale = min(1.0, self.wheel_max / max(fastest, 1e-6))
            out.linear.x *= scale
            out.angular.z *= scale
        self.pub.publish(out)


def main():
    run(MotorDriverNode)
