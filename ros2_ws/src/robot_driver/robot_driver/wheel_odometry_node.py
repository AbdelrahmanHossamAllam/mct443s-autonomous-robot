"""Wheel odometry: work out the robot's movement from encoder ticks.

In: /encoder_ticks   Out: /odom

  wheel distance = ticks / ticks_per_rev * 2*pi*R
  d = (right + left) / 2          distance moved by the robot
  a = (right - left) / L          angle turned, L = distance between wheels
  x += d*cos(yaw + a/2),  y += d*sin(yaw + a/2),  yaw += a
"""
import math

from nav_msgs.msg import Odometry
from rclpy.node import Node
from robot_description.node_tools import run
from robot_description.robot_params import load_params
from sensor_msgs.msg import JointState


class WheelOdometryNode(Node):
    def __init__(self):
        super().__init__('wheel_odometry_node')
        p = load_params()
        self.metres_per_tick = (2 * math.pi * p['wheels']['radius']
                                / p['encoder']['ticks_per_wheel_rev'])
        self.L = p['wheels']['separation']
        self.x = self.y = self.yaw = 0.0
        self.last = None
        self.pub = self.create_publisher(Odometry, '/odom', 10)
        self.create_subscription(JointState, '/encoder_ticks', self.on_ticks, 10)

    def on_ticks(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last and t > self.last[0]:
            dt = t - self.last[0]
            left = (msg.position[0] - self.last[1]) * self.metres_per_tick
            right = (msg.position[1] - self.last[2]) * self.metres_per_tick
            d, a = (right + left) / 2, (right - left) / self.L
            self.x += d * math.cos(self.yaw + a / 2)
            self.y += d * math.sin(self.yaw + a / 2)
            self.yaw += a
            self.publish(msg.header.stamp, d / dt, a / dt)
        self.last = (t, msg.position[0], msg.position[1])

    def publish(self, stamp, v, w):
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z = math.sin(self.yaw / 2)
        o.pose.pose.orientation.w = math.cos(self.yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        for i, var in ((0, 1e-3), (7, 1e-3), (35, 1e-2)):
            o.pose.covariance[i] = var
        for i, var in ((0, 1e-4), (7, 1e-4), (35, 1e-2)):
            o.twist.covariance[i] = var
        self.pub.publish(o)


def main():
    run(WheelOdometryNode)
