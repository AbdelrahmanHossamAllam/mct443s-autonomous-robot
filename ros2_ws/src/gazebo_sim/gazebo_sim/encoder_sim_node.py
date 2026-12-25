"""Simulation only: turn Gazebo wheel angles into whole encoder ticks.

In: /joint_states   Out: /encoder_ticks (position = total ticks, left and right)
On the robot, the ESP32 replaces this node.
"""
import math

import numpy as np
from rclpy.node import Node
from robot_description.node_tools import run
from robot_description.robot_params import load_params
from sensor_msgs.msg import JointState


class EncoderSimNode(Node):
    def __init__(self):
        super().__init__('encoder_sim_node')
        p = load_params()
        rng = np.random.default_rng(self.declare_parameter('seed', 0).value)
        self.ticks_per_rev = p['encoder']['ticks_per_wheel_rev']
        # Real tyres are never exactly the size we measured
        self.scale = 1 + rng.normal(0, p['noise']['wheel_scale_std'], 2)
        self.last_time = -1.0
        self.pub = self.create_publisher(JointState, '/encoder_ticks', 10)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)

    def on_joints(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t - self.last_time < 0.0199:
            return  # work at 50 Hz
        self.last_time = t
        out = JointState(name=['left', 'right'])
        out.header.stamp = msg.header.stamp
        for side, scale in zip(out.name, self.scale):
            angle = msg.position[msg.name.index(side + '_wheel_joint')] * scale
            out.position.append(float(math.floor(angle / (2 * math.pi) * self.ticks_per_rev)))
        self.pub.publish(out)


def main():
    run(EncoderSimNode)
