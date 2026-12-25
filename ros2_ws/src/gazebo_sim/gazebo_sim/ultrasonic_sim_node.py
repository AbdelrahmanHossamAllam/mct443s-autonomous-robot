"""Simulation only: make the HC-SR04 reading from Gazebo rays.

In : /sim/ultrasonic/front   a fan of rays covering the beam
Out: /ultrasonic/front       distance (inf = no echo)
On the robot, the ESP32 replaces this node.
"""
import math

import numpy as np
from rclpy.node import Node
from robot_description.node_tools import run
from robot_description.robot_params import load_params
from sensor_msgs.msg import LaserScan, Range



class UltrasonicSimNode(Node):
    def __init__(self):
        super().__init__('ultrasonic_sim_node')
        p = load_params()
        self.sonar, self.noise = p['ultrasonic'], p['noise']
        self.rng = np.random.default_rng(self.declare_parameter('seed', 0).value)
        self.scan = None
        self.pub = self.create_publisher(Range, '/ultrasonic/front', 10)
        self.create_subscription(LaserScan, '/sim/ultrasonic/front', self.on_scan, 10)
        self.create_timer(self.sonar['fire_period'], self.fire)

    def on_scan(self, msg):
        self.scan = msg

    def fire(self):
        if self.scan is None:
            return
        u = self.sonar
        # The first echo comes from the nearest thing in the beam
        dist = min((r for r in self.scan.ranges if math.isfinite(r)), default=math.inf)
        if self.rng.random() < self.noise['ultrasonic_bad_echo']:
            dist = self.rng.uniform(u['range_min'], u['range_max'])
        dist += self.rng.normal(0, self.noise['ultrasonic_std'])
        msg = Range(radiation_type=Range.ULTRASOUND, field_of_view=u['beam_angle'],
                    min_range=u['range_min'], max_range=u['range_max'])
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'ultrasonic_front'
        msg.range = max(u['range_min'], dist) if dist <= u['range_max'] else math.inf
        self.pub.publish(msg)


def main():
    run(UltrasonicSimNode)
