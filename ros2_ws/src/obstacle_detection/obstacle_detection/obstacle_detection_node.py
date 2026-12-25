"""Obstacle detection: clean the front ultrasonic readings.

In : /ultrasonic/front   raw distance
Out: /obstacle/front     median of the last 5 readings (inf = nothing)

A median sorts the readings and takes the middle one, so two wrong echoes are ignored.
"""
from collections import deque
from statistics import median

from rclpy.node import Node
from robot_description.node_tools import run
from robot_description.robot_params import load_params
from sensor_msgs.msg import Range


class ObstacleDetectionNode(Node):
    def __init__(self):
        super().__init__('obstacle_detection_node')
        self.last = deque(maxlen=load_params()['obstacle']['filter_readings'])
        self.pub = self.create_publisher(Range, '/obstacle/front', 10)
        self.create_subscription(Range, '/ultrasonic/front', self.on_range, 10)

    def on_range(self, msg):
        self.last.append(msg.range)
        if len(self.last) == self.last.maxlen:
            msg.range = median(self.last)
            self.pub.publish(msg)


def main():
    run(ObstacleDetectionNode)
