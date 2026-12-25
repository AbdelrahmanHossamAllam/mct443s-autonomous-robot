"""Draw what the robot knows in RViz: tape lines and detected obstacles.

In: /lane/pose, /obstacle/front   Out: /environment/markers
"""
import math

from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from rclpy.node import Node
from robot_description.node_tools import run, yaw_of
from robot_description.robot_params import load_params
from sensor_msgs.msg import Range
from visualization_msgs.msg import Marker, MarkerArray


class EnvironmentMarkersNode(Node):
    def __init__(self):
        super().__init__('environment_markers_node')
        p = load_params()
        lane = p['track']['lane_width']
        self.tape_width, self.tapes = p['track']['tape_width'], [-lane / 2, lane / 2]
        if self.declare_parameter('two_lanes', False).value:
            self.tapes.append(1.5 * lane)
        u = p['ultrasonic']
        self.sensors = {'front': (u['front_x'], 0.0, 0.0)}
        self.distance = {}
        self.pub = self.create_publisher(MarkerArray, '/environment/markers', 10)
        self.create_subscription(PoseWithCovarianceStamped, '/lane/pose', self.draw, 10)
        for name in self.sensors:
            self.create_subscription(
                Range, f'/obstacle/{name}',
                lambda msg, name=name: self.distance.__setitem__(name, msg.range), 10)

    def marker(self, number, kind, colour):
        m = Marker(ns='environment', id=number, type=kind, action=Marker.ADD)
        m.header.frame_id = 'base_footprint'  # stamp 0 = newest position
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = colour
        return m

    def draw(self, msg):
        y, heading = msg.pose.pose.position.y, yaw_of(msg.pose.pose.orientation)
        c, s = math.cos(heading), math.sin(heading)
        out = MarkerArray()
        for i, tape in enumerate(self.tapes):
            m = self.marker(i, Marker.LINE_STRIP, (0.1, 0.9, 0.2, 1.0))
            m.scale.x = self.tape_width
            side = tape - y
            m.points = [Point(x=x * c + side * s, y=side * c - x * s, z=0.005)
                        for x in (-0.5, 1.5)]
            out.markers.append(m)
        for i, (name, (x, y0, angle)) in enumerate(self.sensors.items(), 10):
            m = self.marker(i, Marker.CYLINDER, (0.9, 0.3, 0.1, 0.8))
            d = self.distance.get(name, math.inf)
            if math.isfinite(d):
                m.pose.position.x = x + d * math.cos(angle)
                m.pose.position.y = y0 + d * math.sin(angle)
                m.pose.position.z = 0.15
                m.scale.x = m.scale.y = 0.08
                m.scale.z = 0.3
            else:
                m.action = Marker.DELETE
            out.markers.append(m)
        self.pub.publish(out)


def main():
    run(EnvironmentMarkersNode)
