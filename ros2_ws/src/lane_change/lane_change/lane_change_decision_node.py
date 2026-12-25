"""Lane-change decision: a small state machine. It never knows where the boxes are.

In : /obstacle/front              filtered distance straight ahead
     /lane/pose                   where we are across the road
Out: /lane_change/target_y        centre of the wanted lane (0 = start lane, left is +)
     /lane_change/state           KEEP_LANE, CHANGING or BLOCKED

KEEP_LANE  box ahead in our lane                        -> CHANGING
           box ahead but too near to pass               -> BLOCKED
CHANGING   centred in the new lane and straight again   -> KEEP_LANE
BLOCKED    the way ahead becomes free                   -> KEEP_LANE

There is one ultrasonic, so the other lane cannot be checked before moving into it. This is
enough for the brief, where the two boxes are 4 m apart. Boxes side by side are not handled.

Why the sensor means "our lane": its beam is 15 degrees wide. At 1.4 m it reaches only 18 cm
to each side, and a box in the other lane starts 25 cm away. This is true only while the robot
is centred and straight, so new decisions are made only then.
"""
import math

from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from robot_description.node_tools import run, yaw_of
from robot_description.robot_params import load_params
from sensor_msgs.msg import Range
from std_msgs.msg import Float64, String

CENTRED, STRAIGHT = 0.05, math.radians(4)


class LaneChangeDecisionNode(Node):
    def __init__(self):
        super().__init__('lane_change_decision_node')
        p = load_params()
        self.o, self.lane_width = p['obstacle'], p['track']['lane_width']
        self.distance = None  # metres to the nearest thing ahead
        self.in_left_lane, self.state = False, 'KEEP_LANE'
        self.target_pub = self.create_publisher(Float64, '/lane_change/target_y', 10)
        self.state_pub = self.create_publisher(String, '/lane_change/state', 10)
        self.create_subscription(Range, '/obstacle/front', self.on_front, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/lane/pose', self.decide, 10)

    def on_front(self, msg):
        self.distance = msg.range

    def target(self):
        return self.lane_width if self.in_left_lane else 0.0

    def decide(self, msg):
        if self.distance is not None:  # wait until the sensor has answered
            settled = (abs(msg.pose.pose.position.y - self.target()) < CENTRED
                       and abs(yaw_of(msg.pose.pose.orientation)) < STRAIGHT)
            if self.state == 'CHANGING':
                if settled:
                    self.set_state('KEEP_LANE')
            elif settled:
                self.check_road()
            elif self.distance < self.o['trigger_distance']:
                self.get_logger().info(
                    f'NOT CHANGING YET: front {self.distance:.2f} m, not centred or straight: '
                    f'{(msg.pose.pose.position.y - self.target()) * 100:.1f} cm, '
                    f'{math.degrees(yaw_of(msg.pose.pose.orientation)):.1f} degrees',
                    throttle_duration_sec=1)
        self.target_pub.publish(Float64(data=self.target()))
        self.state_pub.publish(String(data=self.state))

    def check_road(self):
        if self.distance > self.o['trigger_distance']:
            self.set_state('KEEP_LANE')
        elif self.distance < self.o['min_change_distance']:
            self.set_state('BLOCKED')
        else:
            self.in_left_lane = not self.in_left_lane
            self.set_state('CHANGING')

    def set_state(self, state):
        if state != self.state:
            self.state = state
            self.get_logger().info(f'{state}: front {self.distance:.2f} m')


def main():
    run(LaneChangeDecisionNode)
