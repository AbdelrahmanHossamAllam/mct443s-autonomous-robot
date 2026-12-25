"""Motion controller: follow the wanted lane and stop after the finish.

In : /lane/pose           sideways distance and heading, from the camera
     /odometry/filtered   distance driven, from the EKF
     /lane_change/target_y  wanted lane centre (Task 1: no message, stays 0)
     /obstacle/front      only to brake if the road ahead stays blocked
Out: /cmd_vel             speed and turn rate, 50 times per second
     /motion/aim_point    the Pure Pursuit point, for RViz
"""
import math

from geometry_msgs.msg import PointStamped, PoseWithCovarianceStamped, Twist
from motion_controller.lane_change_path import LaneChangePath
from motion_controller.pure_pursuit import next_speed, turn_rate
from nav_msgs.msg import Odometry
from rclpy.node import Node
from robot_description.node_tools import clamp, run, yaw_of
from robot_description.robot_params import load_params
from sensor_msgs.msg import Range
from std_msgs.msg import Float64

PERIOD = 0.02


class MotionControllerNode(Node):
    def __init__(self):
        super().__init__('motion_controller_node')
        p = load_params()
        self.c, self.accel = p['control'], p['motor']['max_accel']
        self.top_speed = self.declare_parameter('speed', self.c['speed']).value
        self.sensor_x = p['ultrasonic']['front_x']
        self.stop_distance = p['obstacle']['stop_distance']
        self.path = LaneChangePath()
        self.front, self.driven_at_front = math.inf, 0.0
        self.total = p['track']['length'] + self.c['stop_after_finish']
        self.lane = self.start_time = self.last_xy = None
        self.driven = self.driven_when_seen = self.speed = 0.0
        self.stopped = False
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(PoseWithCovarianceStamped, '/lane/pose', self.on_lane, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 20)
        self.aim_pub = self.create_publisher(PointStamped, '/motion/aim_point', 10)
        self.create_subscription(Float64, '/lane_change/target_y', self.on_target, 10)
        self.create_subscription(Range, '/obstacle/front',
                                 self.on_front, 10)
        self.create_timer(PERIOD, self.control)

    def on_lane(self, msg):
        self.lane = (msg.pose.pose.position.y, yaw_of(msg.pose.pose.orientation))
        if msg.pose.covariance[7] < 0.5:  # tape really seen, not only predicted
            self.driven_when_seen = self.driven

    def on_front(self, msg):
        self.front, self.driven_at_front = msg.range, self.driven

    def on_target(self, msg):
        """Use a shorter curve when the box is already near."""
        room = self.front - (self.driven - self.driven_at_front) + self.sensor_x
        length = clamp(1.2 * room, self.c['lane_change_shortest'], self.c['lane_change_length'])
        self.path.set_target(msg.data, self.driven, length)

    def on_odom(self, msg):
        xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.last_xy and self.lane and self.speed > 0:
            # only the part along the road counts, not the sideways part
            self.driven += math.dist(xy, self.last_xy) * math.cos(self.lane[1])
        self.last_xy = xy

    def control(self):
        if self.lane is None or self.last_xy is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        self.start_time = self.start_time or now
        if now - self.start_time < self.c['start_delay']:
            return
        out = Twist()
        if not self.stopped:
            left = self.total - self.driven
            lost = self.driven - self.driven_when_seen > self.c['max_lost_distance']
            if left < 0.01 or lost:
                self.stopped, self.speed = True, 0.0
                self.get_logger().info(
                    f'STOP: {"lane lost" if lost else "finished"}, drove {self.driven:.2f} m, '
                    f'last saw tape at {self.driven_when_seen:.2f} m')
            else:
                # Distance to the box now = last reading minus what we drove since then
                box = self.front - (self.driven - self.driven_at_front) - self.stop_distance
                self.speed = next_speed(self.speed, self.top_speed, min(left, box),
                                        self.accel, PERIOD)
                y, heading = self.lane
                ahead = max(self.c['lookahead'], self.c['lookahead_time'] * self.speed)
                y_wanted = self.path.y_at(self.driven + ahead)
                out.linear.x = self.speed
                out.angular.z = turn_rate(y, heading, y_wanted, self.speed, ahead)
                self.show_aim(y, heading, y_wanted, ahead)
        self.pub.publish(out)

    def show_aim(self, y, heading, y_wanted, ahead):
        point = PointStamped()
        point.header.stamp = self.get_clock().now().to_msg()
        point.header.frame_id = 'base_footprint'
        side = y_wanted - y
        point.point.x = ahead * math.cos(heading) + side * math.sin(heading)
        point.point.y = side * math.cos(heading) - ahead * math.sin(heading)
        self.aim_pub.publish(point)


def main():
    run(MotionControllerNode)
