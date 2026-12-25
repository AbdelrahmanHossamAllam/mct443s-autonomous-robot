"""Test robot driving: drive straight, then turn, and compare odometry with the true pose."""
import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter


def pose(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    return p.x, p.y, p.z, yaw


class RobotDrivingTest(Node):
    def __init__(self):
        super().__init__('test_robot_driving', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.odom = self.truth = self.ekf = None
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', pose(m)), 10)
        self.create_subscription(Odometry, '/odometry/filtered',
                                 lambda m: setattr(self, 'ekf', pose(m)), 10)
        self.max_tilt = 0.0
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_tilt, 10)
        self.create_subscription(Odometry, '/ground_truth/odom',
                                 lambda m: setattr(self, 'truth', pose(m)), 10)

    def on_tilt(self, msg):
        q = msg.pose.pose.orientation
        tilt = math.acos(max(-1.0, min(1.0, 1 - 2 * (q.x ** 2 + q.y ** 2))))
        self.max_tilt = max(self.max_tilt, math.degrees(tilt))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def drive(self, v, w, seconds):
        """Send one speed command for a time; return total true turn angle."""
        start, turned, last = self.now(), 0.0, self.truth[3]
        while self.now() - start < seconds:
            msg = Twist()
            msg.linear.x, msg.angular.z = v, w
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            step = self.truth[3] - last
            turned += math.atan2(math.sin(step), math.cos(step))
            last = self.truth[3]
        return turned


def main():
    rclpy.init()
    n = RobotDrivingTest()
    while n.odom is None or n.truth is None or n.ekf is None or n.now() == 0:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.drive(0.0, 0.0, 1.5)
    t0, o0, e0 = n.truth, n.odom, n.ekf
    n.drive(0.4, 0.0, 5.0)
    n.drive(0.0, 0.0, 1.5)
    t1, o1, e1 = n.truth, n.odom, n.ekf
    true_d = math.hypot(t1[0] - t0[0], t1[1] - t0[1])
    odom_d = math.hypot(o1[0] - o0[0], o1[1] - o0[1])
    turn_errors = []
    for w in (1.0, -1.0):  # left, then right
        before = n.odom[3]
        turned = n.drive(0.0, w, 4.0) + n.drive(0.0, 0.0, 1.0)
        diff = n.odom[3] - before - turned
        turn_errors.append(abs(math.atan2(math.sin(diff), math.cos(diff))))
        print(f'true turn {turned:.3f} rad, commanded {4 * w:.1f} rad')
    diff = (n.ekf[3] - e0[3]) - (n.truth[3] - t0[3])
    ekf_yaw = abs(math.atan2(math.sin(diff), math.cos(diff)))
    ekf_d = math.hypot(e1[0] - e0[0], e1[1] - e0[1])
    checks = [
        ('does not tip when starting, stopping or turning: tilt < 1 deg', n.max_tilt, 1.0, 'deg'),
        ('rests on floor: height error < 3 mm', abs(t0[2]), 0.003, 'm'),
        ('straight: sideways drift < 1 cm', abs(t1[1] - t0[1]), 0.01, 'm'),
        ('straight: odometry error < 2 cm', abs(true_d - odom_d), 0.02, 'm'),
        ('straight: 2.0 m commanded, error < 10 cm', abs(true_d - 2.0), 0.10, 'm'),
        ('left turn: odometry error < 0.1 rad', turn_errors[0], 0.10, 'rad'),
        ('right turn: odometry error < 0.1 rad', turn_errors[1], 0.10, 'rad'),
        ('EKF: distance error < 2 cm', abs(ekf_d - true_d), 0.02, 'm'),
        ('EKF: final heading error < 0.1 rad', ekf_yaw, 0.10, 'rad'),
    ]
    print(f'true distance {true_d:.3f} m, odometry {odom_d:.3f} m')
    ok = True
    for name, value, limit, unit in checks:
        ok &= value < limit
        print(f'{"PASS" if value < limit else "FAIL"}  {name}: {value:.4f} {unit}')
    print('test_robot_driving', 'PASSED' if ok else 'FAILED')
    n.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)
