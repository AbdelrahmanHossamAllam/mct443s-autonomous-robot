"""Real robot only: talk with the ESP32 over USB. The messages are explained in robot_esp32.ino.

In : /motor/cmd_vel      wanted speed and turn rate
Out: /encoder_ticks      total ticks, left and right
     /imu                turn rate only
     /ultrasonic/front   distance (inf = no echo)

  wheel speed = v -/+ w * L / 2       L = distance between the wheels
  RPM         = wheel speed / (2*pi*R) * 60

If the cable comes loose or the ESP32 restarts, this node ends and the launch file stops
everything. The ESP32 stops the motors by itself when no messages arrive for 0.3 s.
"""
import glob
import math
import time

from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.time import Time
from robot_description.node_tools import run
from robot_description.robot_params import load_params
from sensor_msgs.msg import Imu, JointState, Range
import serial


class Esp32LinkNode(Node):
    def __init__(self):
        super().__init__('esp32_link_node')
        p = load_params()
        self.wheels, self.sonar = p['wheels'], p['ultrasonic']
        self.gyro_variance = p['noise']['gyro_std'] ** 2
        ports = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))
        port = self.declare_parameter('port', ports[0] if ports else '').value
        if not port:
            raise RuntimeError('ESP32 not found. Check the USB cable.')
        self.serial = serial.Serial(port, 115200, timeout=0, write_timeout=0.1)
        self.text, self.ready, self.last_ms, self.offset = b'', False, None, None
        self.ticks_pub = self.create_publisher(JointState, '/encoder_ticks', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu', 10)
        self.range_pub = self.create_publisher(Range, '/ultrasonic/front', 10)
        self.create_subscription(Twist, '/motor/cmd_vel', self.on_cmd, 1)
        self.create_timer(0.01, self.read)
        self.started = self.last_data = self.now()
        self.restart_esp32()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def restart_esp32(self):
        """Press the ESP32's reset through the USB cable, so it measures its gyro zero again."""
        self.get_logger().info('Starting the ESP32. Keep the robot still.')
        try:
            self.serial.dtr, self.serial.rts = False, True
            time.sleep(0.1)
            self.serial.rts = False
            self.serial.reset_input_buffer()
        except OSError:
            pass  # a test port without these signals

    def on_cmd(self, msg):
        if not self.ready:
            return
        turn = msg.angular.z * self.wheels['separation'] / 2
        to_rpm = 60 / (2 * math.pi * self.wheels['radius'])
        left, right = (msg.linear.x - turn) * to_rpm, (msg.linear.x + turn) * to_rpm
        self.serial.write(f'V {left:.1f} {right:.1f}\n'.encode())

    def read(self):
        self.text += self.serial.read(4096)
        *lines, self.text = self.text.split(b'\n')
        for line in lines:
            f = line.decode(errors='ignore').strip().split(',')
            try:
                self.on_line(f)
            except (ValueError, IndexError):
                pass  # a damaged line
        quiet = self.now() - (self.last_data if self.ready else self.started)
        if quiet > (1 if self.ready else 15):
            raise RuntimeError('The ESP32 is silent. Is robot_esp32 uploaded?')

    def on_line(self, f):
        if f[0] == 'I':
            self.get_logger().info('ESP32: ' + f[1])
            if f[1] == 'READY':
                if self.last_ms is not None:
                    raise RuntimeError('The ESP32 restarted. Check its power and USB cable.')
                self.ready, self.last_data = True, self.now()
        elif f[0] == 'E':
            self.get_logger().error('ESP32: ' + f[1])
        elif f[0] == 'D' and len(f) == 5 and self.ready:
            self.on_data(int(f[1]), int(f[2]), int(f[3]), float(f[4]))
        elif f[0] == 'U' and self.ready:
            self.on_distance(float(f[1]) / 100)

    def on_data(self, ms, left, right, turn_rate):
        self.last_ms, self.last_data = ms, self.now()
        stamp = self.stamp(ms / 1000)
        ticks = JointState(name=['left', 'right'], position=[float(left), float(right)])
        ticks.header.stamp = stamp
        self.ticks_pub.publish(ticks)
        if math.isnan(turn_rate):
            self.get_logger().warning('No turn rate from the MPU6050', throttle_duration_sec=5)
            return
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, 'imu_link'
        imu.angular_velocity.z = turn_rate
        imu.angular_velocity_covariance[8] = self.gyro_variance
        imu.orientation_covariance[0] = imu.linear_acceleration_covariance[0] = -1.0  # not given
        self.imu_pub.publish(imu)

    def stamp(self, esp_time):
        """Turn ESP32 time into Pi time.

        USB delays change, so the smallest delay seen is the most correct one. It may grow by
        0.1 ms per second, because the two clocks never run at exactly the same speed.
        """
        difference = self.now() - esp_time
        if self.offset is None or abs(difference - self.offset) > 0.2:
            self.offset = difference
        self.offset = min(self.offset + 2e-6, difference)
        return Time(nanoseconds=int((esp_time + self.offset) * 1e9)).to_msg()

    def on_distance(self, metres):
        s = self.sonar
        msg = Range(radiation_type=Range.ULTRASOUND, field_of_view=s['beam_angle'],
                    min_range=s['range_min'], max_range=s['range_max'])
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'ultrasonic_front'
        near = 0 <= metres <= s['range_max']
        msg.range = max(s['range_min'], metres) if near else math.inf
        self.range_pub.publish(msg)


def main():
    run(Esp32LinkNode)
