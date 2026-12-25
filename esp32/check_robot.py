#!/usr/bin/env python3
"""Check the main ESP32 program from the Raspberry Pi (no ROS2 needed).

python3 check_robot.py          sensors only, the motors stay off (battery disconnected)
python3 check_robot.py drive    turns the wheels. WHEELS MUST BE IN THE AIR
Stop at any time with Ctrl+C: the ESP32 stops the motors 0.3 s later.
"""
import glob
import math
import sys
import time

import serial

TICKS = 1557.0     # per wheel turn, same as in robot_esp32.ino


class Robot:
    def __init__(self):
        ports = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))
        if not ports:
            sys.exit('ESP32 not found. Check the USB cable.')
        self.s = serial.Serial(ports[0], 115200, timeout=0.01)
        self.data, self.distance, self.angle, self.text = None, None, 0.0, b''
        self.restart()

    def restart(self):
        """Restart the ESP32, then wait until it has measured the gyro zero."""
        try:
            self.s.dtr, self.s.rts = False, True
            time.sleep(0.1)
            self.s.rts = False
        except OSError:
            pass
        print('Keep the robot still ...')
        end = time.time() + 15
        while time.time() < end:
            if 'I,READY' in self.read():
                return
        sys.exit('No READY from the ESP32. Is robot_esp32 uploaded?')

    def read(self):
        self.text += self.s.read(256)
        *lines, self.text = self.text.split(b'\n')
        lines = [x.decode(errors='ignore').strip() for x in lines]
        for x in lines:
            f = x.split(',')
            try:
                if f[0] == 'D' and len(f) == 5:
                    new = [int(f[1]) / 1000, int(f[2]), int(f[3]), float(f[4])]
                    if self.data and math.isfinite(new[3]):
                        self.angle += math.degrees(new[3] * (new[0] - self.data[0]))
                    self.data = new
                elif f[0] == 'U' and len(f) == 2:
                    self.distance = float(f[1])
                elif f[0] in 'IE' and len(f) == 2:
                    print('ESP32:', f[1])
            except ValueError:
                pass      # a damaged line
        return lines

    def drive(self, left, right, seconds, send=True):
        """Return the average RPM of both wheels during the last half of this time."""
        end, half, start = time.time() + seconds, time.time() + seconds / 2, None
        while time.time() < end:
            if send:
                self.s.write(f'V {left} {right}\n'.encode())
            until = time.time() + 0.02
            while time.time() < until:
                self.read()
            if start is None and time.time() > half:
                start = self.data
        dt = self.data[0] - start[0]
        return [(self.data[i] - start[i]) / TICKS / dt * 60 for i in (1, 2)]


def sensors(robot):
    print('Turn each wheel FORWARD by hand: its number must go up.')
    print('Turn the robot 90 degrees LEFT: the angle must become about +90.')
    print('Move a box in front of the ultrasonic. Leave with Ctrl+C.')
    while True:
        end = time.time() + 0.5
        while time.time() < end:
            robot.read()
        if robot.data:
            _, left, right, gyro = robot.data
            angle = f'{robot.angle:6.1f}' if math.isfinite(gyro) else 'NO MPU6050'
            print(f'left turns {left / TICKS:6.2f}   right turns {right / TICKS:6.2f}   '
                  f'angle {angle}   distance {robot.distance} cm')


def drive(robot):
    input('Wheels in the air, battery connected? Press Enter to start ')
    ok = True
    for name, left, right in (('forward', 60, 60), ('forward', 119, 119),
                              ('curve', 80, 110), ('backward', -50, -50)):
        result = robot.drive(left, right, 4)
        good = all(abs(a - b) < 0.05 * abs(b) for a, b in zip(result, (left, right)))
        ok &= good
        print(f'{"PASS" if good else "FAIL"}  {name}: wanted {left} {right}, '
              f'measured {result[0]:.1f} {result[1]:.1f}')
        robot.drive(0, 0, 1)
    robot.drive(60, 60, 2)
    result = robot.drive(0, 0, 3, send=False)      # say nothing: the motors must stop
    good = max(map(abs, result)) < 1
    ok &= good
    print(f'{"PASS" if good else "FAIL"}  stops by itself when the Pi is silent')
    print('ALL PASS' if ok else 'NOT YET: send me this output')


if __name__ == '__main__':
    try:
        (drive if 'drive' in sys.argv[1:2] else sensors)(Robot())
    except KeyboardInterrupt:
        print('\nStopped.')
