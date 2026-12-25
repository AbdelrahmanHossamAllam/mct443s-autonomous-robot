#!/usr/bin/env python3
"""Live webcam view in a browser, on the Raspberry Pi or the laptop.

python3 camera_view.py        exposure from robot_params.yaml
python3 camera_view.py 30     exposure 30 ms: brighter, but more blur
python3 camera_view.py ros    while the robot program runs: shows the pictures of webcam_node
(The first two need the camera for themselves, so the robot program must be stopped.)
Then open  http://<Pi address>:8080  on the laptop. Stop with Ctrl+C.

Left:  the camera picture. The yellow line is its middle.
Right: the floor from above, as lane detection sees it. Green = tape found, red = not enough tape.
       It is correct only after the camera position is measured in robot_params.yaml.
"""
import glob
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import math
import os
import sys
import threading
import time

import cv2
from lane_detection.lane_finder_opencv import LaneFinder
import numpy as np
from robot_description.robot_params import load_params

CAM = load_params()['camera']
FROM_ROS = sys.argv[1:] == ['ros']
EXPOSURE = (float(sys.argv[1]) if len(sys.argv) > 1 and not FROM_ROS
            else CAM['exposure'] * 1000)   # ms
PAGE = (b'<title>Robot camera</title><body style="margin:0;background:#222">'
        b'<img src="/stream" style="width:100%">')
latest = None      # the newest picture, as JPEG


class RosCamera:
    """Gives the pictures of webcam_node in the same way as cv2.VideoCapture."""

    def __init__(self):
        from cv_bridge import CvBridge
        import rclpy
        from sensor_msgs.msg import Image
        self.rclpy, self.bridge, self.message = rclpy, CvBridge(), None
        rclpy.init()
        self.node = rclpy.create_node('camera_view')
        self.node.create_subscription(Image, '/camera/image_raw', self.on_image, 1)

    def on_image(self, message):
        self.message = message

    def read(self):
        while self.message is None:
            self.rclpy.spin_once(self.node, timeout_sec=1.0)
        message, self.message = self.message, None
        return True, self.bridge.imgmsg_to_cv2(message, 'bgr8').copy()


def open_camera():
    if FROM_ROS:
        return RosCamera()
    found = sorted(glob.glob(f'/dev/v4l/by-id/*{CAM["usb_name"]}*index0'))
    if not found:
        return None
    camera = cv2.VideoCapture(found[0], cv2.CAP_V4L2)
    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, CAM['width'])
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, CAM['height'])
    camera.set(cv2.CAP_PROP_FPS, CAM['fps'])
    camera.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)                # 1 = manual
    camera.set(cv2.CAP_PROP_EXPOSURE, EXPOSURE * 10)         # unit: 0.1 ms
    return camera if camera.isOpened() else None


def write(picture, text, row):
    cv2.putText(picture, text, (10, 25 * row), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
    cv2.putText(picture, text, (10, 25 * row), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 1)


def draw(picture, finder, fps, lost):
    side, heading, mask = finder.find(picture)
    found = side is not None
    floor = np.full((*mask.shape, 3), 60, np.uint8)
    floor[mask] = (0, 255, 0) if found else (0, 0, 255)
    floor = cv2.resize(floor, (CAM['height'] * mask.shape[1] // mask.shape[0], CAM['height']),
                       interpolation=cv2.INTER_NEAREST)
    light = cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY).mean()
    middle = CAM['width'] // 2
    cv2.line(picture, (middle, 0), (middle, CAM['height']), (0, 255, 255), 1)
    write(picture, f'{fps:.0f} pictures/s   brightness {light:.0f}/255   disconnects {lost}', 1)
    write(floor, f'side {side * 100:.1f} cm   angle {math.degrees(heading):.1f} deg'
          if found else 'no lane found', 1)
    cv2.putText(floor, 'LINES: YES' if found else 'LINES: NO', (10, CAM['height'] - 20),
                cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 255, 0) if found else (0, 0, 255), 4)
    return np.hstack([picture, floor]), found


def work():
    global latest
    finder, camera, lost, fps, last = LaneFinder(load_params()), None, 0, 0.0, time.time()
    shown = 0.0
    while True:
        if camera is None:
            camera = open_camera()
            if camera is None:
                empty = np.zeros((CAM['height'], CAM['width'], 3), np.uint8)
                write(empty, f'NO CAMERA. Check its USB plug.   disconnects {lost}', 2)
                latest = cv2.imencode('.jpg', empty)[1].tobytes()
                time.sleep(1)
                continue
            print('Camera open', flush=True)
        ok, picture = camera.read()
        if not ok:
            lost += 1
            print(f'{time.strftime("%H:%M:%S")} camera lost, number {lost}', flush=True)
            camera.release()
            camera = None
            continue
        now = time.time()
        fps, last = 0.9 * fps + 0.1 / max(now - last, 1e-3), now
        if now - shown > 0.045:          # about 15 to 20 pictures per second for the browser
            shown = now
            view, _ = draw(picture, finder, fps, lost)
            latest = cv2.imencode('.jpg', view, [cv2.IMWRITE_JPEG_QUALITY, 60])[1].tobytes()


class Page(BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200)
        if self.path != '/stream':
            self.send_header('Content-Type', 'text/html')
            self.end_headers()
            self.wfile.write(PAGE)
            return
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=picture')
        self.end_headers()
        sent = None
        try:
            while True:
                if latest is not None and latest is not sent:
                    sent = latest
                    self.wfile.write(b'--picture\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                     + str(len(sent)).encode() + b'\r\n\r\n' + sent + b'\r\n')
                time.sleep(0.03)
        except OSError:
            pass                         # the browser was closed

    def log_message(self, *args):
        pass


if __name__ == '__main__':
    threading.Thread(target=work, daemon=True).start()
    print('Open http://<address>:8080 in a browser. Stop with Ctrl+C.', flush=True)
    try:
        ThreadingHTTPServer(('', 8080), Page).serve_forever()
    except KeyboardInterrupt:
        os._exit(0)                      # end the camera thread too
