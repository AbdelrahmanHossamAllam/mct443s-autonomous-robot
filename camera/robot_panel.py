#!/usr/bin/env python3
"""Control page of the robot. It runs on the Raspberry Pi and starts by itself with the Pi.

Open  http://<Pi address>:8080  on a phone or laptop: live video, wheel RPM, START and STOP.
The robot never drives until START is pressed. After START it does not need the phone any more.

START runs   ros2 launch robot_bringup robot.launch.py task:=1 drive:=true speed:=<from RPM>
STOP  ends the ESP32 link first. The ESP32 then stops the motors 0.3 s later.
The full output of the last run is in ~/robot_log.txt
"""
import glob
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import signal
import subprocess
import threading
import time
from urllib.parse import parse_qs, urlparse

from camera_view import CAM, draw, open_camera, write
import cv2
from cv_bridge import CvBridge
from lane_detection.lane_finder_opencv import LaneFinder
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from robot_description.robot_params import load_params
from sensor_msgs.msg import Image, JointState, Range

P = load_params()
RPM_MIN, RPM_MAX = 40, 190              # above 158 the ESP32 holds the faster wheel at 158, the highest safe speed
LOG = os.path.expanduser('~/robot_log.txt')
SHOW = ('STOP:', 'ERROR', 'ESP32:', 'CHANGING', 'BLOCKED', 'KEEP_LANE', 'Webcam', 'RuntimeError')
PAGE = """<!doctype html><meta name=viewport content="width=device-width,initial-scale=1">
<title>Robot</title><style>
body{margin:0;background:#1b1d22;color:#eee;font:18px sans-serif;text-align:center}
img{width:100%;max-width:1100px;display:block;margin:auto}
button{font-size:24px;padding:16px 24px;margin:6px;border:0;border-radius:8px;color:#fff}
.go{background:#218739}.stop{background:#c62828;width:92%;font-size:34px}
input{width:80%;max-width:600px}#log{font:14px monospace;text-align:left;margin:10px;white-space:pre-wrap}
</style><img src=/stream><h2 id=state>...</h2>
<button class=stop onclick="send('stop')">STOP</button><br>
Wheel speed: <b id=r>70</b> RPM = <b id=v></b> m/s<br>
<input id=rpm type=range min=MIN max=MAX step=5 value=70 oninput=show()><br>
<button class=go onclick="send('start?task=1&rpm='+rpm.value)">START Task 1</button>
<button class=go onclick="send('start?task=2&rpm='+rpm.value)">START Task 2</button>
<div id=info></div><div id=log></div><script>
const $=i=>document.getElementById(i),rpm=$('rpm')
function show(){$('r').textContent=rpm.value;$('v').textContent=(rpm.value*METRES/60).toFixed(2)}
async function send(x){const a=await fetch('/'+x,{method:'POST'});const t=await a.text();if(t)alert(t)}
async function poll(){try{const s=await(await fetch('/state')).json()
$('state').textContent=s.state;$('info').textContent=s.info;$('log').textContent=s.log}
catch(e){$('state').textContent='NO CONNECTION TO THE ROBOT'}setTimeout(poll,500)}
show();poll()</script>"""
METRES = 2 * math.pi * P['wheels']['radius']      # one wheel turn


class Robot:
    def __init__(self):
        self.lock = threading.Lock()
        self.process, self.task, self.rpm, self.cancel = None, 0, 0, False
        self.picture = self.jpeg = self.raw = None
        self.camera_free = threading.Event()
        self.lines_time = self.wheels_time = 0.0
        self.wheels, self.last_ticks, self.front = (0, 0), None, None
        rclpy.init()
        self.bridge, self.node = CvBridge(), rclpy.create_node('robot_panel')
        q = qos_profile_sensor_data
        self.node.create_subscription(Image, '/camera/image_raw', self.on_image, q)
        self.node.create_subscription(JointState, '/encoder_ticks', self.on_ticks, q)
        self.node.create_subscription(Range, '/ultrasonic/front', self.on_front, q)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()
        threading.Thread(target=self.video, daemon=True).start()

    # ---------- values from the running robot ----------
    def on_image(self, msg):
        self.picture = self.bridge.imgmsg_to_cv2(msg, 'bgr8').copy()

    def on_ticks(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_ticks is None or t < self.last_ticks[0]:
            self.last_ticks = (t, *msg.position)
        elif t - self.last_ticks[0] > 0.4:
            turn = P['encoder']['ticks_per_wheel_rev'] * (t - self.last_ticks[0]) / 60
            self.wheels = [(a - b) / turn for a, b in zip(msg.position, self.last_ticks[1:])]
            self.last_ticks, self.wheels_time = (t, *msg.position), time.time()

    def on_front(self, msg):
        self.front = msg.range

    # ---------- start and stop ----------
    def running(self):
        return self.process is not None

    def start(self, task, rpm):
        """Return an empty text, or the reason why the robot cannot start."""
        with self.lock:
            if self.running():
                return 'It is already running. Press STOP first.'
            if task not in (1, 2) or not RPM_MIN <= rpm <= RPM_MAX:
                return 'Wrong task or RPM.'
            if not glob.glob('/dev/ttyUSB*'):
                return 'ESP32 not found. Check its USB cable.'
            if time.time() - self.lines_time > 1:
                return 'The camera does not see the lane. Put the robot in the lane first.'
            self.task, self.rpm, self.picture, self.last_ticks = task, rpm, None, None
            self.camera_free.clear()
            self.cancel = False
            self.process = 'starting'           # the video thread now lets go of the camera
            self.camera_free.wait(5)
            if self.cancel:                     # STOP was pressed meanwhile
                self.process = None
                return 'Stopped before the start.'
            with open(LOG, 'w') as log:
                self.process = subprocess.Popen(
                    ['ros2', 'launch', 'robot_bringup', 'robot.launch.py', f'task:={task}',
                     'drive:=true', f'speed:={rpm * METRES / 60:.3f}'],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            threading.Thread(target=self.watch, args=(self.process,), daemon=True).start()
            return ''

    def stop(self):
        self.cancel = True
        process = self.process
        if not isinstance(process, subprocess.Popen):
            return
        # Without the link the ESP32 hears nothing and stops the motors
        subprocess.run(['pkill', '-KILL', '-g', str(process.pid), '-f', 'esp32_link_node'])
        self.signal(process, signal.SIGINT)
        try:
            process.wait(5)
        except subprocess.TimeoutExpired:
            pass
        self.signal(process, signal.SIGKILL)

    @staticmethod
    def signal(process, number):
        try:
            os.killpg(process.pid, number)
        except ProcessLookupError:
            pass

    def watch(self, process):
        """Wait for the end of the run, then give the camera back to the live video."""
        while process.poll() is None:
            if 'STOP:' in self.log():           # finished, or lane lost
                time.sleep(1.5)
                self.stop()
            time.sleep(0.3)
        self.signal(process, signal.SIGKILL)    # nothing may stay behind
        self.process = None

    @staticmethod
    def log():
        try:
            with open(LOG, errors='ignore') as f:
                lines = [x.strip() for x in f if any(w in x for w in SHOW)]
        except OSError:
            return ''
        return '\n'.join(x.split(']: ')[-1][:120] for x in lines
                         if 'process has died' not in x and 'guard_condition' not in x)

    def state(self):
        live = time.time() - self.wheels_time < 1.5
        front = self.front if self.front is not None and math.isfinite(self.front) else None
        return {
            'state': f'RUNNING: Task {self.task}, {self.rpm} RPM' if self.running() else
                     'READY' if time.time() - self.lines_time < 1 else 'STOPPED, no lane in view',
            'info': (f'left {self.wheels[0]:.0f} RPM, right {self.wheels[1]:.0f} RPM, front '
                     + (f'{front * 100:.0f} cm' if front else 'free')) if live else '',
            'log': '\n'.join(self.log().split('\n')[-8:])}

    # ---------- live video ----------
    def video(self):
        finder, camera, lost, fps, last, shown = LaneFinder(P), None, 0, 0.0, time.time(), 0.0
        while True:
            if self.running():
                if camera is not None:
                    camera.release()
                    camera = None
                self.camera_free.set()
                picture, self.picture = self.picture, None
                if picture is None:
                    time.sleep(0.01)
                    if time.time() - last > 1.5:
                        self.message('Starting, or no picture from the camera')
                    continue
            else:
                camera = camera or open_camera()
                if camera is None:
                    self.message('NO CAMERA. Check its USB plug.')
                    time.sleep(0.5)
                    continue
                ok, picture = camera.read()
                if not ok:
                    camera.release()
                    camera, lost = None, lost + 1
                    continue
            now = time.time()
            fps, last = 0.9 * fps + 0.1 / max(now - last, 1e-3), now
            if now - shown > 0.06:
                shown, self.raw = now, picture.copy()
                view, found = draw(picture, finder, fps, lost)
                if found:
                    self.lines_time = now
                self.jpeg = cv2.imencode('.jpg', view, [cv2.IMWRITE_JPEG_QUALITY, 60])[1].tobytes()

    def message(self, text):
        empty = np.zeros((CAM['height'], CAM['width'] * 2, 3), np.uint8)
        write(empty, text, 2)
        self.jpeg = cv2.imencode('.jpg', empty)[1].tobytes()


class Page(BaseHTTPRequestHandler):
    def answer(self, data, kind='text/plain'):
        self.send_response(200)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        url = urlparse(self.path)
        if url.path == '/stop':
            robot.stop()
            self.answer(b'')
        elif url.path == '/start':
            q = parse_qs(url.query)
            try:
                text = robot.start(int(q['task'][0]), int(q['rpm'][0]))
            except (KeyError, ValueError):
                text = 'Wrong task or RPM.'
            self.answer(text.encode())

    def do_GET(self):
        if self.path == '/state':
            self.answer(json.dumps(robot.state()).encode(), 'application/json')
        elif self.path == '/snapshot' and robot.raw is not None:
            self.answer(cv2.imencode('.png', robot.raw)[1].tobytes(), 'image/png')
        elif self.path == '/stream':
            self.stream()
        else:
            page = PAGE.replace('MIN', str(RPM_MIN)).replace('MAX', str(RPM_MAX))
            self.answer(page.replace('METRES', f'{METRES:.4f}').encode(), 'text/html')

    def stream(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=picture')
        self.end_headers()
        sent = None
        try:
            while True:
                if robot.jpeg is not None and robot.jpeg is not sent:
                    sent = robot.jpeg
                    self.wfile.write(b'--picture\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                     + str(len(sent)).encode() + b'\r\n\r\n' + sent + b'\r\n')
                time.sleep(0.03)
        except OSError:
            pass                                # the browser was closed

    def log_message(self, *args):
        pass


if __name__ == '__main__':
    robot = Robot()
    if os.path.exists(LOG):
        os.remove(LOG)                          # do not show an old run
    signal.signal(signal.SIGTERM, lambda *a: (robot.stop(), os._exit(0)))
    print('Control page on port 8080', flush=True)
    try:
        ThreadingHTTPServer(('', 8080), Page).serve_forever()
    except KeyboardInterrupt:
        robot.stop()
        os._exit(0)
