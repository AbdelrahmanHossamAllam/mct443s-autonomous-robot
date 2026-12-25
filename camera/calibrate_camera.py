#!/usr/bin/python3
"""Measure the camera's tilt, height and sideways angle from the two tapes of one lane.

Put the robot in the middle of a straight lane, pointing EXACTLY along it, then run on the Pi:
    python3 ~/camera/calibrate_camera.py          # only shows the values
    python3 ~/camera/calibrate_camera.py save     # also writes them to robot_params.yaml
The control page must be on (pictures come from it). Do this again whenever the camera moves.

How: both tapes are parallel, so in the picture they meet at one point on the horizon.
  tilt   = atan((picture middle row - horizon row) / f)
  height = lane width * cos(tilt) / (how fast the tapes spread apart, pixels per row)
  yaw    = lane angle seen by the lane finder while the robot itself is straight
"""
import math
import os
import re
import sys
import time
import urllib.request

import cv2
import numpy as np
import yaml

sys.path.insert(0, os.path.expanduser('~/ros2_ws/src/lane_detection'))
from lane_detection.lane_finder_opencv import LaneFinder  # noqa: E402

YAML = os.path.expanduser('~/ros2_ws/src/robot_description/config/robot_params.yaml')
PAGE = 'http://localhost:8080/snapshot'
BOTTOM = 478


def dark_lines(bgr):
    """Bright where something dark is narrower than 45 pixels (tape), else near 0."""
    grey = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    dark = cv2.morphologyEx(grey, cv2.MORPH_BLACKHAT, np.ones((1, 45), np.uint8))
    return np.minimum(dark, 30).astype(float)


def search(dark, bottoms):
    """Try many straight lines and return the darkest: (horizon column, horizon row, bottom)."""
    rows, best = np.arange(470, 260, -6), (0,)
    ub = np.array(bottoms)[:, None]
    for v0 in range(140, 225, 5):
        for u0 in range(240, 410, 8):
            u = u0 + (ub - u0) * (rows - v0) / (BOTTOM - v0)
            inside = (u > 3) & (u < 636)
            value = np.where(inside, dark[rows, np.clip(u, 0, 639).astype(int)], 0).sum(1)
            value = np.where(inside.sum(1) > 22, value / np.maximum(inside.sum(1), 1), 0)
            i = value.argmax()
            if value[i] > best[0]:
                best = (value[i], u0, v0, bottoms[i])
    return best[1:]


def fit(dark, line):
    """Exact straight line u = a*v + b close to the found line, or None."""
    u0, v0, ub = line
    points = []
    for v in range(265, 476, 3):
        u = u0 + (ub - u0) * (v - v0) / (BOTTOM - v0)
        lo, hi = max(0, int(u - 10)), min(640, int(u + 11))
        part = dark[v, lo:hi]
        if hi - lo > 10 and part.max() > 10:
            points.append((v, (part * np.arange(lo, hi)).sum() / part.sum()))
    p = np.array(points)
    good = np.ones(len(p), bool)
    for _ in range(5):
        if good.sum() < 30:
            return None
        a, b = np.polyfit(p[good, 0], p[good, 1], 1)
        good = np.abs(p[:, 1] - a * p[:, 0] - b) < 3
    return a, b


def measure(bgr, cam, lane):
    """Return (tilt in rad, height in m), or None if both tapes were not found."""
    dark, lines = dark_lines(bgr), []
    for bottoms in (range(-60, 300, 8), range(340, 720, 8)):
        found = search(dark, bottoms)
        lines.append(fit(dark, found) if found else None)
    if None in lines:
        return None
    (a1, b1), (a2, b2) = lines
    f = cam['width'] / 2 / math.tan(cam['hfov'] / 2)
    tilt = math.atan((cam['height'] / 2 - (b1 - b2) / (a2 - a1)) / f)
    return tilt, lane * math.cos(tilt) / (a2 - a1)


def main():
    with open(YAML) as file:
        text = file.read()
    p, values, pictures = yaml.safe_load(text), [], []
    for _ in range(8):
        data = urllib.request.urlopen(PAGE, timeout=5).read()
        picture = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        found = measure(picture, p['camera'], p['track']['lane_width'])
        if found:
            values.append(found)
            pictures.append(picture)
        time.sleep(0.2)
    if len(values) < 5:
        raise SystemExit(f'Both tapes found in only {len(values)} of 8 pictures. Nothing changed.')
    v = np.array(values)
    tilt, height = np.median(v, axis=0)
    swing = math.degrees(np.ptp(v[:, 0]))
    print(f'tilt {math.degrees(tilt):.1f} degrees, height {height * 100:.1f} cm '
          f'(tilt changed by {swing:.1f} degrees during the test)')
    if swing > 1.0 or not 0.10 < height < 0.35:
        raise SystemExit('Not steady or not believable. Fix the camera firmly. Nothing changed.')
    p['camera'].update(tilt_down=float(tilt), z=float(height), yaw=0.0)
    angles = [a for a in (LaneFinder(p).find(x)[1] for x in pictures) if a is not None]
    if len(angles) < 5 or abs(np.median(angles)) > math.radians(8):
        raise SystemExit('Lane angle not found or over 8 degrees. Straighten the robot and the '
                         'camera. Nothing changed.')
    yaw = np.median(angles)
    print(f'camera turned sideways {math.degrees(yaw):.1f} degrees (left is +)')
    if 'save' in sys.argv:
        note = 'MEASURED (calibrate_camera.py)'
        camera = text.index('\ncamera:')
        head, body = text[:camera], text[camera:]
        body = re.sub(r'\n  z: .*', f'\n  z: {height:.3f}                  # {note}', body, count=1)
        body = re.sub(r'\n  tilt_down: .*', f'\n  tilt_down: {tilt:.4f}         # {note}', body, count=1)
        body = re.sub(r'\n  yaw: .*', f'\n  yaw: {yaw:.4f}              # {note}', body, count=1)
        with open(YAML, 'w') as file:
            file.write(head + body)
        print('Saved. Now restart the page:  sudo systemctl restart robot-panel')


if __name__ == '__main__':
    main()
