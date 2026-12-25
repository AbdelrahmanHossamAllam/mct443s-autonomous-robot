"""Score one run with the simulator's true pose, which the robot itself never uses.

Usage: score_task_run <task> <result.json> [box1_x box2_x]
Tape touch: the part of a rear wheel on the floor overlaps a tape. In Task 2, crossing the
middle tape to reach the other lane is counted separately.
Collision: the robot outline overlaps a box. Time: first movement until rear axle at 10 m.
"""
import json
import math
import sys

import cv2
from gazebo_sim.world_generator import tape_lines
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from robot_description.node_tools import yaw_of
from robot_description.robot_params import load_params


def wheels_on(tape, y, yaw, p):
    """Return True if either rear wheel is on this tape."""
    reach = p['wheels']['width'] / 2 * math.cos(yaw) + p['track']['tape_width'] / 2
    half = p['wheels']['separation'] / 2 * math.cos(yaw)
    return any(abs(y + side * half - tape) < reach for side in (-1, 1))


def outline(x, y, yaw, p):
    """Corners of the robot parts: body with sensors, left wheel, right wheel."""
    ch, wh, us = p['chassis'], p['wheels'], p['ultrasonic']
    front, wide = us['front_x'] + 0.005, ch['width'] / 2
    r, near = wh['radius'], (wh['separation'] - wh['width']) / 2
    boxes = [(-ch['axle_to_back'], front, -wide, wide), (-r, r, near, near + wh['width']),
             (-r, r, -near - wh['width'], -near)]
    c, s = math.cos(yaw), math.sin(yaw)
    return [np.array([(x + a * c - b * s, y + a * s + b * c) for a, b in
                      ((x0, y0), (x1, y0), (x1, y1), (x0, y1))], np.float32)
            for x0, x1, y0, y1 in boxes]


def gap(part, box):
    """Smallest distance between two rectangles (0 if they overlap)."""
    if cv2.intersectConvexConvex(part, box)[0] > 0:
        return 0.0
    return min(-cv2.pointPolygonTest(b, (float(q[0]), float(q[1])), True)
               for a, b in ((part, box), (box, part)) for q in a)


def events(flags):
    """List (first, last) positions of every unbroken group of True."""
    out, start = [], None
    for i, f in enumerate([*flags, False]):
        if f and start is None:
            start = i
        elif not f and start is not None:
            out.append((start, i - 1))
            start = None
    return out


def record():
    rclpy.init()
    n = Node('score_task_run', parameter_overrides=[Parameter('use_sim_time', value=True)])
    path = []
    n.create_subscription(Odometry, '/ground_truth/odom', lambda m: path.append((
        m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
        m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))), 100)
    still = 0
    while still < 50:  # it has moved and then stood still for 1 s
        rclpy.spin_once(n, timeout_sec=0.5)
        if len(path) > 51 and path[-1][1] - path[0][1] > 0.5:
            still = still + 1 if math.dist(path[-1][1:3], path[-2][1:3]) < 1e-5 else 0
        if path and path[-1][0] - path[0][0] > 45:
            break
    return path


def main():
    task, p = int(sys.argv[1]), load_params()
    track = p['track']
    lane, size = track['lane_width'], track['box_size'] / 2
    path = record()
    start = next((r for r in path if math.dist(r[1:3], path[0][1:3]) > 0.002), path[-1])
    end = next((r for r in path if r[1] >= track['length']), None)
    run = [r for r in path if start[0] <= r[0] <= (end or path[-1])[0]]
    tapes = tape_lines(task, track)
    middle = [0.0] if task == 2 else []
    touches = sum(len(events([wheels_on(t, r[2], r[3], p) for r in run]))
                  for t in tapes if t not in middle)
    crossings, changing = 0, [False] * len(run)
    for a, b in (events([wheels_on(0.0, r[2], r[3], p) or abs(r[2]) < 0.1 for r in run])
                 if middle else []):
        if run[a][2] * run[b][2] < 0:
            crossings += 1
            changing[a:b + 1] = [True] * (b + 1 - a)
        else:
            touches += 1  # touched the middle tape without changing lane
    boxes = []
    if task == 2:
        xs = [float(v) for v in sys.argv[3:5]] or [track['box1_x'], track['box2_x']]
        for x, y in zip(xs, (-lane / 2, lane / 2)):
            boxes.append(np.array([(x - size, y - size), (x + size, y - size),
                                   (x + size, y + size), (x - size, y + size)], np.float32))
    gaps = [[min(gap(part, b) for part in outline(*r[1:4], p)) for r in path] for b in boxes]
    centre = [math.copysign(lane / 2, r[2]) if task == 2 else 0.0 for r in run]
    # centre error is judged when driving straight in a lane, after the first metre
    straight = [abs(r[2] - c) for r, c, k in zip(run, centre, changing)
                if not k and abs(r[3]) < math.radians(3) and r[1] > 1.0]
    result = {
        'finished': end is not None,
        'time_s': round(end[0] - start[0], 2) if end else None,
        'mean_error_mm': round(1000 * float(np.mean(straight or [math.nan])), 1),
        'max_error_mm': round(1000 * max(straight or [math.nan]), 1),
        'tape_touches': touches, 'lane_changes': crossings,
        'collisions': sum(len(events([g <= 0 for g in gs])) for gs in gaps),
        'nearest_box_mm': round(1000 * min(map(min, gaps))) if gaps else None,
        'max_angle_deg': round(math.degrees(max(abs(r[3]) for r in run)), 1),
        'stopped_at_m': round(path[-1][1], 2),
        'path': [[round(r[1], 3), round(r[2], 4)] for r in path[::5]],
    }
    with open(sys.argv[2], 'w') as f:
        json.dump(result, f)
