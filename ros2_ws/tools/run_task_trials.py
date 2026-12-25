#!/usr/bin/python3
"""Run a task many times with random start, light and (Task 2) box positions, and save a table.

Usage: run_task_trials.py <task> <runs> <at the same time> <output folder>
"""
from concurrent.futures import ThreadPoolExecutor
import csv
import json
import os
import random
import subprocess
import sys

task, count, parallel, out = int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
here = os.path.dirname(os.path.abspath(__file__))
rng = random.Random(443)  # same "random" runs every time, so results can be compared
trials = [{'run': i + 1, 'start_offset_mm': round(rng.uniform(-50, 50)),
           'start_angle_deg': round(rng.uniform(-5, 5), 1),
           'light': round(rng.uniform(0.25, 1.0), 2)} for i in range(count)]

if task == 2:
    for t in trials:  # run 1 uses the places from the brief
        first = t['run'] == 1
        t['box1_x'] = 4.0 if first else round(rng.uniform(3.5, 4.5), 2)
        t['box2_x'] = 8.0 if first else round(rng.uniform(7.5, 8.5), 2)


def go(t):
    name = f'{out}/run_{t["run"]:02d}'
    args = (f'task:={task} y:={t["start_offset_mm"] / 1000} yaw:={t["start_angle_deg"] * 0.0174533} '
            f'light:={t["light"]} seed:={t["run"]}')
    boxes = [str(t[k]) for k in ('box1_x', 'box2_x') if k in t]
    if boxes:
        args += f' box1_x:={boxes[0]} box2_x:={boxes[1]}'
    if os.path.exists(name + '.json'):
        os.remove(name + '.json')
    subprocess.run([here + '/run_gazebo_test.sh', str(t['run']), name + '.log', args, 'ros2', 'run',
                    'simulation_tests', 'score_task_run', str(task), name + '.json', *boxes],
                   capture_output=True, check=False)
    if not os.path.exists(name + '.json'):
        return {**t, 'finished': 'NO RESULT'}
    with open(name + '.json') as f:
        r = json.load(f)
    r.pop('path')
    return {**t, **r}


with ThreadPoolExecutor(parallel) as pool:
    rows = list(pool.map(go, trials))
keys = max((list(r) for r in rows), key=len)
with open(out + '/summary.csv', 'w', newline='') as f:
    writer = csv.DictWriter(f, keys)
    writer.writeheader()
    writer.writerows(rows)
print(*keys, sep=' | ')
for r in rows:
    print(*(r.get(k, '') for k in keys), sep=' | ')
