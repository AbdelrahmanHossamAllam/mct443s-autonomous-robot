"""Build the Gazebo track from robot_params.yaml.

task 0 = empty floor, 1 = one lane, 2 = two lanes with two boxes.
Task 1: lane centre is y = 0.   Task 2: middle tape is y = 0,
right lane centre is y = -lane/2, left lane centre is y = +lane/2.
"""
import sys

import yaml


def box(name, x, y, z, size, colour, solid):
    """Return SDF text for one fixed box (solid=False means only visible)."""
    geom = f'<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>'
    collision = f'<collision name="c">{geom}</collision>' if solid else ''
    return (f'<model name="{name}"><static>true</static><pose>{x} {y} {z} 0 0 0</pose>'
            f'<link name="link">{collision}<visual name="v">{geom}<material>'
            f'<ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse>'
            f'<specular>0.05 0.05 0.05 1</specular></material></visual></link></model>\n')


def tape_lines(task, track):
    lane = track['lane_width']
    return {0: [], 1: [-lane / 2, lane / 2], 2: [-lane, 0.0, lane]}[task]


def make_world(task, params, light=0.8, box1_x=None, box2_x=None, overhead=False):
    tr = params['track']
    length, lane, size = tr['length'], tr['lane_width'], tr['box_size']
    body = ''
    for i, y in enumerate(tape_lines(task, tr)):
        body += box(f'tape{i}', length / 2, y, 0.0005, (length, tr['tape_width'], 0.001),
                    '0.03 0.03 0.03', False)
    if task == 2:
        x1 = tr['box1_x'] if box1_x is None else box1_x
        x2 = tr['box2_x'] if box2_x is None else box2_x
        body += box('box1', x1, -lane / 2, size / 2, (size,) * 3, '0.55 0.38 0.2', True)
        body += box('box2', x2, lane / 2, size / 2, (size,) * 3, '0.55 0.38 0.2', True)
    if overhead:  # only for checking the track, the robot never uses it
        body += ('<model name="overhead"><static>true</static>'
                 f'<pose>{length / 2} 0 6 0 1.570796 1.570796</pose><link name="link">'
                 '<sensor name="cam" type="camera"><topic>/overhead</topic>'
                 '<update_rate>5</update_rate><camera><horizontal_fov>1.4835</horizontal_fov>'
                 '<image><width>2200</width><height>400</height></image>'
                 '<clip><near>0.1</near><far>20</far></clip></camera></sensor></link></model>')
    plane = '<geometry><plane><normal>0 0 1</normal><size>30 10</size></plane></geometry>'
    systems = ''.join(
        f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}">{extra}</plugin>\n'
        for f, n, extra in [
            ('physics', 'Physics', ''), ('user-commands', 'UserCommands', ''),
            ('scene-broadcaster', 'SceneBroadcaster', ''), ('imu', 'Imu', ''),
            ('sensors', 'Sensors', '<render_engine>ogre2</render_engine>')])
    return f'''<?xml version="1.0"?>
<sdf version="1.9"><world name="track">
<physics name="p" type="ignored"><max_step_size>0.002</max_step_size>
<real_time_factor>1.0</real_time_factor></physics>
{systems}<scene><ambient>{light / 2} {light / 2} {light / 2} 1</ambient>
<background>0.7 0.7 0.7 1</background><shadows>true</shadows></scene>
<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
<diffuse>{light} {light} {light} 1</diffuse><specular>0.1 0.1 0.1 1</specular>
<direction>-0.3 0.2 -0.9</direction></light>
<model name="floor"><static>true</static><link name="link">
<collision name="c">{plane}</collision><visual name="v">{plane}<material>
<ambient>0.75 0.75 0.75 1</ambient><diffuse>0.75 0.75 0.75 1</diffuse></material></visual>
</link></model>
{body}</world></sdf>
'''


def main():
    """Usage: world_generator <task> <params.yaml> <output.sdf>."""
    with open(sys.argv[2]) as f:
        params = yaml.safe_load(f)
    with open(sys.argv[3], 'w') as f:
        f.write(make_world(int(sys.argv[1]), params))


if __name__ == '__main__':
    main()
