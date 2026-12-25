"""Draw where the camera and sensors sit, using the config file. Usage: sensor_layout_drawing <png>."""
import math
import sys

import matplotlib
matplotlib.use('Agg')
from matplotlib.patches import Circle, Polygon, Rectangle  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from robot_description.robot_params import load_params  # noqa: E402

BODY, TYRE, CAM, SONAR, IMU = '#cfe0f3', '#444444', '#d62728', '#1a8f3c', '#8e44ad'


def turned_box(x, y, depth, width, yaw, colour):
    """Box whose FRONT middle is at (x, y), pointing along yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(x + a * c - b * s, y + a * s + b * c) for a, b in
           ((0, -width / 2), (0, width / 2), (-depth, width / 2), (-depth, -width / 2))]
    return Polygon(pts, facecolor=colour, edgecolor='black', zorder=5)


def beam(x, y, angle, half, length, colour):
    ends = [(x + length * math.cos(angle + k), y + length * math.sin(angle + k))
            for k in (-half, half)]
    return Polygon([(x, y), *ends], facecolor=colour, alpha=0.18, edgecolor=colour, zorder=1)


def dim(ax, a, b, text, offset):
    ax.annotate('', a, b, arrowprops={'arrowstyle': '<->', 'color': 'black', 'lw': 1})
    ax.text((a[0] + b[0]) / 2 + offset[0], (a[1] + b[1]) / 2 + offset[1], text,
            ha='center', va='center', fontsize=9,
            bbox={'facecolor': 'white', 'edgecolor': 'none', 'pad': 1})


def label(ax, xy, text_at, text, colour):
    ax.annotate(text, xy, text_at, color=colour, fontsize=10, fontweight='bold', ha='center',
                va='center', arrowprops={'arrowstyle': '-', 'color': colour}, zorder=9)


def main():
    p = load_params()
    cm = {k: {n: v * 100 for n, v in p[k].items()} for k in
          ('chassis', 'wheels', 'caster', 'camera', 'imu', 'ultrasonic')}
    ch, wh, ca, cam, imu, us = cm.values()
    tilt = p['camera']['tilt_down']
    half = p['ultrasonic']['beam_angle'] / 2
    back, front = -ch['axle_to_back'], ch['length'] - ch['axle_to_back']
    low, high = ch['ground_clearance'], ch['ground_clearance'] + ch['height']
    thick = ch['plate_thickness']
    plates = [low + i * (ch['height'] - thick) / 2 for i in range(3)]
    beams_x, beam_w = (ch['beam_front_x'], ch['beam_back_x']), ch['beam_size']
    fig, axes = plt.subplots(2, 2, figsize=(17, 13))
    top, sid, fro, tab = axes.flat

    top.set_title('TOP VIEW (front is to the right)')
    top.add_patch(Rectangle((back, -ch['width'] / 2), ch['length'], ch['width'],
                            facecolor=BODY, edgecolor='black', zorder=2))
    for s in (-1, 1):
        top.add_patch(Rectangle((-wh['radius'], s * wh['separation'] / 2 - wh['width'] / 2),
                                2 * wh['radius'], wh['width'], facecolor=TYRE, zorder=2))
    for x in beams_x:
        for s in (-1, 1):
            top.add_patch(Rectangle((x - beam_w / 2, s * ch['beam_y'] - beam_w / 2), beam_w, beam_w,
                                    facecolor='black', zorder=4))
    label(top, (beams_x[1], -ch['beam_y']), (-3, -13), 'support beams', 'black')
    top.axvline(0, color='grey', ls=':', lw=1)
    top.add_patch(Circle((ca['x'], 0), ca['radius'], facecolor='none', edgecolor='grey', ls='--',
                         zorder=3))
    top.text(ca['x'] - 1.4, 0, 'caster\n(under)', fontsize=8, color='grey', ha='right', va='center',
             zorder=4)
    top.add_patch(beam(us['front_x'], 0, 0, half, 16, SONAR))
    top.add_patch(turned_box(us['front_x'], 0, 1.5, 4.5, 0, SONAR))
    top.add_patch(turned_box(cam['x'] + 0.4, 0, 0.8, 2.5, 0, CAM))
    top.add_patch(turned_box(imu['x'] + 1, imu['y'], 2, 1.5, 0, IMU))
    label(top, (cam['x'], 0.8), (9, 11), 'Camera', CAM)
    label(top, (imu['x'], imu['y'] + 0.8), (3.2, 5), 'IMU, on middle layer', IMU)
    label(top, (us['front_x'], 0), (25, 0), 'Ultrasonic', SONAR)
    dim(top, (0, -14), (front, -14), f'{front:.1f}', (0, 0))
    dim(top, (back, -14), (0, -14), f'{-back:.1f}', (0, 0))
    w = wh['separation'] + wh['width']
    dim(top, (-7.5, -w / 2), (-7.5, w / 2), f'{w:.1f}', (0, 0))
    top.text(0, 14.3, 'rear axle', ha='center', color='grey', fontsize=9)
    top.set_xlim(-10, 34)
    top.set_ylim(-16, 16)

    sid.set_title('SIDE VIEW (front is to the right)')
    sid.axhline(0, color='black', lw=2)
    for z, name in zip(plates, ('bottom', 'middle', 'top')):
        sid.add_patch(Rectangle((back, z), ch['length'], thick, facecolor=BODY, edgecolor='black',
                                zorder=2))
        sid.text(5.2, z + thick / 2, name + ' layer', fontsize=8, ha='center', va='center', zorder=4)
    for x in beams_x:
        sid.add_patch(Rectangle((x - beam_w / 2, low), beam_w, ch['height'], facecolor='black',
                                zorder=2.5))
    sid.add_patch(Circle((0, wh['radius']), wh['radius'], facecolor=TYRE, zorder=3))
    sid.add_patch(Circle((ca['x'], ca['radius']), ca['radius'], facecolor='white',
                         edgecolor='black', zorder=3))
    vf = math.atan(math.tan(p['camera']['hfov'] / 2) * cam['height'] / cam['width'])
    far = cam['z'] / math.tan(tilt + vf)
    sid.add_patch(Polygon([(cam['x'], cam['z']), (cam['x'] + far, 0), (44, 0),
                           (44, cam['z'] - (44 - cam['x']) * math.tan(tilt - vf))],
                          facecolor=CAM, alpha=0.12, zorder=1))
    sid.add_patch(Rectangle((cam['x'] - 0.3, high), 0.6, cam['z'] - high, facecolor='grey', zorder=3))
    sid.add_patch(turned_box(cam['x'] + 0.4, cam['z'], 0.8, 2.3, -tilt, CAM))
    sid.add_patch(turned_box(us['front_x'], us['z'], 1.5, 2, 0, SONAR))
    sid.add_patch(beam(us['front_x'], us['z'], 0, half, 26, SONAR))
    sid.add_patch(turned_box(imu['x'] + 1, imu['z'], 2, 0.5, 0, IMU))
    label(sid, (cam['x'], cam['z'] + 1), (22, 24), 'Camera, 30° down', CAM)
    label(sid, (us['front_x'], us['z']), (31, 10), 'Ultrasonic', SONAR)
    label(sid, (imu['x'], imu['z']), (4, 13), 'IMU, on middle layer', IMU)
    dim(sid, (-8, low), (-8, high), f"{ch['height']:.1f}", (0, 0))
    dim(sid, (20, 0), (20, us['z']), f"{us['z']:.0f}", (0, 0))
    dim(sid, (-5, 0), (-5, cam['z']), f"{cam['z']:.0f}", (0, 8.5))
    dim(sid, (cam['x'], 22.3), (0, 22.3), f"{cam['x']:.0f}", (0, 0))
    sid.text(cam['x'] + far, -1.6, f'camera sees floor from {cam["x"] + far:.0f} cm', color=CAM,
             fontsize=9, ha='left')
    sid.set_xlim(-10, 44)
    sid.set_ylim(-3, 27)

    fro.set_title('FRONT VIEW (looking at the robot)')
    fro.axhline(0, color='black', lw=2)
    for z in plates:
        fro.add_patch(Rectangle((-ch['width'] / 2, z), ch['width'], thick, facecolor=BODY,
                                edgecolor='black', zorder=2))
    for s in (-1, 1):
        fro.add_patch(Rectangle((s * ch['beam_y'] - beam_w / 2, low), beam_w, ch['height'],
                                facecolor='black', zorder=2.5))
    for s in (-1, 1):
        fro.add_patch(Rectangle((s * wh['separation'] / 2 - wh['width'] / 2, 0), wh['width'],
                                2 * wh['radius'], facecolor=TYRE, zorder=1))
    fro.add_patch(Rectangle((-2.25, us['z'] - 1), 4.5, 2, facecolor=SONAR, edgecolor='black',
                            zorder=4))
    for k in (-1, 1):
        fro.add_patch(Circle((k * 1.26, us['z']), 0.75, facecolor='white', edgecolor='black',
                             zorder=5))
    fro.add_patch(Rectangle((-0.3, high), 0.6, cam['z'] - high, facecolor='grey', zorder=3))
    fro.add_patch(Rectangle((-1.25, cam['z'] - 1.1), 2.5, 2.3, facecolor=CAM, edgecolor='black',
                            zorder=5))
    label(fro, (0, cam['z']), (8, 21), 'Camera', CAM)
    label(fro, (0, us['z'] + 1), (0, 14), 'FRONT', SONAR)
    dim(fro, (-ch['width'] / 2, 5), (ch['width'] / 2, 5), f"{ch['width']:.0f}", (0, 0))
    fro.set_xlim(-16, 16)
    fro.set_ylim(-3, 25)

    tab.axis('off')
    rows = [('Camera', cam['x'], 0, cam['z'], '30° down'),
            ('Ultrasonic FRONT', us['front_x'], 0, us['z'], 'straight'),
            ('IMU', imu['x'], imu['y'], imu['z'], 'flat')]
    t = tab.table([[n, f'{x:.1f}', f'{y:+.1f}' if y else '0', f'{z:.1f}', d] for n, x, y, z, d in rows],
                  colLabels=['Part', 'Forward\nof axle', 'Left (+)\nRight (-)', 'Height\nfrom floor',
                             'Direction'], loc='center', cellLoc='center',
                  colWidths=[0.3, 0.16, 0.16, 0.18, 0.18])
    t.auto_set_font_size(False)
    t.set_fontsize(11)
    t.scale(1, 2.6)
    tab.set_title('POSITIONS (all ASSUMED until measured)')
    for ax in (top, sid, fro):
        ax.set_aspect('equal')
        ax.set_xlabel('cm')
        ax.set_ylabel('cm')
    fig.suptitle('Camera and sensor positions, in centimetres', fontsize=17, fontweight='bold')
    fig.tight_layout()
    fig.savefig(sys.argv[1], dpi=110)
