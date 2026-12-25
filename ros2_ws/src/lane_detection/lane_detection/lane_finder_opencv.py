"""Find the tape in one camera picture with OpenCV (no ROS here).

Steps:
 1. Top view: camera height and tilt are known, so each floor point maps to one pixel.
 2. Black-hat filter: keeps dark things NARROWER than 5.5 cm. Tape passes, wide
    shadows and boxes do not. We compare with the nearby floor, so light level cancels.
 3. Heading: try many angles. At the right angle the tape pixels stack in one sharp peak.
    Tapes are one lane width apart, so positions are folded: every tape adds to that peak.
 4. Straight line fit (least squares) on the pixels in the peak gives exact values.
 5. Folding cannot say WHICH lane we are in, so we pick the answer closest to the
    prediction. The robot moves about 1 cm between pictures and lanes are 40 cm apart.
"""
import math

import cv2
import numpy as np

RES = 0.005                    # top view: 5 mm per pixel
X_NEAR, X_FAR = 0.35, 1.25     # floor area used, metres ahead of the rear axle
Y_HALF = 0.70
MIN_PIXELS = 150


class LaneFinder:
    """The vision part, without ROS, so it can be tested alone."""

    def __init__(self, params):
        cam = params['camera']
        self.lane = params['track']['lane_width']
        f = cam['width'] / 2 / math.tan(cam['hfov'] / 2)
        s, c, h = math.sin(cam['tilt_down']), math.cos(cam['tilt_down']), cam['z']
        cu, cv = cam['width'] / 2, cam['height'] / 2
        # floor point (X ahead of camera, Y left) -> picture pixel
        floor_to_pix = np.array([[cu * c, -f, cu * h * s],
                                 [cv * c - f * s, 0, cv * h * s + f * h * c],
                                 [c, 0, h * s]])
        # top view pixel (col, row) -> floor point; row 0 is far, col 0 is left
        top_to_floor = np.array([[0, -RES, X_FAR - cam['x']], [-RES, 0, Y_HALF], [0, 0, 1]])
        # the camera is mounted turned a little sideways (left is +)
        cy, sy = math.cos(cam['yaw']), math.sin(cam['yaw'])
        turn = np.array([[cy, sy, 0], [-sy, cy, 0], [0, 0, 1]])
        self.H = floor_to_pix @ turn @ top_to_floor
        self.size = (int(2 * Y_HALF / RES), int((X_FAR - X_NEAR) / RES))
        white = np.full((cam['height'], cam['width']), 255, np.uint8)
        valid = self.top_view(white)
        self.valid = cv2.erode(valid, np.ones((3, 9), np.uint8)) > 250
        self.angles = np.radians(np.arange(-45, 46, 1.0))
        self.kernel = np.ones((1, 11), np.uint8)

    def top_view(self, img):
        return cv2.warpPerspective(img, self.H, self.size,
                                   flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)

    def find(self, bgr):
        """Return (sideways position folded to one lane, heading, mask) or (None, None, mask)."""
        grey = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (5, 5), 0)
        top = self.top_view(grey)
        floor = cv2.morphologyEx(top, cv2.MORPH_CLOSE, self.kernel).astype(np.float32)
        mask = ((floor - top) > 0.25 * floor + 4) & self.valid
        rows, cols = np.nonzero(mask)
        if len(rows) < MIN_PIXELS:
            return None, None, mask
        x, y = X_FAR - rows * RES, Y_HALF - cols * RES

        # Step 3: fold and count for every angle
        step = max(1, len(x) // 1500)
        xs, ys, bins = x[::step, None], y[::step, None], 40
        across = (ys * np.cos(self.angles) + xs * np.sin(self.angles)) / self.lane
        idx = np.floor((across % 1.0) * bins).astype(int) % bins
        cells = idx + np.arange(len(self.angles)) * bins  # one number for each (angle, position)
        counts = np.bincount(cells.ravel(), minlength=len(self.angles) * bins)
        counts = counts.reshape(len(self.angles), bins)
        counts += np.roll(counts, 1, axis=1) + np.roll(counts, -1, axis=1)
        a, b = np.unravel_index(counts.argmax(), counts.shape)
        heading, phase = self.angles[a], (b + 0.5) / bins * self.lane

        # Step 4: y = slope*x + offset, using all tapes together
        for limit in (0.03, 0.015):
            across = y * math.cos(heading) + x * math.sin(heading) - phase
            k = np.round(across / self.lane)
            good = np.abs(across - k * self.lane) < limit
            if good.sum() < MIN_PIXELS or np.ptp(x[good]) < 0.15 or good.mean() < 0.5:
                return None, None, mask
            slope, offset = np.polyfit(x[good], y[good] - k[good] * self.lane / math.cos(heading), 1)
            heading = -math.atan(slope)
            phase = offset * math.cos(heading)
        # Tapes are half a lane from the lane centre
        side = self.lane / 2 - phase
        return (side + self.lane / 2) % self.lane - self.lane / 2, heading, mask
