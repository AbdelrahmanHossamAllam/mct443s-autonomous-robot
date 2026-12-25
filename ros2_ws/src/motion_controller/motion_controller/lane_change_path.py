"""Smooth S-shaped path from one lane centre to another (only math, no ROS here).

y = y_start + (y_end - y_start) * (10u^3 - 15u^4 + 6u^5),   u = part of the change done, 0 to 1
This curve starts and ends straight, so the steering has no sudden jump.
"""
from robot_description.node_tools import clamp


class LaneChangePath:
    def __init__(self):
        self.length = 1.0
        self.start = self.y_start = self.y_end = 0.0

    def set_target(self, y_end, progress, length):
        """Begin a new change here if the wanted lane is different."""
        if abs(y_end - self.y_end) > 0.01:
            self.y_start, self.y_end, self.start = self.y_at(progress), y_end, progress
            self.length = length

    def y_at(self, progress):
        """Return the wanted sideways position at this distance along the road."""
        u = clamp((progress - self.start) / self.length, 0.0, 1.0)
        return self.y_start + (self.y_end - self.y_start) * u ** 3 * (10 - 15 * u + 6 * u * u)
