"""Pure Pursuit steering and speed ramp (only math, no ROS here).

Pure Pursuit: choose a point on the wanted line, a fixed distance ahead (lookahead),
and drive along the circle that passes through it.

  angle to point   alpha = asin((y_wanted - y) / lookahead) - heading
  circle curvature k     = 2 * sin(alpha) / lookahead
  turn rate        w     = speed * k

Short lookahead = quick but shaky. Long lookahead = smooth but slow to correct.
"""
import math

from robot_description.node_tools import clamp


def turn_rate(y, heading, y_wanted, speed, lookahead):
    """Return the turn rate (rad/s, left is +) that leads to the wanted line."""
    side = clamp((y_wanted - y) / lookahead, -0.7, 0.7)
    alpha = math.asin(side) - heading
    return speed * 2 * math.sin(alpha) / lookahead


def next_speed(speed, top_speed, distance_left, accel, dt):
    """Speed up gently, and slow down in time to stop: v = sqrt(2 * a * distance)."""
    braking_limit = math.sqrt(2 * accel * max(0.0, distance_left))
    return min(speed + accel * dt, top_speed, braking_limit)
