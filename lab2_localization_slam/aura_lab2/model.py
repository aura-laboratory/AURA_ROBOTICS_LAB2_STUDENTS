"""Differential-drive motion and reproducible synthetic sensor data."""

from math import cos, pi, sin

import numpy as np

DT = 0.1
STEPS = 600
WHEEL_RADIUS = 0.05
TRACK_WIDTH = 0.30


def wrap(angle):
    return (angle + pi) % (2 * pi) - pi


def wheel_motion(left, right):
    """Return forward displacement in metres and change in yaw in radians."""
    return WHEEL_RADIUS * (left + right) / 2, WHEEL_RADIUS * (right - left) / TRACK_WIDTH


def integrate(pose, distance, turn, method="midpoint"):
    x, y, heading = pose
    if method != "euler":
        heading += turn / 2
    return np.array([
        x + distance * cos(heading),
        y + distance * sin(heading),
        wrap(pose[2] + turn),
    ])
