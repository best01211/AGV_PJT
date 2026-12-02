"""Small geometry helpers. Units: metres, radians, map frame (x right, y up)."""
import math
from typing import NamedTuple


class Pose(NamedTuple):
    x: float
    y: float
    yaw: float


def wrap_angle(angle):
    """Normalise an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, low, high):
    return max(low, min(high, value))


def distance(ax, ay, bx, by):
    return math.hypot(bx - ax, by - ay)
