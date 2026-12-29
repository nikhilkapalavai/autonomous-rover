"""Shapes and distances on the floor plan. No ROS or Webots needed."""

import math
from dataclasses import dataclass

import numpy as np

# The rover's outline in metres, centred on the point between its wheels.
ROVER_LENGTH = 0.25
ROVER_WIDTH = 0.206


@dataclass(frozen=True)
class Box:
    x: float
    y: float
    length: float
    width: float
    angle: float = 0.0


@dataclass(frozen=True)
class Circle:
    x: float
    y: float
    radius: float


def distance_to_shape(points, shape):
    """Distance from each (x, y) point to a shape, 0 if the point is inside."""
    points = np.asarray(points, dtype=float)
    offset = points - (shape.x, shape.y)
    if isinstance(shape, Circle):
        return np.maximum(np.hypot(offset[..., 0], offset[..., 1]) - shape.radius, 0.0)
    cos, sin = math.cos(shape.angle), math.sin(shape.angle)
    along = np.abs(offset[..., 0] * cos + offset[..., 1] * sin) - shape.length / 2
    across = np.abs(offset[..., 1] * cos - offset[..., 0] * sin) - shape.width / 2
    return np.hypot(np.maximum(along, 0.0), np.maximum(across, 0.0))


def corners(box):
    cos, sin = math.cos(box.angle), math.sin(box.angle)
    half_length, half_width = box.length / 2, box.width / 2
    signs = np.array([(1, 1), (-1, 1), (-1, -1), (1, -1)])
    local = signs * (half_length, half_width)
    return local @ np.array([[cos, sin], [-sin, cos]]) + (box.x, box.y)


def _boxes_overlap(a, b):
    corners_a, corners_b = corners(a), corners(b)
    for angle in (a.angle, a.angle + math.pi / 2, b.angle, b.angle + math.pi / 2):
        axis = (math.cos(angle), math.sin(angle))
        shadow_a, shadow_b = corners_a @ axis, corners_b @ axis
        if shadow_a.max() < shadow_b.min() or shadow_b.max() < shadow_a.min():
            return False
    return True


def rover_clearance(x, y, heading, shape):
    """Gap between the rover's outline and a shape, 0 if they touch."""
    rover = Box(x, y, ROVER_LENGTH, ROVER_WIDTH, heading)
    if isinstance(shape, Circle):
        gap = distance_to_shape((shape.x, shape.y), rover) - shape.radius
        return max(float(gap), 0.0)
    if _boxes_overlap(rover, shape):
        return 0.0
    # The closest points of two separate rectangles always include a corner.
    return float(min(distance_to_shape(corners(rover), shape).min(),
                     distance_to_shape(corners(shape), rover).min()))
