"""Turns a ROS lidar message into (x, y) points around the rover."""

import numpy as np


def scan_to_points(message):
    """Lidar hits as points, x forward and y left. The lidar sits at the rover's centre."""
    ranges = np.asarray(message.ranges, dtype=float)
    angles = message.angle_min + message.angle_increment * np.arange(len(ranges))
    good = np.isfinite(ranges) & (ranges >= message.range_min) & (ranges <= message.range_max)
    ranges, angles = ranges[good], angles[good]
    return np.stack([ranges * np.cos(angles), ranges * np.sin(angles)], axis=-1)
