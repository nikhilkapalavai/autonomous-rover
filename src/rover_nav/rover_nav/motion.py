"""Estimates which lidar points belong to something that is moving.

It groups the lidar points into objects, finds the same object in an earlier
scan, and divides how far it moved by the time between the scans. This has to be
done in a fixed frame: seen from a moving rover, everything appears to move.
"""

from collections import deque

import numpy as np


class MotionTracker:
    def __init__(self, compare_time=1.0, split_gap=0.15, max_size=0.6,
                 min_speed=0.04, max_speed=0.4):
        self.compare_time = compare_time
        self.split_gap = split_gap  # a bigger jump between points starts a new object
        self.max_size = max_size  # anything larger is treated as a wall
        self.min_speed = min_speed  # slower than this is probably noise
        self.max_speed = max_speed
        self.history = deque()

    def objects(self, points):
        """Group points, in the order the lidar saw them, into small objects."""
        if len(points) == 0:
            return []
        jumps = np.hypot(*np.diff(points, axis=0).T) > self.split_gap
        groups = np.split(np.arange(len(points)), np.flatnonzero(jumps) + 1)
        # The scan is a full circle, so the first and last groups may be one object.
        if len(groups) > 1 and np.hypot(*(points[0] - points[-1])) <= self.split_gap:
            groups[0] = np.concatenate([groups.pop(), groups[0]])
        found = []
        for group in groups:
            low, high = points[group].min(axis=0), points[group].max(axis=0)
            if len(group) >= 3 and np.hypot(*(high - low)) <= self.max_size:
                found.append((group, (low + high) / 2, high - low))
        return found

    def velocities(self, points, time):
        """Velocity of every point, zero for anything that looks still."""
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        result = np.zeros_like(points)
        objects = self.objects(points)
        self.history.append((time, [(centre, size) for _, centre, size in objects]))
        while len(self.history) > 1 and self.history[1][0] <= time - self.compare_time:
            self.history.popleft()
        then, earlier = self.history[0]
        elapsed = time - then
        if elapsed < self.compare_time * 0.5 or not earlier:
            return result
        centres = np.array([centre for centre, _ in earlier])
        for group, centre, size in objects:
            shifts = centre - centres
            nearest = int(np.argmin(np.hypot(*shifts.T)))
            velocity = shifts[nearest] / elapsed
            same_size = np.abs(size - earlier[nearest][1]).max() < 0.12
            if same_size and self.min_speed <= np.hypot(*velocity) <= self.max_speed:
                result[group] = velocity
        return result
