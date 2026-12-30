"""Notices when the rover is getting nowhere and points it at open space."""

import math

import numpy as np

from rover_nav.avoidance import Settings

# When stuck, getting out matters more than driving nicely: backing up is fine and
# staying put is not. If it is already closer to something than the usual margin, it
# may make any move that brings it no closer. Otherwise nothing would be allowed.
# This is not used all the time, because it makes the rover too calm about things
# drifting toward it that it hasn't noticed are moving.
ESCAPING = Settings(weight_idle=1.5, weight_reverse=0.0, weight_gap=0.5, leave_tight_spots=True)


class Escape:
    """Call route() at every decision. It returns None unless the rover is stuck."""

    def __init__(self, stuck_time=8.0, escape_time=3.0):
        self.stuck_time = stuck_time    # seconds without moving 20 cm
        self.escape_time = escape_time  # how long to head for open space
        self.reset()

    def reset(self):
        self.progress = None  # (time, x, y) when the rover last got somewhere new
        self.until = -math.inf
        self.place = None

    def active(self, now):
        return now < self.until

    def route(self, pose, points, now):
        """Two points on the map to follow: here, and the most open place nearby.

        pose: (x, y, heading) on the map. points: lidar hits seen from the rover.
        """
        here = pose[:2]
        if self.progress is None or math.dist(here, self.progress[1:]) > 0.2:
            self.progress = (now, *here)
        if self.active(now):
            return [here, self.place]
        if now - self.progress[0] < self.stuck_time or len(points) == 0:
            return None
        distance = np.hypot(points[:, 0], points[:, 1])
        angle = np.arctan2(points[:, 1], points[:, 0])
        directions = np.linspace(-math.pi, math.pi, 24, endpoint=False)
        apart = np.abs(np.angle(np.exp(1j * (angle[:, None] - directions))))
        room = np.where(apart < 0.3, distance[:, None], np.inf).min(axis=0)
        room = np.where(np.isfinite(room), room, 0)
        best = int(np.argmax(room))
        reach = min(float(room[best]), 0.8)
        direction = pose[2] + directions[best]
        self.place = (here[0] + reach * math.cos(direction), here[1] + reach * math.sin(direction))
        self.until = now + self.escape_time
        self.progress = (now, *here)
        return [here, self.place]
