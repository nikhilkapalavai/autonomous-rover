"""The simplest useful behaviour: drive forward, and turn away from obstacles."""

import numpy as np

ROVER_FRONT = 0.125
# Wider than the circle the rover's corners sweep, so it can always turn on the spot.
HALF_PATH = 0.18
STOP_GAP = 0.20
CLEAR_GAP = 0.50


class Wanderer:
    def __init__(self, speed=0.25, turn=0.8):
        self.speed = speed
        self.turn = turn
        self.turning = 0  # 0 = driving, 1 = turning left, -1 = turning right

    def choose(self, points):
        """Pick (speed, turn) from lidar points, x forward and y left."""
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        in_path = (np.abs(points[:, 1]) < HALF_PATH) & (points[:, 0] > 0)
        gap = points[in_path, 0].min() - ROVER_FRONT if in_path.any() else np.inf

        if self.turning and gap > CLEAR_GAP:
            self.turning = 0
        elif not self.turning and gap < STOP_GAP:
            # Turn toward the side with more room, and keep turning that way.
            distance = np.minimum(np.hypot(points[:, 0], points[:, 1]), 3.0)
            left = distance[points[:, 1] > 0]
            right = distance[points[:, 1] <= 0]
            more_left = (left.mean() if len(left) else 3.0) >= (right.mean() if len(right) else 3.0)
            self.turning = 1 if more_left else -1

        if self.turning:
            return 0.0, self.turning * self.turn
        # Ease off as something gets close.
        return self.speed * float(np.clip((gap - STOP_GAP) / 0.3 + 0.3, 0.3, 1.0)), 0.0
