"""Finds separate objects in lidar scans and follows them over time.

Each object gets a Kalman filter: it predicts where the object should be, then
corrects that guess with what the lidar actually saw. Doing this over and over
gives a steady estimate of position and velocity from noisy measurements.

This has to be done in a fixed frame. Seen from a moving rover, everything
appears to move.
"""

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import linear_sum_assignment

MEASUREMENT_NOISE = 0.03  # metres: how much a measured centre jumps about
ACCELERATION = 0.2  # m/s^2: how quickly objects are expected to change speed
MATCH_DISTANCE = 0.35  # metres: further than this can't be the same object
FORGET_TIME = 1.0  # seconds without being seen before a track is dropped
COMPARE_TIME = 1.2  # seconds over which to check whether something has moved
MOVED_DISTANCE = 0.06  # metres it has to move in that time
STILL_MOVING_TIME = 6.0  # an object that moved this recently may move again


@dataclass
class Track:
    number: int
    state: np.ndarray  # x, y, velocity x, velocity y
    spread: np.ndarray  # how uncertain the state is
    size: np.ndarray
    started: float
    last_seen: float
    last_moved: float = -math.inf
    points: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=int))
    history: deque = field(default_factory=deque)  # recent (time, position)

    @property
    def position(self):
        return self.state[:2]

    @property
    def velocity(self):
        return self.state[2:]

    def predict(self, elapsed):
        step = np.eye(4)
        step[0, 2] = step[1, 3] = elapsed
        self.state = step @ self.state
        push = np.array([elapsed**2 / 2, elapsed])
        noise = np.outer(push, push) * ACCELERATION**2
        growth = np.zeros((4, 4))
        growth[np.ix_([0, 2], [0, 2])] = growth[np.ix_([1, 3], [1, 3])] = noise
        self.spread = step @ self.spread @ step.T + growth

    def correct(self, centre):
        surprise = centre - self.state[:2]
        total = self.spread[:2, :2] + np.eye(2) * MEASUREMENT_NOISE**2
        gain = self.spread[:, :2] @ np.linalg.inv(total)
        self.state = self.state + gain @ surprise
        self.spread = self.spread - gain @ self.spread[:2, :]


def find_objects(points, split_gap=0.15, max_size=0.6):
    """Group points, in the order the lidar saw them, into small objects.

    Returns a list of (point numbers, centre, size). Anything larger than
    max_size is treated as a wall and left out.
    """
    if len(points) == 0:
        return []
    jumps = np.hypot(*np.diff(points, axis=0).T) > split_gap
    groups = np.split(np.arange(len(points)), np.flatnonzero(jumps) + 1)
    # The scan is a full circle, so the first and last groups may be one object.
    if len(groups) > 1 and np.hypot(*(points[0] - points[-1])) <= split_gap:
        groups[0] = np.concatenate([groups.pop(), groups[0]])
    found = []
    for group in groups:
        low, high = points[group].min(axis=0), points[group].max(axis=0)
        if len(group) >= 3 and np.hypot(*(high - low)) <= max_size:
            found.append((group, (low + high) / 2, high - low))
    return found


class ObjectTracker:
    def __init__(self, finder=find_objects):
        self.finder = finder  # how to pick objects out of a scan
        self.tracks = []
        self.time = None
        self.next_number = 1

    def update(self, points, time, *details):
        """Take in a new scan. Returns the objects seen in it.

        Any details are passed on to the function that picks out objects.
        """
        points = np.asarray(points, dtype=float).reshape(-1, 2)
        objects = self.finder(points, *details)
        if self.time is not None:
            for track in self.tracks:
                track.predict(max(time - self.time, 0.0))
        self.time = time

        matched = set()
        if self.tracks and objects:
            centres = np.array([centre for _, centre, _ in objects])
            sizes = np.array([size for _, _, size in objects])
            places = np.array([track.position for track in self.tracks])
            old_sizes = np.array([track.size for track in self.tracks])
            cost = (np.hypot(*(places[:, None] - centres[None]).transpose(2, 0, 1))
                    + 0.5 * np.abs(old_sizes[:, None] - sizes[None]).max(axis=2))
            # Pair them up so the total distance over all pairs is smallest.
            for track_index, object_index in zip(*linear_sum_assignment(cost)):
                if cost[track_index, object_index] > MATCH_DISTANCE:
                    continue
                track, (group, centre, size) = self.tracks[track_index], objects[object_index]
                track.correct(centre)
                track.size = 0.8 * track.size + 0.2 * size
                track.last_seen, track.points = time, group
                if self.is_moving_now(track):
                    track.last_moved = time
                matched.add(object_index)

        self.tracks = [track for track in self.tracks if time - track.last_seen <= FORGET_TIME]
        for index, (group, centre, size) in enumerate(objects):
            if index not in matched:
                self.tracks.append(Track(
                    self.next_number, np.array([*centre, 0.0, 0.0]),
                    np.diag([0.03, 0.03, 0.3, 0.3])**2, size, time, time, points=group))
                self.next_number += 1
        return [track for track in self.tracks if track.last_seen == time]

    def is_moving_now(self, track):
        """Compare where it is with where it was about a second ago.

        This notices slow movement sooner than the velocity estimate does,
        because small errors in position matter less over a longer time.
        """
        track.history.append((track.last_seen, track.position.copy()))
        while len(track.history) > 1 and track.history[1][0] <= track.last_seen - COMPARE_TIME:
            track.history.popleft()
        then, place = track.history[0]
        return (track.last_seen - then >= 0.6
                and math.dist(track.position, place) > MOVED_DISTANCE)

    def movers(self):
        """Objects seen in the latest scan that are moving or were a moment ago."""
        return [track for track in self.tracks if track.last_seen == self.time
                and self.time - track.last_moved < STILL_MOVING_TIME]
