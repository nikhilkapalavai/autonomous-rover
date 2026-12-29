"""Obstacle avoidance using the dynamic window approach.

Ten times a second, choose_command() answers one question: given how fast the
rover is moving, where the lidar sees obstacles, and the route it should follow,
what speed and turn rate should it use next?

    1. List the speeds and turns the motors can reach before the next decision.
    2. Predict the curve the rover would drive for each one.
    3. Throw out any curve that would hit something before the rover could stop.
    4. Score the rest and pick the cheapest.

Everything here is in the rover's own view: x is forward, y is left, metres and
radians. There is no ROS code, so it can be tested without a robot.
"""

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Settings:
    # The rover's outline and what its motors can do.
    length: float = 0.25
    width: float = 0.206
    max_speed: float = 0.30
    max_reverse: float = 0.20
    max_turn: float = 1.5
    accel: float = 0.5
    turn_accel: float = 3.0

    # How far ahead to predict, and how finely to search.
    decision_time: float = 0.1
    look_ahead_time: float = 2.0
    time_step: float = 0.1
    speed_choices: int = 7
    turn_choices: int = 15

    # Safety.
    margin: float = 0.05
    reaction_time: float = 0.2
    escape_time: float = 0.8
    comfortable_gap: float = 0.25
    sensor_range: float = 1.5

    # What makes a curve good. Bigger numbers matter more.
    target_distance: float = 0.6
    weight_target: float = 1.0
    weight_heading: float = 0.6
    weight_route: float = 0.8
    weight_gap: float = 2.0
    weight_speed: float = 0.3


@dataclass(frozen=True)
class Choice:
    speed: float
    turn: float
    blocked: bool = False


def predict(speeds, turns, settings):
    """Positions along each curve: arrays of x, y, heading, one row per curve."""
    times = np.arange(1, round(settings.look_ahead_time / settings.time_step) + 1) * settings.time_step
    heading = turns[:, None] * times
    # For a constant speed and turn the path is an arc of a circle. sinc keeps
    # the formula valid when the turn is zero and the arc is a straight line.
    chord = speeds[:, None] * times * np.sinc(heading / 2 / math.pi)
    return chord * np.cos(heading / 2), chord * np.sin(heading / 2), heading


def gaps(x, y, heading, points, velocities, settings):
    """Gap between the rover's outline and the nearest point, at each position.

    Points with a velocity are moved to where they should be at each time step.
    """
    if len(points) == 0:
        return np.full(x.shape, np.inf)
    times = np.arange(1, x.shape[1] + 1, dtype=np.float32)[:, None] * settings.time_step
    x, y, heading = (values.astype(np.float32)[..., None] for values in (x, y, heading))
    dx = points[:, 0] + velocities[:, 0] * times - x
    dy = points[:, 1] + velocities[:, 1] * times - y
    cos, sin = np.cos(heading), np.sin(heading)
    ahead = np.abs(dx * cos + dy * sin) - settings.length / 2
    beside = np.abs(dy * cos - dx * sin) - settings.width / 2
    return np.hypot(np.maximum(ahead, 0), np.maximum(beside, 0)).min(axis=-1)


def thin_out(points, velocities, settings, spacing=0.04):
    """Keep nearby points only, and one per small square, to save time."""
    points = np.asarray(points, dtype=np.float32).reshape(-1, 2)
    if velocities is None:
        velocities = np.zeros_like(points)
    velocities = np.asarray(velocities, dtype=np.float32).reshape(-1, 2)
    near = np.hypot(points[:, 0], points[:, 1]) < settings.sensor_range
    points, velocities = points[near], velocities[near]
    if len(points) == 0:
        return points, velocities
    _, keep = np.unique(np.round(points / spacing).astype(int), axis=0, return_index=True)
    return points[keep], velocities[keep]


def resample(route, spacing=0.05):
    """Turn a route of a few corners into evenly spaced points."""
    route = np.asarray(route, dtype=float)
    if len(route) < 2:
        return route
    lengths = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(route, axis=0).T))])
    wanted = np.append(np.arange(0, lengths[-1], spacing), lengths[-1])
    return np.stack([np.interp(wanted, lengths, route[:, i]) for i in (0, 1)], axis=-1)


def upcoming(route, settings):
    """The next stretch of the route, starting beside the rover."""
    route = resample(route)
    nearest = int(np.argmin(np.hypot(route[:, 0], route[:, 1])))
    steps = np.hypot(*np.diff(route[nearest:], axis=0).T)
    count = int(np.searchsorted(np.cumsum(steps), settings.target_distance)) + 2
    return route[nearest:nearest + count]


def choose_command(speed, turn, points, route, velocities=None, settings=Settings()):
    """Pick the next speed and turn.

    speed, turn: how the rover is moving now.
    points: lidar hits, shape (N, 2).
    route: points to follow, shape (M, 2), ending at the goal.
    velocities: how each lidar hit is moving, shape (N, 2), or None if all are still.
    """
    s = settings
    points, velocities = thin_out(points, velocities, s)
    route = upcoming(route, s)
    target = route[-1]
    to_goal = math.hypot(*target)

    # 1. What can the motors reach before the next decision?
    top_speed = min(s.max_speed, max(0.05, to_goal))  # slow down near the goal
    change, turn_change = s.accel * s.decision_time, s.turn_accel * s.decision_time
    low = max(-s.max_reverse, speed - change)
    high = max(low, min(top_speed, speed + change))
    speeds = np.linspace(low, high, s.speed_choices)
    if low < 0 < high:
        speeds = np.append(speeds, 0.0)
    turns = np.linspace(max(-s.max_turn, turn - turn_change),
                        min(s.max_turn, turn + turn_change), s.turn_choices)
    speeds, turns = (grid.ravel() for grid in np.meshgrid(speeds, turns))

    # 2. Where would each one lead?
    x, y, heading = predict(speeds, turns, s)
    gap = gaps(x, y, heading, points, velocities, s)

    # 3. Drop curves that hit something before the rover could stop.
    hits = gap < s.margin
    first_hit = np.where(hits.any(axis=1), (hits.argmax(axis=1) + 1) * s.time_step, np.inf)
    stop_time = np.maximum(np.abs(speeds) / s.accel, np.abs(turns) / s.turn_accel)
    safe = first_hit > stop_time + s.reaction_time
    if not safe.any():
        # Already too close. Take the curve that opens the gap the most soon,
        # unless staying still is at least as good.
        soon = round(s.escape_time / s.time_step)
        opened = gap[:, :soon].min(axis=1) + gap[:, soon - 1]
        still = np.zeros((1, soon))
        gap_still = gaps(still, still, still, points, velocities, s)[0]
        best = int(np.argmax(opened))
        if opened[best] <= gap_still.min() + gap_still[-1] + 0.002:
            return Choice(0.0, 0.0, blocked=True)
        return Choice(float(speeds[best]), float(turns[best]), blocked=True)

    # 4. Score what is left. Lower is better.
    end = -1
    target_gap = np.hypot(target[0] - x[:, end], target[1] - y[:, end]) / s.target_distance

    middle = x.shape[1] // 2
    direction = np.arctan2(target[1] - y[:, middle], target[0] - x[:, middle])
    off_heading = np.abs(np.arctan2(np.sin(direction - heading[:, middle]),
                                    np.cos(direction - heading[:, middle]))) / math.pi

    off_route = np.hypot(route[:, 0] - x[..., None], route[:, 1] - y[..., None]).min(axis=-1)
    off_route = off_route.mean(axis=1) / s.target_distance

    # Ignore what happens after a curve's first hit: the rover will have changed
    # its mind by then. Hitting something at all still makes the gap zero.
    tightness = np.clip(1 - gap.min(axis=1) / s.comfortable_gap, 0, 1) ** 2

    slowness = 1 - speeds / s.max_speed

    cost = (s.weight_target * target_gap + s.weight_heading * off_heading
            + s.weight_route * off_route + s.weight_gap * tightness
            + s.weight_speed * slowness)
    best = int(np.argmin(np.where(safe, cost, np.inf)))
    return Choice(float(speeds[best]), float(turns[best]))
