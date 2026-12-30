"""Obstacle avoidance by imagining what each option would lead to.

Ten times a second, choose_command() answers one question: given how fast the
rover is moving, where the lidar sees obstacles, and the route it should follow,
what speed and turn rate should it aim for next?

    1. List about 130 combinations of speed and turn rate, like positions of a
       joystick.
    2. Predict the next 2.5 seconds for each one, including the time the motors
       need to speed up or slow down, and where moving obstacles will be.
    3. Throw out any option that would hit something before the rover could stop.
    4. Score the rest and pick the cheapest.

This grew out of the dynamic window approach (Fox, Burgard and Thrun, 1997),
which only looks at speeds the motors can reach before the next decision. That
version often froze when something came at it from the side, because none of the
small speed changes it could see looked like a way out.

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
    look_ahead_time: float = 2.5
    time_step: float = 0.1
    speed_choices: int = 9
    turn_choices: int = 15

    # Safety.
    margin: float = 0.05
    reaction_time: float = 0.3  # how long it may take to change its mind
    delay: float = 0.15  # from the lidar measuring to the wheels responding
    comfortable_gap: float = 0.25
    leave_tight_spots: bool = False  # when already too close, allow moves that get no closer
    sensor_range: float = 1.2  # further than it can get in the time it looks ahead

    # What makes a curve good. Bigger numbers matter more.
    target_distance: float = 0.6
    weight_target: float = 1.0
    weight_heading: float = 0.6
    weight_route: float = 0.8
    weight_gap: float = 2.0
    weight_speed: float = 0.3
    weight_reverse: float = 0.5
    weight_idle: float = 0.3
    weight_change: float = 0.15


@dataclass(frozen=True)
class Choice:
    speed: float
    turn: float
    blocked: bool = False


def ramp(now, targets, rate, times, delay):
    """Value at each time when moving from now toward each target at a fixed rate.

    Nothing changes until the delay is over. At full speed the rover covers 4 or
    5 cm in that time, so ignoring it makes the rover clip corners in tight gaps.
    """
    change = targets[:, None] - now
    times = np.maximum(times - delay, 0)
    return now + np.sign(change) * np.minimum(np.abs(change), rate * times)


def predict(speed, turn, speeds, turns, settings):
    """Where each option leads: arrays of x, y, heading, one row per option."""
    s = settings
    times = np.arange(1, round(s.look_ahead_time / s.time_step) + 1) * s.time_step
    middle = times - s.time_step / 2
    turning = np.cumsum(ramp(turn, turns, s.turn_accel, middle, s.delay), axis=1) * s.time_step
    moving = ramp(speed, speeds, s.accel, middle, s.delay) * s.time_step
    half_turn = ramp(turn, turns, s.turn_accel, middle, s.delay) * s.time_step / 2
    x = np.cumsum(moving * np.cos(turning - half_turn), axis=1)
    y = np.cumsum(moving * np.sin(turning - half_turn), axis=1)
    return x, y, turning


def gaps(x, y, heading, points, velocities, settings, extra=None):
    """Gap between the rover's outline and the nearest point, at each position.

    Points with a velocity are moved to where they should be at each time step.
    extra holds more space to keep from each point: one row per time step, one
    column per point.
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
    gap = np.hypot(np.maximum(ahead, 0), np.maximum(beside, 0))
    if extra is not None:
        gap = gap - extra  # below zero when inside the extra space
    return gap.min(axis=-1)


def thin_out(points, velocities, movers, settings, spacing=0.05):
    """Keep nearby points only, and one per small square, to save time."""
    points = np.asarray(points, dtype=np.float32).reshape(-1, 2)
    if velocities is None:
        velocities = np.zeros_like(points)
    velocities = np.asarray(velocities, dtype=np.float32).reshape(-1, 2)
    if movers is None:
        movers = np.hypot(velocities[:, 0], velocities[:, 1]) > 0
    movers = np.asarray(movers, dtype=bool)
    near = np.hypot(points[:, 0], points[:, 1]) < settings.sensor_range
    points, velocities, movers = points[near], velocities[near], movers[near]
    if len(points) == 0:
        return points, velocities, movers
    _, keep = np.unique(np.round(points / spacing).astype(int), axis=0, return_index=True)
    return points[keep], velocities[keep], movers[keep]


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


def choose_command(speed, turn, points, route, velocities=None, movers=None,
                   mover_margins=None, settings=Settings(), last=None):
    """Pick the next speed and turn.

    speed, turn: how the rover is moving now.
    points: lidar hits, shape (N, 2).
    route: points to follow, shape (M, 2), ending at the goal.
    velocities: how each lidar hit is moving, shape (N, 2), or None if all are still.
    movers: True for each lidar hit on something that moves, even if it has paused.
    mover_margins: extra space to keep from movers, one value per time step ahead.
    last: the previous choice, so it can stick with a plan.
    """
    s = settings
    points, velocities, movers = thin_out(points, velocities, movers, s)
    route = upcoming(route, s)
    target = route[-1]

    # 1. The options.
    speeds = np.append(np.linspace(-s.max_reverse, s.max_speed, s.speed_choices - 1), 0.0)
    turns = np.linspace(-s.max_turn, s.max_turn, s.turn_choices)
    speeds, turns = (grid.ravel() for grid in np.meshgrid(speeds, turns))
    # Holding the current motion is always an option, which keeps driving smooth.
    speeds = np.append(speeds, min(max(speed, -s.max_reverse), s.max_speed))
    turns = np.append(turns, min(max(turn, -s.max_turn), s.max_turn))

    # 2. Where would each one lead?
    x, y, heading = predict(speed, turn, speeds, turns, s)
    gap = gaps(x, y, heading, points, velocities, s)

    # Speeding up and slowing down take time. If it keeps changing its mind between
    # forward and back, it goes nowhere while an obstacle keeps coming.
    change = np.zeros(len(speeds))
    if last is not None:
        change = (np.abs(speeds - last.speed) / (s.max_speed + s.max_reverse)
                  + np.abs(turns - last.turn) / (2 * s.max_turn))

    # 3. Drop options that hit something before the rover could change its mind
    # and stop.
    margin = s.margin
    if s.leave_tight_spots:
        # No closer than now. Allowing even a few millimetres would add up, decision
        # after decision, to a crash.
        still = np.zeros((1, 1))
        gap_now = gaps(still, still, still, points, np.zeros_like(points), s)[0, 0]
        margin = min(margin, max(gap_now - 1e-4, 0.01))
    hits = gap < margin
    first_hit = np.where(hits.any(axis=1), (hits.argmax(axis=1) + 1) * s.time_step, np.inf)
    committed = np.array([s.reaction_time + s.delay])
    stop_time = np.maximum(np.abs(ramp(speed, speeds, s.accel, committed, s.delay)) / s.accel,
                           np.abs(ramp(turn, turns, s.turn_accel, committed, s.delay)) / s.turn_accel)[:, 0]
    safe = first_hit > stop_time + s.reaction_time + s.delay
    if not safe.any():
        # Already too close. Put off touching anything for as long as possible, then
        # prefer more room, starting with the next second.
        touches = gap < 0.01
        until_touch = np.where(touches.any(axis=1), touches.argmax(axis=1) / gap.shape[1], 1.0)
        room = 2 * gap[:, :round(1.0 / s.time_step)].min(axis=1) + 0.5 * gap.mean(axis=1)
        best = int(np.argmax(until_touch + room - s.weight_change * change))
        return Choice(float(speeds[best]), float(turns[best]), blocked=True)

    # 4. Score what is left. Lower is better.
    end = round(2.0 / s.time_step) - 1
    target_gap = np.hypot(target[0] - x[:, end], target[1] - y[:, end]) / s.target_distance

    middle = round(1.0 / s.time_step) - 1
    direction = np.arctan2(target[1] - y[:, middle], target[0] - x[:, middle])
    off_heading = np.abs(np.arctan2(np.sin(direction - heading[:, middle]),
                                    np.cos(direction - heading[:, middle]))) / math.pi

    off_route = np.hypot(route[:, 0] - x[:, :end + 1, None],
                         route[:, 1] - y[:, :end + 1, None]).min(axis=-1)
    off_route = off_route.mean(axis=1) / s.target_distance

    # The extra space around movers is a preference, not a wall. Where something
    # might go is a guess, and a guess must never push the rover into something
    # that is really there.
    roomiest = gap
    if mover_margins is not None and movers.any():
        around_movers = gaps(x, y, heading, points[movers], velocities[movers], s,
                             np.asarray(mover_margins, dtype=np.float32)[:, None])
        roomiest = np.minimum(gap, around_movers)
    tightness = np.clip(1 - roomiest.min(axis=1) / s.comfortable_gap, 0, 1.5) ** 2

    # Near the goal, going slowly is fine.
    hurry = min(math.hypot(*target) / s.target_distance, 1.0)
    slowness = hurry * (1 - speeds / s.max_speed)

    # A small push against doing nothing, or it can settle beside an obstacle.
    # Turning on the spot only counts as doing something if it helps to face the target.
    toward = math.atan2(target[1], target[0])
    facing = np.abs(np.angle(np.exp(1j * (heading[:, middle] - toward))))
    idle = (np.abs(speeds) < 0.03) & (facing > abs(toward) - 0.1)

    cost = (s.weight_target * target_gap + s.weight_heading * off_heading
            + s.weight_route * off_route + s.weight_gap * tightness
            + s.weight_speed * slowness + s.weight_reverse * (speeds < 0)
            + s.weight_idle * hurry * idle + s.weight_change * change)
    best = int(np.argmin(np.where(safe, cost, np.inf)))
    return Choice(float(speeds[best]), float(turns[best]))
