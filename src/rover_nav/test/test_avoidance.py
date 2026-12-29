"""Checks the avoidance code on simple scenes with an obvious right answer."""

import math

import numpy as np
import pytest

from rover_nav.avoidance import Settings, choose_command, gaps, predict

AHEAD = np.array([(0.0, 0.0), (3.0, 0.0)])


def wall(x, low=-1.0, high=1.0):
    return np.stack([np.full(80, x), np.linspace(low, high, 80)], axis=-1)


def drive(points, route, seconds, velocity=(0.0, 0.0)):
    """Follow the code's choices from standing still; returns poses and the smallest gap."""
    settings = Settings()
    x = y = heading = speed = turn = 0.0
    points, smallest, poses = np.asarray(points, dtype=float).reshape(-1, 2), math.inf, []
    still = np.zeros((1, 1))
    for step in range(round(seconds / 0.1)):
        shift = np.array([[math.cos(heading), -math.sin(heading)], [math.sin(heading), math.cos(heading)]])
        seen = (points + np.array(velocity) * step * 0.1 - (x, y)) @ shift
        speeds = np.tile(np.array(velocity) @ shift, (len(seen), 1))
        if len(seen):
            gap = gaps(still, still, still, seen.astype(np.float32), np.zeros_like(seen), settings)
            smallest = min(smallest, float(gap[0, 0]))
        choice = choose_command(speed, turn, seen, (route - (x, y)) @ shift, speeds)
        speed, turn = choice.speed, choice.turn
        heading += turn * 0.1
        x += speed * math.cos(heading) * 0.1
        y += speed * math.sin(heading) * 0.1
        poses.append((x, y, heading))
    return poses, smallest


def test_open_floor_goes_straight_to_full_speed():
    poses, _ = drive([], AHEAD, 5)
    assert poses[-1][0] > 1.2
    assert abs(poses[-1][1]) < 0.05


def test_stops_for_a_wall_across_the_route():
    poses, smallest = drive(wall(1.0, -3, 3), AHEAD, 10)
    assert smallest > 0.02


def test_goes_around_a_post():
    post = 0.1 * np.stack([np.cos(np.linspace(0, 6.28, 40)), np.sin(np.linspace(0, 6.28, 40))], -1)
    route = np.array([(0, 0), (0.7, 0.35), (1.3, 0.35), (2.0, 0.0)])
    poses, smallest = drive(post + (1.0, 0.0), route, 12)
    assert smallest > 0.04
    assert math.dist(poses[-1][:2], (2.0, 0.0)) < 0.15


def test_turns_toward_a_goal_behind():
    choice = choose_command(0.0, 0.0, [], np.array([(0, 0), (-1.0, 0.5)]))
    assert choice.turn > 0


@pytest.mark.parametrize('side', [1, -1])
def test_backs_away_from_something_driving_at_it(side):
    angles = np.linspace(0, 2 * math.pi, 40)
    cart = 0.15 * np.stack([np.cos(angles), np.sin(angles)], axis=-1) + (1.2, 0.05 * side)
    _, smallest = drive(cart, np.array([(0, 0), (0.3, 0)]), 8, velocity=(-0.1, 0))
    assert smallest > 0.02


def test_never_picks_a_command_it_cannot_stop_from():
    settings = Settings()
    random = np.random.default_rng(0)
    for _ in range(300):
        points = random.uniform(-1.5, 1.5, (60, 2))
        speed, turn = random.uniform(-0.2, 0.3), random.uniform(-1.5, 1.5)
        choice = choose_command(speed, turn, points, AHEAD)
        if choice.blocked:
            continue
        x, y, heading = predict(np.array([choice.speed]), np.array([choice.turn]), settings)
        gap = gaps(x, y, heading, points.astype(np.float32), np.zeros((60, 2)), settings)[0]
        stop_time = max(abs(choice.speed) / settings.accel, abs(choice.turn) / settings.turn_accel)
        steps = int(stop_time / settings.time_step)
        assert (gap[:steps] >= settings.margin).all()


def test_respects_the_motor_limits():
    settings = Settings()
    choice = choose_command(0.1, 0.0, [], AHEAD)
    assert abs(choice.speed - 0.1) <= settings.accel * settings.decision_time + 1e-6
    assert abs(choice.turn) <= settings.turn_accel * settings.decision_time + 1e-6
