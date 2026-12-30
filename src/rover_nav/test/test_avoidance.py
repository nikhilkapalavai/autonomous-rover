"""Checks the avoidance code on simple scenes with an obvious right answer."""

import math

import numpy as np
import pytest

from rover_nav.avoidance import Choice, Settings, choose_command, gaps, predict
from rover_nav.escape import ESCAPING

AHEAD = np.array([(0.0, 0.0), (3.0, 0.0)])


def wall(x, low=-1.0, high=1.0):
    return np.stack([np.full(80, x), np.linspace(low, high, 80)], axis=-1)


def drive(points, route, seconds, velocity=(0.0, 0.0)):
    """Follow the code's choices from standing still; returns poses and the smallest gap."""
    settings = Settings()
    x = y = heading = speed = turn = 0.0
    points, smallest, poses = np.asarray(points, dtype=float).reshape(-1, 2), math.inf, []
    still, late = np.zeros((1, 1)), Choice(0.0, 0.0)
    for step in range(round(seconds / 0.1)):
        shift = np.array([[math.cos(heading), -math.sin(heading)], [math.sin(heading), math.cos(heading)]])
        seen = (points + np.array(velocity) * step * 0.1 - (x, y)) @ shift
        speeds = np.tile(np.array(velocity) @ shift, (len(seen), 1))
        if len(seen):
            gap = gaps(still, still, still, seen.astype(np.float32), np.zeros_like(seen), settings)
            smallest = min(smallest, float(gap[0, 0]))
        choice = choose_command(speed, turn, seen, (route - (x, y)) @ shift, speeds)
        speed += min(max(late.speed - speed, -0.05), 0.05)  # commands act one step late
        turn += min(max(late.turn - turn, -0.3), 0.3)
        late = choice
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


def test_gets_out_of_the_way_of_something_coming_from_the_side():
    """The case that made the first version freeze."""
    angles = np.linspace(0, 2 * math.pi, 40)
    cart = 0.15 * np.stack([np.cos(angles), np.sin(angles)], axis=-1) + (0.0, 0.9)
    _, smallest = drive(cart, np.array([(0, 0), (0.05, 0)]), 14, velocity=(0, -0.12))
    assert smallest > 0.02


@pytest.mark.parametrize('settings', [Settings(), ESCAPING])
def test_can_always_stop_in_time(settings):
    """Whatever it picks, braking a moment later must still keep the margin.

    When escaping from something already inside the margin, it must not get any closer.
    """
    random = np.random.default_rng(0)
    checked = 0
    for _ in range(300):
        points = random.uniform(-1.5, 1.5, (60, 2))
        speed, turn = random.uniform(-0.2, 0.3), random.uniform(-1.5, 1.5)
        choice = choose_command(speed, turn, points, AHEAD, settings=settings)
        if choice.blocked:
            continue
        checked += 1
        path = predict(speed, turn, np.array([choice.speed]), np.array([choice.turn]), settings)
        gap = gaps(*path, points.astype(np.float32), np.zeros((60, 2)), settings)[0]
        still = np.zeros((1, 1))
        gap_now = gaps(still, still, still, points.astype(np.float32), np.zeros((60, 2)), settings)[0, 0]
        speed_then = speed + min(max(choice.speed - speed, -0.15), 0.15)
        steps = int((abs(speed_then) / settings.accel + settings.reaction_time) / settings.time_step)
        margin = settings.margin
        if settings.leave_tight_spots:
            margin = min(margin, max(gap_now - 1e-3, 0.01))
        assert (gap[:steps] >= margin).all()
    assert checked > 50


def test_respects_the_speed_limits():
    settings = Settings()
    for route in (AHEAD, -AHEAD):
        choice = choose_command(0.1, 0.0, [], route)
        assert -settings.max_reverse <= choice.speed <= settings.max_speed + 1e-9
        assert abs(choice.turn) <= settings.max_turn + 1e-9


def test_extra_space_makes_the_rover_pass_movers_more_widely():
    """Beside the route is something that may move. More doubt should mean more room."""
    cart = np.stack([np.linspace(0.6, 0.9, 20), np.full(20, 0.25)], axis=-1)
    movers = np.ones(20, dtype=bool)
    bold = choose_command(0.25, 0.0, cart, AHEAD, None, movers, np.zeros(25))
    careful = choose_command(0.25, 0.0, cart, AHEAD, None, movers, np.full(25, 0.2))
    assert careful.turn < bold.turn or careful.speed < bold.speed


def test_extra_space_never_pushes_the_rover_into_a_real_obstacle():
    cart = np.stack([np.linspace(0.2, 0.6, 20), np.full(20, 0.28)], axis=-1)
    shelf = np.stack([np.linspace(-0.3, 1.0, 60), np.full(60, -0.17)], axis=-1)
    points = np.concatenate([cart, shelf])
    movers = np.arange(80) < 20
    settings, speed, turn = Settings(), 0.2, 0.0
    choice = choose_command(speed, turn, points, AHEAD, None, movers, np.full(25, 0.35))
    path = predict(speed, turn, np.array([choice.speed]), np.array([choice.turn]), settings)
    gap = gaps(*path, points.astype(np.float32), np.zeros((80, 2)), settings)[0]
    assert gap[:4].min() > 0


def test_sticks_with_its_plan_when_two_options_are_equally_good():
    """A post dead ahead can be passed on either side. It must not keep switching."""
    angles = np.linspace(0, 2 * math.pi, 40)
    post = 0.12 * np.stack([np.cos(angles), np.sin(angles)], axis=-1) + (0.75, 0.0)
    left = choose_command(0.25, 0.0, post, AHEAD, last=Choice(0.3, 0.6))
    right = choose_command(0.25, 0.0, post, AHEAD, last=Choice(0.3, -0.6))
    assert left.turn > 0 > right.turn
