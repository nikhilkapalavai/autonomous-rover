import math

import pytest

from rover_sim.drive_math import move_pose, wheel_speeds

RADIUS = 0.033
SEPARATION = 0.16
MAX_SPEED = 6.67


def speeds(forward, turn):
    return wheel_speeds(forward, turn, RADIUS, SEPARATION, MAX_SPEED)


def test_straight_line_turns_wheels_equally():
    left, right = speeds(0.1, 0.0)
    assert left == right == pytest.approx(0.1 / RADIUS)


def test_left_turn_in_place_spins_wheels_in_opposite_directions():
    left, right = speeds(0.0, 1.0)
    assert left < 0 < right
    assert left == pytest.approx(-right)


def test_speed_limit_keeps_the_shape_of_the_turn():
    left, right = speeds(1.0, 2.0)
    assert max(abs(left), abs(right)) == pytest.approx(MAX_SPEED)
    unlimited = wheel_speeds(1.0, 2.0, RADIUS, SEPARATION, math.inf)
    assert left / right == pytest.approx(unlimited[0] / unlimited[1])


def test_driving_straight_moves_along_the_heading():
    x, y, heading = move_pose(0, 0, math.pi / 2, 10, 10, RADIUS, SEPARATION)
    assert (x, y, heading) == pytest.approx((0, 10 * RADIUS, math.pi / 2))


def test_small_steps_around_a_circle_return_to_the_start():
    steps = 1000
    inner = 2 * math.pi * (0.5 - SEPARATION / 2) / RADIUS / steps
    outer = 2 * math.pi * (0.5 + SEPARATION / 2) / RADIUS / steps
    pose = (0.0, 0.0, 0.0)
    for _ in range(steps):
        pose = move_pose(*pose, inner, outer, RADIUS, SEPARATION)
    assert pose == pytest.approx((0, 0, 0), abs=1e-6)
