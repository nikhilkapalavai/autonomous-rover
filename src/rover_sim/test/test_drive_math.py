import math

import pytest

from rover_sim.drive_math import approach, move_pose, wheel_speeds

RADIUS = 0.0325
SEPARATION = 0.18
MAX_SPEED = 14.0


def speeds(speed, turn, limit=MAX_SPEED):
    return wheel_speeds(speed, turn, RADIUS, SEPARATION, limit)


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
    unlimited = speeds(1.0, 2.0, math.inf)
    assert left / right == pytest.approx(unlimited[0] / unlimited[1])


def test_driving_straight_moves_along_the_heading():
    assert move_pose(0, 0, math.pi / 2, 0.3, 0) == pytest.approx((0, 0.3, math.pi / 2))


def test_small_steps_around_a_circle_return_to_the_start():
    steps = 1000
    pose = (0.0, 0.0, 0.0)
    for _ in range(steps):
        pose = move_pose(*pose, math.pi / steps, 2 * math.pi / steps)
    assert pose == pytest.approx((0, 0, 0), abs=1e-6)


def test_approach_limits_the_change():
    assert approach(0.0, 1.0, 0.1) == pytest.approx(0.1)
    assert approach(0.0, -1.0, 0.1) == pytest.approx(-0.1)
    assert approach(0.95, 1.0, 0.1) == pytest.approx(1.0)
