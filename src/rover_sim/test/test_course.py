import math

import numpy as np
import pytest

from rover_sim.course import SOLVABLE_RADIUS, Grid, Mover, make_course
from rover_sim.fast_sim import cast_rays
from rover_sim.geometry import Box, Circle, distance_to_shape, rover_clearance

SEEDS = range(2000, 2010)


def test_same_seed_gives_the_same_course():
    assert make_course(2000) == make_course(2000)
    assert make_course(2000) != make_course(2001)


@pytest.mark.parametrize('seed', SEEDS)
def test_courses_are_fair(seed):
    course = make_course(seed)
    start, goal = course.start[:2], course.goal
    assert math.dist(start, goal) >= 4.0
    assert course.shortest_path >= math.dist(start, goal) - 0.01
    fixed = [*course.boxes, *course.circles]
    assert min(rover_clearance(*course.start, shape) for shape in fixed) > 0.1
    assert Grid(course.width, course.depth, fixed).route(start, goal, SOLVABLE_RADIUS)


def test_mover_goes_back_and_forth():
    mover = Mover(0, 0, 1, 0, 0.1, 0.1)
    assert mover.at(5).x == pytest.approx(0.5)
    assert mover.at(10).x == pytest.approx(1.0)
    assert mover.at(15).x == pytest.approx(0.5)
    assert mover.at(20).x == pytest.approx(0.0)


def test_distance_to_a_rotated_box():
    box = Box(0, 0, 2, 1, math.pi / 2)
    assert distance_to_shape([(0, 0), (0, 2), (1.5, 0)], box) == pytest.approx([0, 1, 1])


def test_rover_clearance_depends_on_heading():
    post = Circle(0.3, 0, 0.1)
    assert rover_clearance(0, 0, 0, post) == pytest.approx(0.3 - 0.1 - 0.125)
    assert rover_clearance(0, 0, math.pi / 2, post) == pytest.approx(0.3 - 0.1 - 0.103)
    assert rover_clearance(0.1, 0, 0, post) == 0


def test_lidar_rays_measure_the_right_distance():
    shapes = [Box(2, 0, 0.2, 2), Circle(0, 3, 0.5)]
    distances = cast_rays(0, 0, np.array([0, math.pi / 2, math.pi]), shapes)
    assert distances[:2] == pytest.approx([1.9, 2.5])
    assert math.isinf(distances[2])


@pytest.mark.parametrize('seed', SEEDS)
def test_walkers_avoid_fixed_obstacles_and_the_goal(seed):
    course = make_course(seed, busy=True)
    assert course.boxes == make_course(seed).boxes
    assert 1 <= len(course.movers) <= 4
    for walker in course.movers:
        for time in np.arange(0, 150, 0.5):
            spot = walker.at(time)
            gaps = [distance_to_shape((spot.x, spot.y), shape) for shape in [*course.boxes, *course.circles]]
            assert min(gaps) > walker.radius - 0.06
            assert math.dist((spot.x, spot.y), course.goal) > 0.6
