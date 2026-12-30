"""The rover must be able to leave tight spots, not just avoid getting into them."""

import math

import numpy as np
import pytest

from rover_nav.avoidance import Settings, choose_command
from rover_nav.escape import ESCAPING, Escape
from rover_sim.course import make_course
from rover_sim.fast_sim import FastSim, SeenMap


def put_in_tight_spot(sim, seed):
    """Somewhere 5.5 to 9.5 cm from the nearest obstacle, facing any way."""
    random = np.random.default_rng(seed * 7 + 1)
    course = sim.course
    while not 0.055 < sim.clearance() < 0.095:
        sim.x = random.uniform(0.15, course.width - 0.15)
        sim.y = random.uniform(0.15, course.depth - 0.15)
        sim.heading = random.uniform(-math.pi, math.pi)
    sim.closest = sim.clearance()


# An earlier version got stuck for good in all five of these.
@pytest.mark.parametrize('seed', [1862, 1865, 1886, 1922, 1980])
def test_gets_out_of_a_tight_spot(seed):
    course = make_course(seed, 'normal')
    sim, seen, escape = FastSim(course), SeenMap(course), Escape()
    put_in_tight_spot(sim, seed)
    start = sim.x, sim.y
    goal = course.goal if math.dist(start, course.goal) > 1.5 else course.start[:2]
    route = choice = None
    for step in range(300):
        points = sim.scan_points()
        seen.add(sim.to_world(points), sim.time)
        if step % 10 == 0:
            route = seen.route((sim.x, sim.y), goal, sim.time) or route
        way = escape.route((sim.x, sim.y, sim.heading), points, sim.time) or route
        choice = choose_command(sim.speed, sim.turn, points, sim.to_rover(way), last=choice,
                                settings=ESCAPING if escape.active(sim.time) else Settings())
        sim.step(choice.speed, choice.turn)
        assert sim.closest > 0
        if math.dist((sim.x, sim.y), start) > 0.6:
            return
    pytest.fail('still stuck after 30 seconds')


def test_escape_only_starts_after_getting_nowhere():
    escape, wall = Escape(stuck_time=8.0, escape_time=3.0), np.array([[0.3, 0.0], [-2.0, 0.0]])
    assert escape.route((0, 0, 0), wall, 0.0) is None
    assert escape.route((0.5, 0, 0), wall, 7.0) is None  # it moved, so the clock restarts
    assert escape.route((0.5, 0, 0), wall, 14.0) is None
    here, place = escape.route((0.5, 0, 0), wall, 15.5)
    assert here == (0.5, 0)
    assert place[0] < here[0]  # away from the wall in front
    assert escape.active(17.0) and not escape.active(19.0)
