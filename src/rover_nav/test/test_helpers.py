import math

import numpy as np
import pytest

from rover_nav.motion import MotionTracker
from rover_nav.safety import limit_command
from rover_nav.wander import Wanderer
from rover_sim.course import make_course
from rover_sim.fast_sim import FastSim


def ring(x, y, radius=0.15):
    angles = np.linspace(0, 2 * math.pi, 30, endpoint=False)
    return np.stack([x + radius * np.cos(angles), y + radius * np.sin(angles)], axis=-1)


def test_tracker_measures_a_moving_object():
    tracker = MotionTracker()
    for step in range(15):
        time = step * 0.1
        points = np.concatenate([ring(1 + 0.1 * time, 0), ring(0, 2)])
        velocities = tracker.velocities(points, time)
    assert velocities[:30].mean(axis=0) == pytest.approx([0.1, 0], abs=0.01)
    assert velocities[30:] == pytest.approx(np.zeros((30, 2)))


def test_tracker_ignores_noise():
    tracker, random = MotionTracker(), np.random.default_rng(0)
    for step in range(30):
        points = ring(1, 0) + random.normal(0, 0.01, (30, 2))
        velocities = tracker.velocities(points, step * 0.1)
        assert np.abs(velocities).max() < 0.08


def test_safety_stop_only_blocks_the_direction_of_travel():
    ahead = [(0.2, 0.0)]
    assert limit_command(0.3, 0.5, ahead) == (0.0, 0.5)
    assert limit_command(-0.2, 0.5, ahead) == (-0.2, 0.5)
    assert limit_command(0.3, 0.0, [(0.2, 0.3)]) == (0.3, 0.0)


def test_safety_stop_needs_more_room_at_higher_speed():
    ahead = [(0.2, 0.0)]
    assert limit_command(0.05, 0.0, ahead)[0] == 0.05
    assert limit_command(0.30, 0.0, ahead)[0] == 0.0


@pytest.mark.parametrize('seed', [2000, 2001, 2002])
def test_wandering_for_two_minutes_hits_nothing(seed):
    course = make_course(seed)
    course = type(course)(**{**course.__dict__, 'movers': ()})
    sim, wanderer = FastSim(course), Wanderer()
    while sim.time < 120:
        sim.step(*wanderer.choose(sim.scan_points()))
    assert sim.closest > 0.01
    assert sim.distance > 5
