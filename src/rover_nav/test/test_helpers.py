import math
from types import SimpleNamespace

import numpy as np
import pytest

from rover_nav.avoidance import choose_command
from rover_nav.follow import Follower, find_people
from rover_nav.margins import LearnedMargins
from rover_nav.safety import limit_command
from rover_nav.tracking import ObjectTracker
from rover_nav.wander import Wanderer
from rover_sim.course import make_course
from rover_sim.fast_sim import FastSim, SeenMap


def ring(x, y, radius=0.15):
    angles = np.linspace(0, 2 * math.pi, 30, endpoint=False)
    return np.stack([x + radius * np.cos(angles), y + radius * np.sin(angles)], axis=-1)


def follow(tracker, scene, steps, noise=0.0):
    random = np.random.default_rng(0)
    for step in range(steps):
        points = scene(step * 0.1)
        tracker.update(points + random.normal(0, noise, points.shape), step * 0.1)


def test_tracker_measures_a_moving_object():
    tracker = ObjectTracker()
    follow(tracker, lambda t: np.concatenate([ring(1 + 0.15 * t, 0), ring(0, 2)]), 30, noise=0.01)
    assert len(tracker.tracks) == 2
    assert len(tracker.movers()) == 1
    assert tracker.movers()[0].velocity == pytest.approx([0.15, 0], abs=0.03)


def test_tracker_does_not_think_still_objects_move():
    tracker = ObjectTracker()
    follow(tracker, lambda t: ring(1, 0), 60, noise=0.015)
    assert tracker.movers() == []


def test_tracker_keeps_objects_apart_when_they_pass():
    tracker = ObjectTracker()
    follow(tracker, lambda t: np.concatenate([ring(-1 + 0.2 * t, 0.3), ring(1 - 0.2 * t, -0.3)]), 100)
    first, second = sorted(tracker.tracks, key=lambda track: track.number)
    assert first.position == pytest.approx([0.98, 0.3], abs=0.05)
    assert second.position == pytest.approx([-0.98, -0.3], abs=0.05)


def test_tracker_remembers_an_object_hidden_for_a_moment():
    tracker = ObjectTracker()
    follow(tracker, lambda t: np.zeros((0, 2)) if 1.5 < t < 2.2 else ring(1 + 0.2 * t, 0), 40)
    assert [track.number for track in tracker.tracks] == [1]


def test_walls_are_not_tracked():
    tracker = ObjectTracker()
    follow(tracker, lambda t: np.stack([np.full(80, 2.0), np.linspace(-1, 1, 80)], axis=-1), 5)
    assert tracker.tracks == []


def test_learned_margins_cover_the_chosen_share_of_predictions():
    """Something that turns at random: 90% of its predictions should be covered."""
    random = np.random.default_rng(1)
    margins, place, angle = LearnedMargins(coverage=0.9), np.zeros(2), 0.0
    for step in range(6000):
        if random.random() < 0.03:
            angle = random.uniform(-math.pi, math.pi)
        velocity = 0.15 * np.array([math.cos(angle), math.sin(angle)])
        place = place + velocity * 0.1
        track = SimpleNamespace(number=1, position=place, velocity=velocity)
        margins.update([track], step * 0.1)
    assert margins.coverage() == pytest.approx(0.9, abs=0.03)


def test_learned_margins_shrink_when_predictions_are_good():
    margins = LearnedMargins()
    for step in range(400):
        track = SimpleNamespace(number=1, position=np.array([0.01 * step, 0.0]),
                                velocity=np.array([0.1, 0.0]))
        margins.update([track], step * 0.1)
    assert margins.values.max() < 0.02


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


def follow_person(seed, seconds=60):
    course = make_course(seed, 'follow')
    sim, tracker, follower = FastSim(course), ObjectTracker(find_people), Follower()
    seen = SeenMap(course)
    walk = course.movers[0].walk
    gaps, states, goal, route = [], [], None, None
    while sim.time < seconds:
        points = sim.scan_points()
        world = sim.to_world(points)
        tracker.update(world, sim.time)
        pose = (sim.x, sim.y, sim.heading)
        goal = follower.update(tracker.tracks, pose, sim.time)
        seen.add(world, sim.time)
        if goal is None:
            route = [pose[:2], pose[:2]]  # stay here, but still get out of the way
        elif round(sim.time * 10) % 5 == 0:
            route = seen.route(pose[:2], goal, sim.time, memory=1.0) or [pose[:2], goal]
        velocities = np.zeros_like(points)
        for track in tracker.movers():
            velocities[track.points] = track.velocity
        velocities = sim.to_rover(velocities + (sim.x, sim.y))
        choice = choose_command(sim.speed, sim.turn, points, sim.to_rover(route), velocities)
        sim.step(choice.speed, choice.turn)
        person = walk.at(sim.time)
        gaps.append(math.dist((person.x, person.y), (sim.x, sim.y)))
        states.append(follower.state)
    return np.array(gaps), states, sim.closest


@pytest.mark.parametrize('seed', [2000, 2003, 2005])
def test_follows_a_person_around_a_room(seed):
    gaps, states, closest = follow_person(seed)
    assert closest > 0
    assert (gaps < 2.0).mean() > 0.85
    assert states.count('following') / len(states) > 0.75
