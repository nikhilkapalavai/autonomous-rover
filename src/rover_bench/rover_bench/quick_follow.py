"""Follows a person through many rooms in the quick 2D simulator.

    python3 -m rover_bench.quick_follow --first 1000 --count 40

A room counts as passed if the rover stays within 1.8 m of the person for at least 80%
of 90 seconds and touches nothing. That is the same rule mission_check uses in Webots.
"""

import argparse
import math
import os
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from rover_nav.avoidance import Settings, choose_command
from rover_nav.escape import ESCAPING, Escape
from rover_nav.follow import Follower, find_people
from rover_nav.margins import LearnedMargins
from rover_nav.tracking import ObjectTracker
from rover_sim.course import make_course
from rover_sim.fast_sim import FastSim, SeenMap

NEAR = 1.8


def follow(seed, seconds=90.0, on_step=None):
    """Follow the person in one room. Returns a dict describing how it went."""
    course = make_course(seed, 'follow')
    sim, seen = FastSim(course), SeenMap(course)
    people, follower = ObjectTracker(find_people), Follower()
    objects, margins, escape = ObjectTracker(), LearnedMargins(), Escape()
    walk, gaps, states, route, choice = course.movers[0].walk, [], [], None, None
    step = 0
    while sim.time < seconds and sim.closest > 0:
        points, pose = sim.scan_points(), (sim.x, sim.y, sim.heading)
        world = sim.to_world(points)
        seen.add(world, sim.time)
        people.update(world, sim.time, pose[:2])
        goal = follower.update(people.tracks, pose, sim.time)

        objects.update(world, sim.time)
        velocities, moving = np.zeros_like(points), np.zeros(len(points), dtype=bool)
        movers = objects.movers()
        for track in movers:
            velocities[track.points], moving[track.points] = track.velocity, True
        velocities = sim.to_rover(velocities + (sim.x, sim.y))
        margin = margins.update(movers, sim.time)

        settings = Settings()
        if goal is None:
            escape.reset()
            way, route = np.zeros((2, 2)), None  # stay, but get out of the way
        else:
            if route is None or step % 5 == 0:
                route = seen.route(pose[:2], goal, sim.time, memory=1.0) or [pose[:2], goal]
            way = sim.to_rover(escape.route(pose, points, sim.time) or route)
            if escape.active(sim.time):
                settings = ESCAPING
        choice = choose_command(sim.speed, sim.turn, points, way, velocities, moving, margin,
                                settings, choice)
        if on_step:
            on_step(sim, follower, people, choice, walk.at(sim.time))
        sim.step(choice.speed, choice.turn)
        step += 1
        person = walk.at(sim.time)
        gaps.append(math.dist((person.x, person.y), (sim.x, sim.y)))
        states.append(follower.state)
    near = float((np.array(gaps) < NEAR).mean())
    return {'seed': seed, 'near': near, 'in_sight': states.count('following') / len(states),
            'closest': sim.closest, 'time': sim.time, 'walked': walk.distance(sim.time),
            'passed': near >= 0.8 and sim.closest > 0}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--first', type=int, default=1000)
    parser.add_argument('--count', type=int, default=40)
    parser.add_argument('--min-success', type=int, default=0, help='fail if fewer rooms pass')
    parser.add_argument('--workers', type=int, default=max(os.cpu_count() - 2, 1))
    options = parser.parse_args()
    with ProcessPoolExecutor(options.workers) as pool:
        runs = list(pool.map(follow, range(options.first, options.first + options.count)))
    passed = sum(run['passed'] for run in runs)
    print(f'{passed} of {len(runs)} rooms passed')
    for run in runs:
        if not run['passed']:
            what = 'touched something' if run['closest'] <= 0 else 'fell behind or lost them'
            print(f'  room {run["seed"]}: {what}; near {run["near"]:.0%} of {run["time"]:.0f} s, '
                  f'in sight {run["in_sight"]:.0%}')
    print(f'Typical: near {statistics.median(run["near"] for run in runs):.0%} of the time, '
          f'in sight {statistics.median(run["in_sight"] for run in runs):.0%}')
    if passed < options.min_success:
        sys.exit(f'Expected at least {options.min_success}')


if __name__ == '__main__':
    main()
