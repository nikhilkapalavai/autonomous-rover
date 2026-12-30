"""Drives many rooms in the quick 2D simulator, to see if a change helped or hurt.

    python3 -m rover_bench.quick_rooms --count 24 --kind busy

This takes about a minute instead of hours, but has no real physics. Use it for
tuning and for catching mistakes, never for final results. It starts at room 1000
so that the rooms used for the real benchmark (0 to 299) stay unseen.
"""

import argparse
import math
import os
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import numpy as np

from rover_nav.avoidance import Settings, choose_command
from rover_nav.escape import ESCAPING, Escape
from rover_nav.margins import FIXED_MARGINS, LearnedMargins
from rover_nav.tracking import ObjectTracker
from rover_sim.course import KINDS, Sped, make_course
from rover_sim.fast_sim import FastSim, SeenMap
from rover_sim.geometry import rover_clearance

TIME_LIMIT = 120.0


def describe_hit(sim):
    """What it hit, and whether the rover was moving at the time."""
    course = sim.course
    gaps = [rover_clearance(sim.x, sim.y, sim.heading, shape) for shape in course.shapes(sim.time)]
    fixed = gaps.index(min(gaps)) < len(course.boxes) + len(course.circles)
    moving = abs(sim.speed) > 0.03
    return f'hit something {"fixed" if fixed else "moving"} while {"driving" if moving else "still"}'


def drive(job):
    """Drive one room. Returns (seed, result, time, path efficiency, closest gap)."""
    seed, kind, margin_type, settings, mover_speed = job
    course = make_course(seed, kind)
    course = replace(course, movers=tuple(Sped(mover, mover_speed) for mover in course.movers))
    sim, seen = FastSim(course), SeenMap(course)
    tracker, learned = ObjectTracker(), LearnedMargins()
    route, step, choice, escape = None, 0, None, Escape()
    while sim.time < TIME_LIMIT:
        points = sim.scan_points()
        world = sim.to_world(points)
        seen.add(world, sim.time)
        if step % 10 == 0:
            route = seen.route((sim.x, sim.y), course.goal, sim.time) or route
        step += 1

        tracker.update(world, sim.time)
        movers = tracker.movers()
        velocities, moving = np.zeros_like(points), np.zeros(len(points), dtype=bool)
        for track in movers:
            velocities[track.points], moving[track.points] = track.velocity, True
        velocities = sim.to_rover(velocities + (sim.x, sim.y))
        margins = {'learned': learned.update(movers, sim.time), 'fixed': FIXED_MARGINS,
                   'none': None}[margin_type]

        if route is None:
            sim.step(0.0, 0.5)
        else:
            way = escape.route((sim.x, sim.y, sim.heading), points, sim.time) or route
            choice = choose_command(sim.speed, sim.turn, points, sim.to_rover(way),
                                    velocities, moving, margins,
                                    ESCAPING if escape.active(sim.time) else settings, choice)
            sim.step(choice.speed, choice.turn)
        if sim.closest <= 0:
            return seed, describe_hit(sim), sim.time, 0.0, 0.0
        if math.dist((sim.x, sim.y), course.goal) < 0.15:
            return (seed, 'success', sim.time, course.shortest_path / max(sim.distance, 0.01),
                    sim.closest)
    return seed, 'timeout', sim.time, 0.0, sim.closest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--first', type=int, default=1000)
    parser.add_argument('--count', type=int, default=24)
    parser.add_argument('--kind', choices=KINDS[:2], default='busy')
    parser.add_argument('--margins', choices=['none', 'fixed', 'learned'], default='learned')
    parser.add_argument('--mover-speed', type=float, default=1.0,
                        help='play the moving obstacles this many times faster')
    parser.add_argument('--min-success', type=int, default=0, help='fail if fewer rooms succeed')
    parser.add_argument('--set', nargs='*', default=[], metavar='name=value',
                        help='try different planner settings, such as margin=0.06 delay=0')
    parser.add_argument('--workers', type=int, default=max(os.cpu_count() - 2, 1))
    options = parser.parse_args()

    changes = {name: float(value) for name, value in (item.split('=') for item in options.set)}
    settings = Settings(**changes)
    jobs = [(seed, options.kind, options.margins, settings, options.mover_speed)
            for seed in range(options.first, options.first + options.count)]
    with ProcessPoolExecutor(options.workers) as pool:
        runs = list(pool.map(drive, jobs))
    finished = [run for run in runs if run[1] == 'success']
    print(f'{len(finished)} of {len(runs)} rooms solved')
    for seed, result, time, _, _ in runs:
        if result != 'success':
            print(f'  room {seed}: {result} after {time:.0f} s')
    if finished:
        print(f'Average time {statistics.mean(run[2] for run in finished):.1f} s, '
              f'path efficiency {statistics.mean(run[3] for run in finished):.2f}, '
              f'smallest gap {min(run[4] for run in finished) * 100:.1f} cm')
    if len(finished) < options.min_success:
        sys.exit(f'Expected at least {options.min_success}')


if __name__ == '__main__':
    main()
