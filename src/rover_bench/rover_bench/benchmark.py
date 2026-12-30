"""Runs one controller on a range of courses and saves the scores.

    ros2 run rover_bench benchmark --controller custom --seeds 0-99 --out results.jsonl

Each line of the output file is one run. Courses already in the file are
skipped, so a stopped benchmark can be continued.
"""

import argparse
import json
import os
import sys
import time

import rclpy
from rover_bench.course_runner import CourseRunner, SimulatorStopped


def parse_seeds(text):
    seeds = []
    for part in text.split(','):
        first, _, last = part.partition('-')
        seeds.extend(range(int(first), int(last or first) + 1))
    return seeds


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller', choices=['custom', 'nav2'], required=True)
    parser.add_argument('--seeds', required=True, help='such as 0-99 or 3,8,20-29')
    parser.add_argument('--out', required=True)
    parser.add_argument('--margins', choices=['none', 'fixed', 'learned'], default='learned',
                        help='extra space for moving obstacles, custom controller only')
    parser.add_argument('--kind', choices=['normal', 'busy'], default='normal')
    parser.add_argument('--mapping', action='store_true',
                        help='the rover finds its own position, starting each room with no map')
    options = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    done = set()
    if os.path.exists(options.out):
        with open(options.out) as file:
            done = {json.loads(line)['seed'] for line in file}
    os.makedirs(os.path.dirname(os.path.abspath(options.out)), exist_ok=True)

    rclpy.init()
    runner = CourseRunner(options.controller, mapping=options.mapping)
    try:
        runner.wait_until_ready()
        for seed in parse_seeds(options.seeds):
            if seed in done:
                continue
            course = runner.load(seed, options.kind)
            started = time.monotonic()
            run = runner.drive_to(course.goal_x, course.goal_y)
            pace = run['time'] / (time.monotonic() - started)
            run = {'seed': seed, 'controller': options.controller, 'kind': options.kind,
                   'margins': options.margins if options.controller == 'custom' else None,
                   'mapping': options.mapping,
                   'shortest_path': round(course.shortest_path, 3), **run}
            with open(options.out, 'a') as file:
                file.write(json.dumps(run) + '\n')
            print(f'{options.controller} {seed}: {run["result"]} in {run["time"]:.1f} s, '
                  f'closest {run["closest"] * 100:.1f} cm, map error {run["map_error"] * 100:.1f} cm '
                  f'({pace:.1f}x real time)',
                  flush=True)
    except SimulatorStopped as problem:
        sys.exit(f'Stopped: {problem}')
