"""How accurate is the rover's idea of where it is, while it maps rooms by itself?

    bash scripts/run_bench.sh 1 custom map_check --seeds 1000,1001,1002

In each room it wanders with an empty map. Every second, its position on the map is
compared with its true position. The same is done for its position from the wheels and
gyro alone, to see whether mapping makes things better or worse.
"""

import argparse
import json
import math
import sys

import rclpy
from rclpy.time import Time
from rover_bench.course_runner import CourseRunner, SimulatorStopped
from rover_bench.map_and_drive import wander
from rover_nav.navigator_node import pose_of, to_outer, to_rover


def check_room(runner, seed, seconds):
    runner.load(seed)
    runner.start()

    def odometry():
        return pose_of(runner.tf_buffer.lookup_transform('odom', 'base_link', Time()))

    status = runner.next_status()
    true_start, odom_start = (status.x, status.y, status.heading), odometry()
    stop = wander(runner)
    begin, on_map, by_wheels = runner.next_status().time, [], []
    while (status := runner.next_status()).time < begin + seconds and not status.collided:
        if status.time < begin + len(on_map) + 1:
            continue
        on_map.append(runner.map_error())
        expected = to_outer(to_rover([(status.x, status.y)], true_start), odom_start)[0]
        by_wheels.append(math.dist(expected, odometry()[:2]))
    stop()
    return {'seed': seed, 'worst': round(max(on_map), 3), 'final': round(on_map[-1], 3),
            'wheels_worst': round(max(by_wheels), 3), 'distance': round(status.distance_driven, 1),
            'seconds': len(on_map)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seeds', required=True, help='room numbers, separated by commas')
    parser.add_argument('--seconds', type=float, default=75.0)
    parser.add_argument('--out', help='add one line per room to this file')
    parser.add_argument('--controller', help='ignored; nothing is planned here')
    options = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    runner = CourseRunner('custom')
    try:
        for seed in map(int, options.seeds.split(',')):
            room = check_room(runner, seed, options.seconds)
            print(f'Room {seed}: worst map error {room["worst"] * 100:.0f} cm, wheels alone '
                  f'{room["wheels_worst"] * 100:.0f} cm, over {room["distance"]} m', flush=True)
            if options.out:
                with open(options.out, 'a') as file:
                    file.write(json.dumps(room) + '\n')
    except SimulatorStopped as problem:
        sys.exit(f'Stopped: {problem}')
