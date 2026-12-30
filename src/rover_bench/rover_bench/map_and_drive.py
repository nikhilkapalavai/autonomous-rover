"""Phase 2 check: map a new room, then drive to 5 chosen points in a row.

    ros2 run rover_bench map_and_drive --seed 1002 --map results/room
"""

import argparse
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from rover_bench.course_runner import CourseRunner, SimulatorStopped, free_points
from rover_nav.scan import scan_to_points
from rover_nav.wander import Wanderer
from rover_sim.course import make_course
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import SaveMap
from std_msgs.msg import String


def wander(runner):
    """Start wandering around. Returns a function that stops it."""
    wanderer = Wanderer()
    publisher = runner.create_publisher(TwistStamped, 'cmd_vel_raw', 1)

    def on_scan(message):
        command = TwistStamped()
        command.header.stamp = runner.get_clock().now().to_msg()
        speed, turn = wanderer.choose(scan_to_points(message))
        command.twist.linear.x, command.twist.angular.z = float(speed), float(turn)
        publisher.publish(command)

    subscription = runner.create_subscription(LaserScan, 'scan', on_scan, 1)

    def stop():
        runner.destroy_subscription(subscription)
        publisher.publish(TwistStamped())
        runner.wait(1.0)
    return stop


def explore(runner, seconds):
    """Wander around so the lidar sees the whole room."""
    stop = wander(runner)
    runner.wait(seconds)
    stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=1002)
    parser.add_argument('--controller', choices=['custom', 'nav2'], default='custom')
    parser.add_argument('--explore', type=float, default=90.0, help='seconds to spend mapping')
    parser.add_argument('--map', help='save the map here, without a file ending')
    options = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    runner = CourseRunner(options.controller)
    try:
        runner.wait_until_ready()
        runner.load(options.seed)
        runner.start()
        explore(runner, options.explore)
        print(f'Mapped the room in {options.explore:.0f} s, '
              f'map error {runner.map_error() * 100:.1f} cm', flush=True)
        if options.map:
            client = runner.create_client(SaveMap, 'slam_toolbox/save_map')
            runner.call(client, SaveMap.Request(name=String(data=options.map)))
        points = free_points(make_course(options.seed), 5, np.random.default_rng(options.seed))
        reached = 0
        for number, (x, y) in enumerate(points, 1):
            run = runner.drive_to(x, y)
            print(f'Point {number} at ({x:.1f}, {y:.1f}): {run["result"]} in {run["time"]:.1f} s, '
                  f'{run["distance"]:.1f} m, map error {run["map_error"] * 100:.1f} cm', flush=True)
            if run['result'] != 'success':
                break
            reached += 1
        print(f'{"PASS" if reached == 5 else "FAIL"}: reached {reached} of 5 points in a row')
        sys.exit(reached != 5)
    except SimulatorStopped as problem:
        sys.exit(f'Stopped: {problem}')
