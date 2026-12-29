"""Checks the rover's jobs in a room it has never seen: explore, go, return, follow.

    ros2 run rover_bench mission_check --jobs explore,go,follow

It sends the same typed commands a person would, and uses the simulator's true
positions to judge whether each job was really done.
"""

import argparse
import math
import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from rover_bench.course_runner import CourseRunner, SimulatorStopped
from rover_sim.course import Grid, make_course
from std_msgs.msg import String


class MissionRunner(CourseRunner):
    def __init__(self):
        super().__init__('custom')
        self.said, self.map, self.state = [], None, None
        self.commands = self.create_publisher(String, 'command', 10)
        self.create_subscription(String, 'say', lambda m: self.said.append(m.data), 10)
        self.create_subscription(String, 'nav_state', self.on_state, 10)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_map(self, message):
        self.map = message

    def on_state(self, message):
        self.state = message.data

    def tell(self, text):
        print(f'You:   {text}', flush=True)
        self.said.clear()
        self.commands.publish(String(data=text))

    def wait_to_hear(self, words, seconds):
        """Wait for the rover to say something. Returns the time taken, or None."""
        started = self.next_status().time
        while (status := self.next_status()).time < started + seconds:
            if any(words in text for text in self.said):
                break
            if status.collided:
                print('Collision', flush=True)
                return None
        for text in self.said:
            print(f'Rover: {text}', flush=True)
        heard = any(words in text for text in self.said)
        return status.time - started if heard else None

    def share_mapped(self, course):
        """How much of the floor that can be seen is on the map."""
        info = self.map.info
        values = np.array(self.map.data).reshape(info.height, info.width)
        grid = Grid(course.width, course.depth, [*course.boxes, *course.circles])
        spots = grid.centres[grid.gap > 0.1][::7]
        true_pose, map_pose = self.map_offset
        from rover_nav.navigator_node import to_outer, to_rover
        on_map = to_outer(to_rover(spots, true_pose), map_pose)
        columns = ((on_map[:, 0] - info.origin.position.x) / info.resolution).astype(int)
        rows = ((on_map[:, 1] - info.origin.position.y) / info.resolution).astype(int)
        inside = (columns >= 0) & (columns < info.width) & (rows >= 0) & (rows < info.height)
        known = np.zeros(len(spots), dtype=bool)
        known[inside] = values[rows[inside], columns[inside]] >= 0
        return float(known.mean())


def check_explore(runner, seed):
    runner.load(seed)
    course = make_course(seed)
    runner.start()
    runner.tell('explore the room')
    took = runner.wait_to_hear('Finished exploring', 240)
    share = runner.share_mapped(course)
    driven = runner.next_status().distance_driven
    print(f'Explore: {share:.0%} of the floor mapped, {driven:.1f} m driven'
          + (f' in {took:.0f} s' if took else ', did not finish'), flush=True)
    return took is not None and share > 0.95


def check_go(runner, seed):
    """Remember this place, get driven somewhere else, then go back to it by name."""
    status = runner.next_status()
    start = (status.x, status.y)
    runner.tell('save this place as the desk')
    runner.wait_to_hear('remember', 5)
    runner.tell('come back')
    if runner.wait_to_hear("I'm at home", 120) is None:
        return False
    home = runner.next_status()
    course = make_course(seed)
    home_error = math.dist((home.x, home.y), course.start[:2])
    runner.tell('go to the desk')
    if runner.wait_to_hear("I'm at desk", 120) is None:
        return False
    status = runner.next_status()
    desk_error = math.dist((status.x, status.y), start)
    print(f'Go: ended {home_error * 100:.0f} cm from home and {desk_error * 100:.0f} cm from the desk',
          flush=True)
    return max(home_error, desk_error) < 0.3


def check_follow(runner, seed, seconds=90):
    course_seed, course = seed, make_course(seed, 'follow')
    runner.load(course_seed, 'follow')
    runner.start()
    runner.tell('follow me')
    walk = course.movers[0].walk
    gaps, states = [], []
    started = runner.next_status().time
    while (status := runner.next_status()).time < started + seconds:
        person = walk.at(status.run_time)
        gaps.append(math.dist((person.x, person.y), (status.x, status.y)))
        states.append(runner.state)
        if status.collided:
            break
    runner.tell('stop')
    gaps = np.array(gaps)
    near = float((gaps < 1.8).mean())
    locked = states.count('following') / len(states)
    print(f'Follow: person walked {walk.distance(status.run_time):.1f} m; within 1.8 m {near:.0%} of the '
          f'time, average {gaps.mean():.2f} m; person in sight {locked:.0%}; closest gap '
          f'{status.closest_approach * 100:.0f} cm', flush=True)
    return near > 0.8 and not status.collided


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, default=1002)
    parser.add_argument('--jobs', default='explore,go,follow')
    parser.add_argument('--controller', help='ignored; these jobs need the custom one')
    options = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    runner = MissionRunner()
    checks = {'explore': check_explore, 'go': check_go, 'follow': check_follow}
    try:
        results = {}
        for job in options.jobs.split(','):
            results[job] = checks[job](runner, options.seed)
    except SimulatorStopped as problem:
        sys.exit(f'Stopped: {problem}')
    for job, passed in results.items():
        print(f'{"PASS" if passed else "FAIL"}: {job}')
    sys.exit(not all(results.values()))
