"""Used by scripts/film.sh: starts a job, films it, and stops."""

import argparse

import rclpy
from rover_bench.mission_check import MissionRunner
from std_msgs.msg import Bool


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, required=True)
    parser.add_argument('--kind', required=True)
    parser.add_argument('--seconds', type=float, required=True)
    parser.add_argument('--command', required=True)
    options = parser.parse_args()
    rclpy.init()
    runner = MissionRunner()
    camera = runner.create_publisher(Bool, 'record_movie', 1)
    course = runner.load(options.seed, options.kind)
    camera.publish(Bool(data=True))
    runner.wait(1.0)
    runner.start()
    if options.command == 'goal':
        runner.send_goal(course.goal_x, course.goal_y)
    else:
        runner.tell(options.command)
    begin = runner.next_status().run_time
    while (status := runner.next_status()).run_time < begin + options.seconds:
        if status.collided:
            print('Hit something, so this take is no good', flush=True)
            break
        if options.command == 'goal' and status.distance_to_goal < 0.15:
            runner.wait(1.5)
            break
    camera.publish(Bool(data=False))
    runner.wait(1.0)
    print(f'Filmed {status.run_time - begin:.0f} s, closest gap {status.closest_approach * 100:.0f} cm')
    # Webots turns the pictures into a video after filming stops.
    runner.wait(20.0)


if __name__ == '__main__':
    main()
