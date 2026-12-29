"""Phase 1 check: wander for 10 simulated minutes without touching anything.

    ros2 run rover_bench wander_check
"""

import sys

import rclpy
from rclpy.node import Node
from rover_interfaces.msg import RunStatus

SECONDS = 600


def main():
    rclpy.init()
    node = Node('wander_check')
    latest = []
    node.create_subscription(RunStatus, 'run_status', lambda message: latest.append(message), 10)
    next_report = 60
    while True:
        rclpy.spin_once(node, timeout_sec=20)
        if not latest:
            sys.exit('FAIL: no data from the simulator')
        status = latest[-1]
        latest.clear()
        if status.collided or status.time >= SECONDS:
            break
        if status.time >= next_report:
            print(f'{status.time:.0f} s, {status.distance_driven:.1f} m, '
                  f'closest {status.closest_approach * 100:.1f} cm', flush=True)
            next_report += 60
    print(f'{"FAIL: hit something" if status.collided else "PASS"} after {status.time:.0f} s and '
          f'{status.distance_driven:.1f} m; closest approach {status.closest_approach * 100:.1f} cm')
    sys.exit(status.collided)
