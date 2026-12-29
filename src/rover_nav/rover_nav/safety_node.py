"""Checks every drive command against the lidar before it reaches the motors.

    /cmd_vel_raw + /scan  ->  /cmd_vel
"""

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from rover_nav.safety import limit_command
from rover_nav.scan import scan_to_points


class SafetyNode(Node):
    def __init__(self):
        super().__init__('safety')
        self.scan_timeout = self.declare_parameter('scan_timeout', 0.5).value
        self.points = None
        self.scan_time = None
        self.publisher = self.create_publisher(TwistStamped, 'cmd_vel', 1)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 5)
        self.create_subscription(TwistStamped, 'cmd_vel_raw', self.on_command, 1)

    def on_scan(self, message):
        self.points = scan_to_points(message)
        self.scan_time = self.get_clock().now()

    def on_command(self, message):
        now = self.get_clock().now()
        speed = turn = 0.0
        # Without fresh lidar data the rover is blind, so it stops.
        if self.points is not None and (now - self.scan_time).nanoseconds < self.scan_timeout * 1e9:
            speed, turn = limit_command(message.twist.linear.x, message.twist.angular.z, self.points)
        else:
            self.get_logger().warning('No recent lidar data, stopping', throttle_duration_sec=5.0)
        safe = TwistStamped()
        safe.header.stamp = now.to_msg()
        safe.header.frame_id = 'base_link'
        safe.twist.linear.x, safe.twist.angular.z = float(speed), float(turn)
        self.publisher.publish(safe)


def main():
    rclpy.init()
    node = SafetyNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
