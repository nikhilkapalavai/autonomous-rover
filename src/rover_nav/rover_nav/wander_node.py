"""Drives around without a goal, turning away from obstacles.

    /scan  ->  /cmd_vel_raw
"""

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from rover_nav.scan import scan_to_points
from rover_nav.wander import Wanderer


class WanderNode(Node):
    def __init__(self):
        super().__init__('wander')
        self.wanderer = Wanderer()
        self.publisher = self.create_publisher(TwistStamped, 'cmd_vel_raw', 1)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 5)

    def on_scan(self, message):
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'base_link'
        command.twist.linear.x, command.twist.angular.z = (
            float(value) for value in self.wanderer.choose(scan_to_points(message)))
        self.publisher.publish(command)


def main():
    rclpy.init()
    node = WanderNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
