"""Webots plugin that turns drive commands into wheel motion.

It listens to /cmd_vel, sets the wheel speeds, and works out where the robot has
moved from how far the wheels turned. That estimate is published on /odom.
On the real rover, the Raspberry Pi and Pico will do this job.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.time import Time
from tf2_ros import TransformBroadcaster

from rover_sim.drive_math import move_pose, wheel_speeds


class WheelDriver:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.radius = float(properties['wheelRadius'])
        self.separation = float(properties['wheelSeparation'])
        self.max_wheel_speed = float(properties['maxWheelSpeed'])
        self.command_timeout = float(properties.get('commandTimeout', '0.5'))

        self.motors = [self.robot.getDevice(properties[k]) for k in ('leftMotor', 'rightMotor')]
        for motor in self.motors:
            motor.setPosition(float('inf'))
            motor.setVelocity(0.0)
        self.sensors = [self.robot.getDevice(properties[k]) for k in ('leftSensor', 'rightSensor')]
        for sensor in self.sensors:
            sensor.enable(int(self.robot.getBasicTimeStep()))

        self.command = (0.0, 0.0)
        self.command_time = -math.inf
        self.pose = (0.0, 0.0, 0.0)
        self.last_angles = None
        self.last_time = None

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('wheel_driver')
        self.node.create_subscription(TwistStamped, 'cmd_vel', self.on_command, 1)
        self.odom_publisher = self.node.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self.node)

    def on_command(self, message):
        self.command = (message.twist.linear.x, message.twist.angular.z)
        self.command_time = self.robot.getTime()

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        now = self.robot.getTime()

        # Stop if commands stop arriving, so a crashed program can't leave it driving.
        fresh = now - self.command_time <= self.command_timeout
        forward, turn = self.command if fresh else (0.0, 0.0)
        speeds = wheel_speeds(forward, turn, self.radius, self.separation, self.max_wheel_speed)
        for motor, speed in zip(self.motors, speeds):
            motor.setVelocity(speed)

        angles = [sensor.getValue() for sensor in self.sensors]
        if any(math.isnan(angle) for angle in angles):
            return
        if self.last_angles is not None and now > self.last_time:
            turned = [new - old for new, old in zip(angles, self.last_angles)]
            self.pose = move_pose(*self.pose, *turned, self.radius, self.separation)
            self.publish_odometry(now, turned, now - self.last_time)
        self.last_angles = angles
        self.last_time = now

    def publish_odometry(self, now, turned, elapsed):
        x, y, heading = self.pose
        message = Odometry()
        message.header.stamp = Time(seconds=now).to_msg()
        message.header.frame_id = 'odom'
        message.child_frame_id = 'base_link'
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.orientation.z = math.sin(heading / 2)
        message.pose.pose.orientation.w = math.cos(heading / 2)
        left, right = (angle * self.radius / elapsed for angle in turned)
        message.twist.twist.linear.x = (left + right) / 2
        message.twist.twist.angular.z = (right - left) / self.separation
        self.odom_publisher.publish(message)

        transform = TransformStamped()
        transform.header = message.header
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation = message.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)
