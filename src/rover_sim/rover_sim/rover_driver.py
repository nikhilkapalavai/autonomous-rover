"""Webots plugin that connects the simulated rover to ROS 2.

    /cmd_vel  ->  wheel speeds
    wheel encoders and gyro  ->  /odom, the rover's own estimate of its movement
    lidar  ->  /scan

On the real rover, the Raspberry Pi and Pico do this job, and the rest of the
code stays the same. Noise is added here so the simulation isn't too perfect:
the wheels slip, the gyro drifts a little and the lidar readings jitter.
"""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from rover_sim import world
from rover_sim.drive_math import approach, move_pose, wheel_speeds


class RoverDriver:
    latest_pose = None  # the rover's own estimate, read by the referee

    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.time_step = int(self.robot.getBasicTimeStep())

        def number(name, default):
            return float(properties.get(name, default))

        self.max_accel = number('maxAccel', 0.5)
        self.max_turn_accel = number('maxTurnAccel', 3.0)
        self.max_wheel_speed = number('maxWheelSpeed', 14.0)
        self.command_timeout = number('commandTimeout', 0.5)
        self.lidar_noise = number('lidarNoise', 0.015)
        self.wheel_noise = number('wheelNoise', 0.05)
        self.gyro_noise = number('gyroNoise', 0.005)
        self.random = np.random.default_rng(int(number('noiseSeed', 1)))
        # Small faults that stay the same for the whole run, as on a real rover.
        self.wheel_error = 1 + self.random.normal(0, number('wheelError', 0.01), 2)
        self.gyro_drift = self.random.normal(0, number('gyroDrift', 0.001))

        self.motors = [self.robot.getDevice(f'{side} motor') for side in ('left', 'right')]
        self.encoders = [self.robot.getDevice(f'{side} encoder') for side in ('left', 'right')]
        for motor in self.motors:
            motor.setPosition(float('inf'))
            motor.setVelocity(0.0)
        for encoder in self.encoders:
            encoder.enable(self.time_step)
        self.gyro = self.robot.getDevice('gyro')
        self.gyro.enable(self.time_step)
        self.scan_period = 0.1
        self.lidar = self.robot.getDevice('lidar')
        self.lidar.enable(int(self.scan_period * 1000))

        self.command = (0.0, 0.0)
        self.command_time = -math.inf
        self.speed = self.turn = 0.0
        self.pose = (0.0, 0.0, 0.0)
        self.last_angles = None
        self.last_time = None
        self.last_scan = 0.0

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('rover_driver')
        self.node.create_subscription(TwistStamped, 'cmd_vel', self.on_command, 1)
        self.odom_publisher = self.node.create_publisher(Odometry, 'odom', 10)
        self.scan_publisher = self.node.create_publisher(LaserScan, 'scan', 5)
        self.tf_broadcaster = TransformBroadcaster(self.node)
        self.static_broadcaster = StaticTransformBroadcaster(self.node)
        mount = TransformStamped()
        mount.header.frame_id, mount.child_frame_id = 'base_link', 'lidar'
        mount.transform.translation.z = world.LIDAR_HEIGHT
        mount.transform.rotation.w = 1.0
        self.static_broadcaster.sendTransform(mount)

    def on_command(self, message):
        self.command = (message.twist.linear.x, message.twist.angular.z)
        self.command_time = self.robot.getTime()

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        now = self.robot.getTime()
        self.drive(now)
        self.measure_movement(now)
        if now - self.last_scan >= self.scan_period - 1e-6:
            self.last_scan = now
            self.publish_scan(now)

    def drive(self, now):
        # Stop if commands stop arriving, so a crashed program can't leave it driving.
        fresh = now - self.command_time <= self.command_timeout
        speed, turn = self.command if fresh else (0.0, 0.0)
        dt = self.time_step / 1000
        self.speed = approach(self.speed, speed, self.max_accel * dt)
        self.turn = approach(self.turn, turn, self.max_turn_accel * dt)
        speeds = wheel_speeds(self.speed, self.turn, world.WHEEL_RADIUS,
                              world.WHEEL_SEPARATION, self.max_wheel_speed)
        for motor, wheel_speed in zip(self.motors, speeds):
            motor.setVelocity(wheel_speed)

    def measure_movement(self, now):
        angles = np.array([encoder.getValue() for encoder in self.encoders])
        turn_rate = self.gyro.getValues()[2]
        if np.isnan(angles).any() or math.isnan(turn_rate):
            return
        if self.last_angles is not None and now > self.last_time:
            elapsed = now - self.last_time
            slip = self.wheel_error + self.random.normal(0, self.wheel_noise, 2)
            distance = float(((angles - self.last_angles) * slip).mean()) * world.WHEEL_RADIUS
            turn_rate += self.gyro_drift + self.random.normal(0, self.gyro_noise)
            # Wheels are good at distance and the gyro is good at turning, so
            # each is used for what it does best.
            self.pose = move_pose(*self.pose, distance, turn_rate * elapsed)
            RoverDriver.latest_pose = self.pose
            self.publish_odometry(now, distance / elapsed, turn_rate)
        self.last_angles, self.last_time = angles, now

    def publish_odometry(self, now, speed, turn_rate):
        x, y, heading = self.pose
        message = Odometry()
        message.header.stamp = Time(seconds=now).to_msg()
        message.header.frame_id = 'odom'
        message.child_frame_id = 'base_link'
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.orientation.z = math.sin(heading / 2)
        message.pose.pose.orientation.w = math.cos(heading / 2)
        message.twist.twist.linear.x = speed
        message.twist.twist.angular.z = turn_rate
        self.odom_publisher.publish(message)

        transform = TransformStamped()
        transform.header = message.header
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation = message.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)

    def publish_scan(self, now):
        image = self.lidar.getRangeImage()
        if not image:
            return
        # Webots scans clockwise from behind; ROS expects counter-clockwise.
        ranges = np.array(image, dtype=np.float32)[::-1]
        seen = np.isfinite(ranges)
        ranges[seen] += self.random.normal(0, self.lidar_noise, seen.sum())
        beams = len(ranges)
        message = LaserScan()
        message.header.stamp = Time(seconds=now).to_msg()
        message.header.frame_id = 'lidar'
        message.angle_increment = 2 * math.pi / beams
        message.angle_min = -math.pi + message.angle_increment / 2
        message.angle_max = message.angle_min + message.angle_increment * (beams - 1)
        message.scan_time = self.scan_period
        message.range_min = world.LIDAR_MIN_RANGE
        message.range_max = world.LIDAR_MAX_RANGE
        message.ranges = ranges.tolist()
        self.scan_publisher.publish(message)
