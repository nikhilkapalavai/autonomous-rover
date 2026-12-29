"""Drives to a goal using the avoidance code in avoidance.py.

    /goal_pose  ->  where to go, on the map
    /scan, /odom  ->  what is around the rover and how it is moving
    Nav2's planner  ->  a route, updated once a second
    /cmd_vel_raw  ->  the chosen speed and turn, ten times a second

Send an empty message on /cancel_goal to stop.

Set the parameter decision_log to a file name to record every decision, which
helps explain why the rover did something.
"""

import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty
from tf2_ros import Buffer, TransformException, TransformListener

from rover_nav.avoidance import choose_command
from rover_nav.motion import MotionTracker
from rover_nav.scan import scan_to_points


def pose_of(transform):
    """(x, y, heading) from a ROS transform."""
    move, turn = transform.transform.translation, transform.transform.rotation
    return move.x, move.y, 2 * math.atan2(turn.z, turn.w)


def to_outer(points, pose):
    """Points seen from the rover, as seen from the frame the pose is in."""
    x, y, heading = pose
    cos, sin = math.cos(heading), math.sin(heading)
    return points @ np.array([[cos, sin], [-sin, cos]]) + (x, y)


def to_rover(points, pose):
    x, y, heading = pose
    cos, sin = math.cos(heading), math.sin(heading)
    return (np.asarray(points) - (x, y)) @ np.array([[cos, -sin], [sin, cos]])


class NavigatorNode(Node):
    def __init__(self):
        super().__init__('navigator')
        self.goal_tolerance = self.declare_parameter('goal_tolerance', 0.12).value
        self.stuck_time = self.declare_parameter('stuck_time', 8.0).value
        self.escape_time = self.declare_parameter('escape_time', 3.0).value

        log = self.declare_parameter('decision_log', '').value
        self.decision_log = open(log, 'w') if log else None

        self.goal = None
        self.route = None
        self.planning = False
        self.plan_time = -math.inf
        self.speed = self.turn = 0.0
        self.tracker = MotionTracker()
        self.progress = None  # (time, x, y) when the rover last got somewhere new
        self.escape_until = -math.inf
        self.escape_point = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.publisher = self.create_publisher(TwistStamped, 'cmd_vel_raw', 1)
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 1)
        self.create_subscription(Empty, 'cancel_goal', lambda _: self.finish('Goal cancelled'), 1)
        self.create_subscription(Odometry, 'odom', self.on_odometry, 5)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 1)

    def on_goal(self, message):
        self.goal = message
        self.route = None
        self.planning = False
        self.plan_time = -math.inf
        self.progress = None
        self.escape_until = -math.inf
        self.tracker = MotionTracker()

    def on_odometry(self, message):
        self.speed = message.twist.twist.linear.x
        self.turn = message.twist.twist.angular.z

    def finish(self, reason):
        if self.goal is not None:
            self.get_logger().info(reason)
        self.goal = self.route = None
        self.drive(0.0, 0.0)

    def drive(self, speed, turn):
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'base_link'
        command.twist.linear.x, command.twist.angular.z = float(speed), float(turn)
        self.publisher.publish(command)

    def on_scan(self, message):
        if self.goal is None:
            return
        try:
            on_map = pose_of(self.tf_buffer.lookup_transform('map', 'base_link', Time()))
            in_odom = pose_of(self.tf_buffer.lookup_transform('odom', 'base_link', Time()))
        except TransformException:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        goal = self.goal.pose.position
        if math.dist(on_map[:2], (goal.x, goal.y)) < self.goal_tolerance:
            self.finish('Reached the goal')
            return

        if now - self.plan_time >= 1.0:
            self.request_route(now)

        points = scan_to_points(message)
        velocities = self.tracker.velocities(to_outer(points, in_odom), now)
        velocities = to_rover(velocities, (0.0, 0.0, in_odom[2]))

        route = self.escape_route(points, on_map, now)
        if route is None:
            if self.route is None:
                self.drive(0.0, 0.0)
                return
            route = to_rover(self.route, on_map)
        choice = choose_command(self.speed, self.turn, points, route, velocities)
        self.drive(choice.speed, choice.turn)
        if self.decision_log:
            delay = now - Time.from_msg(message.header.stamp).nanoseconds / 1e9
            self.decision_log.write(json.dumps({
                'time': round(now, 2), 'scan_delay': round(delay, 3),
                'pose': [round(v, 3) for v in on_map],
                'moving': [round(self.speed, 3), round(self.turn, 3)],
                'command': [round(choice.speed, 3), round(choice.turn, 3)],
                'blocked': choice.blocked, 'escaping': now < self.escape_until,
                'route': np.round(np.asarray(route)[:40:5], 2).tolist()}) + '\n')
            self.decision_log.flush()

    def escape_route(self, points, on_map, now):
        """If the rover hasn't moved for a while, head for the most open space."""
        if self.progress is None or math.dist(on_map[:2], self.progress[1:]) > 0.2:
            self.progress = (now, *on_map[:2])
        if now < self.escape_until:
            return to_rover([on_map[:2], self.escape_point], on_map)
        if now - self.progress[0] < self.stuck_time or len(points) == 0:
            return None
        self.get_logger().info('Not getting anywhere, moving to open space')
        distance = np.hypot(points[:, 0], points[:, 1])
        angle = np.arctan2(points[:, 1], points[:, 0])
        directions = np.linspace(-math.pi, math.pi, 24, endpoint=False)
        apart = np.abs(np.angle(np.exp(1j * (angle[:, None] - directions))))
        room = np.where(apart < 0.3, distance[:, None], np.inf).min(axis=0)
        best = directions[int(np.argmax(np.where(np.isfinite(room), room, 0)))]
        reach = min(float(room.max()), 0.8)
        ahead = np.array([[reach * math.cos(best), reach * math.sin(best)]])
        self.escape_point = tuple(to_outer(ahead, on_map)[0])
        self.escape_until = now + self.escape_time
        self.progress = (now, *on_map[:2])
        return to_rover([on_map[:2], self.escape_point], on_map)

    def request_route(self, now):
        self.plan_time = now
        if self.planning or not self.planner.server_is_ready():
            return
        self.planning = True
        goal = self.goal
        request = ComputePathToPose.Goal(goal=goal, planner_id='GridBased', use_start=False)

        def on_accepted(future):
            handle = future.result()
            if handle.accepted:
                handle.get_result_async().add_done_callback(on_route)
            else:
                self.planning = False

        def on_route(future):
            self.planning = False
            poses = future.result().result.path.poses
            if self.goal is goal and len(poses) >= 2:
                self.route = [(p.pose.position.x, p.pose.position.y) for p in poses]

        self.planner.send_goal_async(request).add_done_callback(on_accepted)


def main():
    rclpy.init()
    node = NavigatorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
