"""Drives to a goal using the avoidance code in avoidance.py.

    /goal_pose  ->  where to go, on the map
    /scan, /odom  ->  what is around the rover and how it is moving
    Nav2's planner  ->  a route, updated once a second
    /cmd_vel_raw  ->  the chosen speed and turn, ten times a second
    /follow  ->  true = follow the person in front, false = stop following
    /nav_state  ->  "arrived" on reaching a goal; "following", "hidden" or "lost"
                    while following someone

Send the current time on /cancel_goal to stop. Messages on different topics can arrive
in the wrong order, so a cancel sent before the newest goal is ignored.
Send an empty message on /forget_movers to clear what it has learned about moving
obstacles.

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
from std_msgs.msg import Bool, Empty, Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from rover_nav.avoidance import choose_command
from rover_nav.follow import Follower, find_people
from rover_nav.margins import FIXED_MARGINS, LearnedMargins
from rover_nav.scan import scan_to_points
from rover_nav.tracking import ObjectTracker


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

        self.follower = None  # set while following someone
        self.people = None
        self.last_state = None
        self.goal = None
        self.job_time = 0.0  # when the newest goal or follow request was made
        self.route = None
        self.planning = False
        self.plan_time = -math.inf
        self.speed = self.turn = 0.0
        self.margin_type = self.declare_parameter('margins', 'learned').value
        self.tracker = ObjectTracker()
        self.margins = LearnedMargins()
        self.progress = None  # (time, x, y) when the rover last got somewhere new
        self.escape_until = -math.inf
        self.escape_point = None
        self.last_choice = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.publisher = self.create_publisher(TwistStamped, 'cmd_vel_raw', 1)
        self.state_publisher = self.create_publisher(String, 'nav_state', 10)
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 1)
        self.create_subscription(Bool, 'follow', self.on_follow, 1)
        self.create_subscription(Header, 'cancel_goal', self.on_cancel, 1)
        self.create_subscription(Empty, 'forget_movers', lambda _: self.forget(), 1)
        self.create_subscription(Odometry, 'odom', self.on_odometry, 5)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 1)

    def on_follow(self, message):
        if message.data:
            self.job_time = self.get_clock().now().nanoseconds / 1e9
            self.goal = self.route = None
            if self.follower is None:
                self.follower, self.people = Follower(), ObjectTracker(find_people)
        elif self.follower is not None:
            self.finish('Stopped following')

    def on_cancel(self, message):
        if Time.from_msg(message.stamp).nanoseconds / 1e9 > self.job_time:
            self.finish('Goal cancelled')

    def announce(self, state):
        if state != self.last_state or state == 'arrived':
            self.state_publisher.publish(String(data=state))
        self.last_state = state

    def on_goal(self, message):
        self.follower = None
        self.goal = message
        self.job_time = Time.from_msg(message.header.stamp).nanoseconds / 1e9
        self.route = None
        self.planning = False
        self.plan_time = -math.inf
        self.progress = None
        self.escape_until = -math.inf

    def forget(self):
        """Clear everything learned about moving obstacles."""
        self.tracker = ObjectTracker()
        self.margins.forget()

    def on_odometry(self, message):
        self.speed = message.twist.twist.linear.x
        self.turn = message.twist.twist.angular.z

    def finish(self, reason):
        if self.goal is not None or self.follower is not None:
            self.get_logger().info(reason)
        self.goal = self.route = self.follower = self.last_choice = None
        self.drive(0.0, 0.0)

    def drive(self, speed, turn):
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'base_link'
        command.twist.linear.x, command.twist.angular.z = float(speed), float(turn)
        self.publisher.publish(command)

    def on_scan(self, message):
        if self.goal is None and self.follower is None:
            return
        try:
            on_map = pose_of(self.tf_buffer.lookup_transform('map', 'base_link', Time()))
            in_odom = pose_of(self.tf_buffer.lookup_transform('odom', 'base_link', Time()))
        except TransformException:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        points = scan_to_points(message)
        if self.follower is not None:
            self.choose_follow_goal(points, on_map, now)
        else:
            goal = self.goal.pose.position
            if math.dist(on_map[:2], (goal.x, goal.y)) < self.goal_tolerance:
                self.finish('Reached the goal')
                self.announce('arrived')
                return
        if self.goal is not None and now - self.plan_time >= (0.5 if self.follower else 1.0):
            self.request_route(now)

        velocities, movers = np.zeros_like(points), np.zeros(len(points), dtype=bool)
        self.tracker.update(to_outer(points, in_odom), now)
        moving = self.tracker.movers()
        for track in moving:
            velocities[track.points] = track.velocity
            movers[track.points] = True
        velocities = to_rover(velocities, (0.0, 0.0, in_odom[2]))
        margins = {'learned': self.margins.update(moving, now),
                   'fixed': FIXED_MARGINS,
                   'none': None}[self.margin_type]

        if self.goal is None:  # close enough to the person
            # Stay here, but still get out of the way of anything coming.
            route = np.zeros((2, 2))
        else:
            route = self.escape_route(points, on_map, now)
            if route is None:
                if self.route is None:
                    self.drive(0.0, 0.0)
                    return
                route = to_rover(self.route, on_map)
        choice = choose_command(self.speed, self.turn, points, route, velocities, movers, margins,
                                last=self.last_choice)
        self.last_choice = choice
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

    def choose_follow_goal(self, points, on_map, now):
        self.people.update(to_outer(points, on_map), now)
        place = self.follower.update(self.people.tracks, on_map, now)
        self.announce(self.follower.state)
        if place is None:
            self.goal = self.route = None
            self.progress = None
            return
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose.position.x, goal.pose.position.y = (float(v) for v in place)
        goal.pose.orientation.w = 1.0
        self.goal = goal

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
            same_job = self.goal is goal or (self.follower is not None and self.goal is not None)
            if same_job and len(poses) >= 2:
                self.route = [(p.pose.position.x, p.pose.position.y) for p in poses]

        self.planner.send_goal_async(request).add_done_callback(on_accepted)


def main():
    rclpy.init()
    node = NavigatorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
