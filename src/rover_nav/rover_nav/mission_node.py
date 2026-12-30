"""Listens to typed commands and carries them out.

    /command  ->  a sentence, such as "go to the desk, then come back"
    /say      ->  what the rover answers

It turns each sentence into checked steps, asking if it isn't sure what you meant
(dialogue.py), and runs them one at a time. The driving itself is done by the navigator.
"""

import json
import math
import os

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from rover_nav.commands import HOME
from rover_nav.dialogue import Dialogue
from rover_nav.explore import FREE, UNKNOWN, WALL, RoomToExplore, next_place
from rover_nav.navigator_node import pose_of

GIVE_UP_TIME = 120.0


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission')
        self.places_file = self.declare_parameter('places_file', '').value
        self.explore_rule = self.declare_parameter('explore_rule', 'advantage').value
        self.places = {}
        if self.places_file and os.path.exists(self.places_file):
            with open(self.places_file) as file:
                self.places = {name: tuple(point) for name, point in json.load(file).items()}

        self.dialogue = Dialogue()
        self.steps = []
        self.current = None
        self.started = 0.0
        self.arrived = False
        self.target = (0.0, 0.0)
        self.map = None
        self.unreachable = []
        self.exploring_to = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.answers = self.create_publisher(String, 'say', 10)
        self.goals = self.create_publisher(PoseStamped, 'goal_pose', 1)
        self.cancels = self.create_publisher(Header, 'cancel_goal', 1)
        self.follows = self.create_publisher(Bool, 'follow', 1)
        self.create_subscription(String, 'command', self.on_command, 10)
        self.create_subscription(String, 'nav_state', self.on_nav_state, 10)
        latest_only = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latest_only)
        self.create_timer(0.2, self.work)

    # --- inputs ---

    def on_map(self, message):
        self.map = message

    def on_nav_state(self, message):
        # News of the last arrival can come in just after a new goal is sent.
        here = self.position()
        if message.data == 'arrived' and here and math.dist(here[:2], self.target) < 0.5:
            self.arrived = True

    def on_command(self, message):
        reply = self.dialogue.hear(message.data, self.places)
        if reply.say:
            self.say(reply.say)
        if reply.steps:
            self.stop_moving()  # a new command replaces the old one
            self.steps = list(reply.steps)

    # --- helpers ---

    def say(self, text):
        self.get_logger().info(text)
        self.answers.publish(String(data=text))

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def position(self):
        try:
            return pose_of(self.tf_buffer.lookup_transform('map', 'base_link', Time()))
        except TransformException:
            return None

    def stop_moving(self):
        self.cancel_drive()
        self.steps, self.current = [], None

    def cancel_drive(self):
        self.cancels.publish(Header(stamp=self.get_clock().now().to_msg()))

    def drive_to(self, point):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = (float(v) for v in point[:2])
        goal.pose.orientation.w = 1.0
        self.arrived = False
        self.target = (goal.pose.position.x, goal.pose.position.y)
        self.started = self.now()
        self.goals.publish(goal)

    def save_places(self):
        if self.places_file:
            with open(self.places_file, 'w') as file:
                json.dump(self.places, file, indent=2)

    # --- running steps ---

    def work(self):
        here = self.position()
        if here is None:
            return
        if HOME not in self.places:
            self.places[HOME] = here[:2]
        if self.current is None:
            if self.steps:
                self.current = self.steps.pop(0)
                self.begin(self.current, here)
            return
        self.carry_on(self.current, here)

    def begin(self, step, here):
        self.started = self.now()
        if step.action == 'go':
            self.say(f'Going to {step.value}.')
            self.drive_to(self.places[step.value])
        elif step.action == 'wait':
            self.say(f'Waiting {step.value:.0f} seconds.')
        elif step.action == 'follow':
            self.say('Following. Say "stop" when you want me to stop.')
            self.follows.publish(Bool(data=True))
        elif step.action == 'explore':
            self.say('Exploring.')
            self.unreachable, self.exploring_to = [], None
        else:
            if step.action == 'stop':
                self.say('Stopped.')
            elif step.action == 'save':
                self.places[step.value] = here[:2]
                self.save_places()
                self.say(f'I\'ll remember this place as {step.value}.')
            elif step.action == 'forget':
                del self.places[step.value]
                self.save_places()
                self.say(f'Forgot {step.value}.')
            elif step.action == 'where':
                known = ', '.join(sorted(self.places))
                nearest = min(self.places, key=lambda name: math.dist(self.places[name], here[:2]))
                away = math.dist(self.places[nearest], here[:2])
                self.say(f'I\'m {away:.1f} m from {nearest}. I know: {known}.')
            self.current = None

    def carry_on(self, step, here):
        waited = self.now() - self.started
        if step.action == 'go':
            if self.arrived:
                self.say(f'I\'m at {step.value}.')
                self.current = None
            elif waited > GIVE_UP_TIME:
                self.stop_moving()
                self.say(f'I couldn\'t get to {step.value}, so I stopped.')
        elif step.action == 'wait' and waited >= step.value:
            self.current = None
        elif step.action == 'explore':
            self.keep_exploring(here, waited)

    def keep_exploring(self, here, waited):
        if self.map is None:
            return
        if self.exploring_to is not None and not self.arrived and waited < 40.0:
            # Look again now and then: a frontier is often seen before it is reached.
            if waited < 1.0 or round(waited / 0.2) % 10:
                return
            still_there = any(math.dist(f['point'], self.exploring_to) < 0.5
                              for f in self.room(here).frontiers)
            if still_there:
                return
        elif self.exploring_to is not None:
            # Arrived, or took too long. Either way, don't pick this spot again.
            self.unreachable.append(self.exploring_to)
        place = next_place(self.room(here), self.explore_rule, self.unreachable)
        if place is None:
            self.cancel_drive()
            self.say('Finished exploring. The map is complete.')
            self.current = None
            return
        self.exploring_to = place
        self.drive_to(place)

    def room(self, here):
        info = self.map.info
        values = np.array(self.map.data, dtype=int).reshape(info.height, info.width).T
        cells = np.full(values.shape, UNKNOWN)
        cells[(values >= 0) & (values < 25)] = FREE
        cells[values >= 65] = WALL
        return RoomToExplore(cells, info.resolution,
                             (info.origin.position.x, info.origin.position.y), here)


def main():
    rclpy.init()
    node = MissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
