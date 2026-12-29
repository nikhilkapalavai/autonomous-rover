"""Webots plugin that sets up courses and scores them.

It works from the simulator's true positions, which the rover never sees. It
also publishes /clock, so ROS 2 programs follow simulated time.
"""

import math
import time

import rclpy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock

from rover_interfaces.msg import RunStatus
from rover_interfaces.srv import LoadCourse
from rover_sim import world
from rover_sim.course import make_course
from rover_sim.geometry import distance_to_shape, rover_clearance

# The physics engine lets things touch at a gap of about a millimetre.
TOUCHING = 0.002


class Referee:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.max_pace = float(properties.get('maxPace', '0'))
        self.rover = self.robot.getFromDef('ROVER')
        self.course_group = self.robot.getFromDef('COURSE')
        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('referee')
        self.clock_publisher = self.node.create_publisher(Clock, '/clock', 10)
        self.status_publisher = self.node.create_publisher(RunStatus, 'run_status', 10)
        self.node.create_service(LoadCourse, 'load_course', self.on_load_course)
        self.pace_start = None
        self.steps = 0
        self.begin(make_course(int(properties.get('seed', '0'))))

    def begin(self, course):
        self.course = course
        self.started = self.robot.getTime()
        self.movers = [self.robot.getFromDef(f'MOVER_{i}') for i in range(len(course.movers))]
        self.closest = math.inf
        self.driven = 0.0
        self.last_position = None

    def on_load_course(self, request, response):
        course = make_course(request.seed)
        children = self.course_group.getField('children')
        while children.getCount():
            children.removeMF(0)
        children.importMFNodeFromString(0, world.course_nodes(course))
        x, y, heading = course.start
        self.rover.getField('translation').setSFVec3f([x, y, 0.0005])
        self.rover.getField('rotation').setSFRotation([0, 0, 1, heading])
        self.rover.resetPhysics()
        self.begin(course)
        response.width, response.depth = course.width, course.depth
        response.start_x, response.start_y, response.start_heading = course.start
        response.goal_x, response.goal_y = course.goal
        response.shortest_path = course.shortest_path
        return response

    def step(self):
        now = self.robot.getTime()
        self.clock_publisher.publish(Clock(clock=Time(seconds=now).to_msg()))
        rclpy.spin_once(self.node, timeout_sec=0)

        elapsed = now - self.started
        for node, mover in zip(self.movers, self.course.movers):
            place = mover.at(elapsed)
            node.getField('translation').setSFVec3f([place.x, place.y, world.OBSTACLE_HEIGHT / 2])
        self.steps += 1
        if self.steps % 2 == 0:
            self.score(elapsed)
        self.keep_pace(now)

    def score(self, elapsed):
        x, y, _ = self.rover.getPosition()
        facing = self.rover.getOrientation()
        heading = math.atan2(facing[3], facing[0])
        clearance = 1.0
        for shape in self.course.shapes(elapsed):
            if distance_to_shape((x, y), shape) < clearance + 0.17:
                clearance = min(clearance, rover_clearance(x, y, heading, shape))
        self.closest = min(self.closest, clearance)
        if self.last_position is not None:
            self.driven += math.dist((x, y), self.last_position)
        self.last_position = (x, y)

        status = RunStatus()
        status.seed = self.course.seed
        status.time = elapsed
        status.x, status.y, status.heading = x, y, heading
        status.distance_to_goal = math.dist((x, y), self.course.goal)
        status.distance_driven = self.driven
        status.clearance = clearance
        status.closest_approach = self.closest
        status.collided = self.closest < TOUCHING
        self.status_publisher.publish(status)

    def keep_pace(self, now):
        """In fast mode, don't outrun the navigation software."""
        if self.max_pace <= 0:
            return
        if self.pace_start is None or self.steps % 500 == 0:
            self.pace_start = (time.monotonic(), now)
        wall, simulated = self.pace_start
        ahead = (now - simulated) / self.max_pace - (time.monotonic() - wall)
        if ahead > 0:
            time.sleep(ahead)
