"""Webots plugin that sets up courses and scores them.

It works from the simulator's true positions, which the rover's own code never
sees. It also publishes /clock, so ROS 2 programs follow simulated time.

It shares one connection to Webots with the rover's driver, because each extra
connection has to be waited for at every step and slows the simulation down.
"""

import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, Empty
from tf2_ros import TransformBroadcaster

from rover_interfaces.msg import RunStatus
from rover_interfaces.srv import LoadCourse
from rover_sim import world
from rover_sim.course import make_course
from rover_sim.geometry import distance_to_shape, rover_clearance
from rover_sim.rover_driver import RoverDriver

# The physics engine lets things touch at a gap of about a millimetre.
TOUCHING = 0.002


class Referee:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.max_pace = float(properties.get('maxPace', '0'))
        self.rover = self.robot.getFromDef('ROVER')
        # Asking Webots a question takes a round trip over the network, which is
        # slow. Tracking makes it send the rover's position by itself.
        self.score_every = 2
        self.rover.enablePoseTracking(self.score_every * int(self.robot.getBasicTimeStep()))
        self.course_objects = self.robot.getFromDef('COURSE').getField('children')
        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('referee')
        self.clock_publisher = self.node.create_publisher(Clock, '/clock', 10)
        self.status_publisher = self.node.create_publisher(RunStatus, 'run_status', 10)
        self.node.create_service(LoadCourse, 'load_course', self.on_load_course)
        self.node.create_subscription(Empty, 'start_course', lambda _: self.start(), 1)
        self.true_position = properties.get('truePosition') == 'true'
        self.tf_broadcaster = TransformBroadcaster(self.node)
        self.movie = properties.get('movie', '')
        self.movie_running = self.movie_saving = False
        self.node.create_subscription(Bool, 'record_movie', self.on_record_movie, 1)
        self.pace_start = None
        self.steps = 0
        self.begin(make_course(int(properties.get('seed', '0')), properties.get('kind', 'normal')))
        self.start()

    def begin(self, course):
        self.course = course
        self.started = self.robot.getTime()
        self.loads = getattr(self, 'loads', 0) + 1
        self.mover_places = [self.robot.getFromDef(f'MOVER_{i}').getField('translation')
                             for i in range(len(course.movers))]
        self.run_started = None  # obstacles stand still until start() is called
        self.closest = math.inf
        self.driven = 0.0
        self.last_position = None

    def on_record_movie(self, message):
        """Start or stop filming the 3D view. Needs Webots to be running with a window."""
        if not self.movie or message.data == self.movie_running:
            return
        self.movie_running = message.data
        if message.data:
            self.robot.movieStartRecording(self.movie, 1280, 720, 0, 85, 1, False)
        else:
            self.robot.movieStopRecording()
            self.movie_saving = True

    def start(self):
        """Set the obstacles moving and start scoring."""
        self.run_started = self.robot.getTime()
        self.closest = math.inf
        self.driven = 0.0

    def on_load_course(self, request, response):
        course = make_course(request.seed, request.kind or 'normal')
        while self.course_objects.getCount():
            self.course_objects.removeMF(0)
        self.course_objects.importMFNodeFromString(0, world.course_nodes(course))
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

        elapsed = 0.0 if self.run_started is None else now - self.run_started
        for field, mover in zip(self.mover_places, self.course.movers):
            place = mover.at(elapsed)
            field.setSFVec3f([place.x, place.y, world.OBSTACLE_HEIGHT / 2])
        if self.movie_running or self.movie_saving:
            if self.robot.movieFailed():
                self.node.get_logger().error(f'Could not film to {self.movie}')
                self.movie = self.movie_running = self.movie_saving = False
            elif self.movie_saving and self.robot.movieIsReady():
                self.node.get_logger().info(f'Film saved to {self.movie}')
                self.movie_saving = False
        self.steps += 1
        if self.steps % self.score_every == 0:
            self.score(now - self.started, elapsed)
        self.keep_pace(now)

    def score(self, since_load, elapsed):
        pose = self.rover.getPose()  # a 4x4 matrix, row by row
        x, y = pose[3], pose[7]
        heading = math.atan2(pose[4], pose[0])
        clearance = 1.0
        for shape in self.course.shapes(elapsed):
            if distance_to_shape((x, y), shape) < clearance + 0.17:
                clearance = min(clearance, rover_clearance(x, y, heading, shape))
        self.closest = min(self.closest, clearance)
        if self.true_position and RoverDriver.latest_pose:
            self.publish_true_position(x, y, heading)
        if self.last_position is not None:
            self.driven += math.dist((x, y), self.last_position)
        self.last_position = (x, y)

        status = RunStatus()
        status.seed = self.course.seed
        status.load_number = self.loads
        status.time = since_load
        status.run_time = elapsed
        status.x, status.y, status.heading = x, y, heading
        status.distance_to_goal = math.dist((x, y), self.course.goal)
        status.distance_driven = self.driven
        status.clearance = clearance
        status.closest_approach = self.closest
        status.collided = self.closest < TOUCHING
        self.status_publisher.publish(status)

    def publish_true_position(self, x, y, heading):
        """Correct the rover's own position estimate, as perfect mapping would."""
        odom_x, odom_y, odom_heading = RoverDriver.latest_pose
        turn = heading - odom_heading
        cos, sin = math.cos(turn), math.sin(turn)
        transform = TransformStamped()
        transform.header.stamp = Time(seconds=self.robot.getTime() + 0.1).to_msg()
        transform.header.frame_id, transform.child_frame_id = 'map', 'odom'
        transform.transform.translation.x = x - odom_x * cos + odom_y * sin
        transform.transform.translation.y = y - odom_x * sin - odom_y * cos
        transform.transform.rotation.z = math.sin(turn / 2)
        transform.transform.rotation.w = math.cos(turn / 2)
        self.tf_broadcaster.sendTransform(transform)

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
