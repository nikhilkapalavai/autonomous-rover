"""Loads courses, sends goals and collects the referee's scores."""

import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from rover_interfaces.msg import RunStatus
from rover_interfaces.srv import LoadCourse
from rover_nav.navigator_node import pose_of, to_outer, to_rover
from slam_toolbox.srv import Reset
from std_msgs.msg import Empty, Header
from tf2_ros import Buffer, TransformException, TransformListener

GOAL_RADIUS = 0.20
TIME_LIMIT = 120.0


class SimulatorStopped(RuntimeError):
    pass


class CourseRunner(Node):
    def __init__(self, controller, mapping=True):
        super().__init__('course_runner', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.controller = controller
        self.mapping = mapping
        self.status = None
        self.create_subscription(RunStatus, 'run_status', self.on_status, 10)
        self.goal_publisher = self.create_publisher(PoseStamped, 'goal_pose', 1)
        self.cancel_publisher = self.create_publisher(Header, 'cancel_goal', 1)
        self.forget_publisher = self.create_publisher(Empty, 'forget_movers', 1)
        self.start_publisher = self.create_publisher(Empty, 'start_course', 1)
        self.load_client = self.create_client(LoadCourse, 'load_course')
        self.reset_client = self.create_client(Reset, 'slam_toolbox/reset')
        costmaps = ['global_costmap'] + (['local_costmap'] if controller == 'nav2' else [])
        self.clear_clients = [
            self.create_client(ClearEntireCostmap, f'{name}/clear_entirely_{name}')
            for name in costmaps]
        self.navigate = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.nav2_handle = None
        self.nav2_done = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.map_offset = None

    def on_status(self, status):
        self.status = status

    # --- waiting ---

    def next_status(self):
        self.status = None
        for _ in range(3000):
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.status is not None:
                return self.status
        raise SimulatorStopped('No data from the simulator for a minute')

    def wait(self, seconds):
        """Wait for simulated seconds."""
        until = self.next_status().time + seconds
        while self.next_status().time < until:
            pass

    def call(self, client, request, timeout=90.0):
        if not client.wait_for_service(timeout):
            raise SimulatorStopped(f'{client.srv_name} is not available')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if future.result() is None:
            raise SimulatorStopped(f'{client.srv_name} did not answer')
        return future.result()

    def wait_until_ready(self):
        """Nav2 takes a while to start and turns goals away until it has."""
        if self.controller != 'nav2':
            return
        client = self.create_client(GetState, 'bt_navigator/get_state')
        while self.call(client, GetState.Request()).current_state.label != 'active':
            self.wait(0.5)

    # --- running a course ---

    def load(self, seed, kind='normal'):
        """Start a course with an empty map. Returns the course details."""
        loads = self.next_status().load_number
        course = self.call(self.load_client, LoadCourse.Request(seed=seed, kind=kind))
        while self.next_status().load_number == loads:
            pass
        self.forget_publisher.publish(Empty())  # start every course the same way
        self.wait(0.5)
        if self.mapping:
            self.call(self.reset_client, Reset.Request())
        for client in self.clear_clients:
            self.call(client, ClearEntireCostmap.Request())
        self.wait(1.5)
        self.map_offset = self.find_map_offset()
        return course

    def start(self):
        """Set the obstacles moving. Until now they have been standing still."""
        self.start_publisher.publish(Empty())
        while self.next_status().run_time == 0:
            pass

    def pose_on_map(self):
        for _ in range(500):
            try:
                return pose_of(self.tf_buffer.lookup_transform('map', 'base_link', Time()))
            except TransformException:
                rclpy.spin_once(self, timeout_sec=0.02)
        raise SimulatorStopped('The rover has no position on the map')

    def find_map_offset(self):
        """The rover's true pose and map pose at the start, to convert goals.

        A map made by the rover starts wherever the rover was, so the referee's
        coordinates have to be converted. This is only used for the goal.
        """
        status = self.next_status()
        return (status.x, status.y, status.heading), self.pose_on_map()

    def to_map(self, x, y):
        true_pose, map_pose = self.map_offset
        return tuple(to_outer(to_rover([(x, y)], true_pose), map_pose)[0])

    def map_error(self):
        """How far off the rover's idea of its position is."""
        status = self.next_status()
        return math.dist(self.to_map(status.x, status.y), self.pose_on_map()[:2])

    def send_goal(self, x, y):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = (float(v) for v in self.to_map(x, y))
        goal.pose.orientation.w = 1.0
        if self.controller == 'custom':
            self.goal_publisher.publish(goal)
            return
        if not self.navigate.wait_for_server(30.0):
            raise SimulatorStopped('Nav2 is not available')
        self.nav2_done = False
        self.nav2_handle = None

        def on_accepted(future):
            self.nav2_handle = future.result()
            if self.nav2_handle.accepted:
                self.nav2_handle.get_result_async().add_done_callback(on_done)
            else:
                self.nav2_done = True

        def on_done(_):
            self.nav2_done = True

        self.navigate.send_goal_async(NavigateToPose.Goal(pose=goal)).add_done_callback(on_accepted)

    def cancel(self):
        if self.controller == 'custom':
            self.cancel_publisher.publish(Header(stamp=self.get_clock().now().to_msg()))
        elif self.nav2_handle is not None and not self.nav2_done:
            self.nav2_handle.cancel_goal_async()

    def drive_to(self, x, y, time_limit=TIME_LIMIT):
        """Drive to a point and return what happened."""
        if self.next_status().run_time == 0:
            self.start()
        first = self.next_status()
        self.send_goal(x, y)
        trail, last_kept, retries, retry_at = [], -math.inf, 0, None
        while True:
            status = self.next_status()
            elapsed = status.time - first.time
            if elapsed - last_kept >= 0.25:
                trail.append((round(status.x, 3), round(status.y, 3)))
                last_kept = elapsed
            if status.collided:
                result = 'collision'
            elif math.dist((status.x, status.y), (x, y)) <= GOAL_RADIUS:
                result = 'success'
            elif elapsed > time_limit:
                result = 'timeout'
            else:
                # Nav2 gives up after repeated failures. The custom code keeps
                # trying until time runs out, so Nav2 is asked again too.
                if self.controller == 'nav2' and self.nav2_done:
                    if retry_at is None:
                        retry_at = elapsed + 1.0
                    elif elapsed >= retry_at:
                        retries, retry_at = retries + 1, None
                        self.send_goal(x, y)
                continue
            break
        error = self.map_error()
        self.cancel()
        return {
            'result': result,
            'time': round(elapsed, 2),
            'distance': round(status.distance_driven - first.distance_driven, 3),
            'closest': round(status.closest_approach, 4),
            'map_error': round(float(error), 4),
            'retries': retries,
            'trail': trail,
        }


def free_points(course, count, rng, gap=0.4, apart=2.0):
    """Random open spots in a room, each some distance from the one before."""
    from rover_sim.course import Grid
    grid = Grid(course.width, course.depth, [*course.boxes, *course.circles])
    spots = [tuple(grid.centres[tuple(cell)]) for cell in np.argwhere(grid.gap >= gap)]
    points, last = [], course.start[:2]
    while len(points) < count:
        spot = spots[rng.integers(len(spots))]
        if math.dist(spot, last) >= apart and grid.route(last, spot, 0.2):
            points.append(tuple(float(v) for v in spot))
            last = spot
    return points
