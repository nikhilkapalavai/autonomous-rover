"""Messages on different topics can arrive in any order. These check that it doesn't matter.

They need ROS, so they are skipped where it isn't installed.
"""

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('nav2_msgs')

from builtin_interfaces.msg import Time  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from rover_nav.mission_node import MissionNode  # noqa: E402
from rover_nav.navigator_node import NavigatorNode  # noqa: E402
from std_msgs.msg import Bool, Header, String  # noqa: E402


@pytest.fixture(autouse=True)
def ros(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '99')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    rclpy.init()
    yield
    rclpy.shutdown()


def goal_at(second, x=1.0, y=2.0):
    goal = PoseStamped()
    goal.header.stamp = Time(sec=second)
    goal.pose.position.x, goal.pose.position.y = x, y
    return goal


def test_a_late_cancel_does_not_wipe_out_a_newer_goal():
    node = NavigatorNode()
    node.on_goal(goal_at(11))
    node.on_cancel(Header(stamp=Time(sec=10)))
    assert node.goal is not None


def test_a_newer_cancel_stops_the_drive():
    node = NavigatorNode()
    node.on_goal(goal_at(11))
    node.on_cancel(Header(stamp=Time(sec=12)))
    assert node.goal is None


def test_a_late_cancel_does_not_stop_following():
    node = NavigatorNode()
    before = node.get_clock().now().to_msg()
    node.on_follow(Bool(data=True))
    node.on_cancel(Header(stamp=before))
    assert node.follower is not None
    node.on_cancel(Header(stamp=node.get_clock().now().to_msg()))
    assert node.follower is None


def test_a_late_stop_following_does_not_wipe_out_a_goal():
    node = NavigatorNode()
    node.on_goal(goal_at(11))
    node.on_follow(Bool(data=False))
    assert node.goal is not None


def test_news_of_the_last_arrival_is_not_taken_for_this_one():
    node = MissionNode()
    here = [0.0, 0.0, 0.0]
    node.position = lambda: tuple(here)
    node.drive_to((1.5, 0.0))
    node.on_nav_state(String(data='arrived'))
    assert not node.arrived
    here[0] = 1.45
    node.on_nav_state(String(data='arrived'))
    assert node.arrived
