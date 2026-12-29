"""Drive around avoiding obstacles, without a goal."""

from launch import LaunchDescription
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    return LaunchDescription([
        SetParameter('use_sim_time', True),
        Node(package='rover_nav', executable='safety', output='screen'),
        Node(package='rover_nav', executable='wander', output='screen'),
    ])
