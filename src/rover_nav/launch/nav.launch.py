"""Start mapping, route planning, avoidance and the safety stop.

    ros2 launch rover_nav nav.launch.py controller:=custom

mapping     true = build a map and find the rover on it; false = the simulator
            supplies the position (start it with true_position:=true)
controller  custom = this project's avoidance code, nav2 = Nav2's MPPI controller
decision_log  file to record every decision in, for working out what went wrong
Everything else, including the route planner and the safety stop, is shared.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    config = os.path.join(get_package_share_directory('rover_nav'), 'config', 'navigation.yaml')
    raw = [('cmd_vel', 'cmd_vel_raw')]
    controller = LaunchConfiguration('controller')
    custom = IfCondition(PythonExpression(["'", controller, "' == 'custom'"]))
    nav2 = IfCondition(PythonExpression(["'", controller, "' == 'nav2'"]))

    def nav2_node(package, executable, condition=None, **options):
        return Node(package=package, executable=executable, name=executable, output='screen',
                    parameters=[config], condition=condition, **options)

    def manager(name, nodes, condition):
        return Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name=name,
                    output='screen', condition=condition,
                    parameters=[{'autostart': True, 'node_names': nodes, 'bond_timeout': 20.0}])

    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='custom'),
        DeclareLaunchArgument('mapping', default_value='true'),
        DeclareLaunchArgument('decision_log', default_value=''),
        SetParameter('use_sim_time', True),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
            launch_arguments={'slam_params_file': config, 'use_sim_time': 'true'}.items(),
            condition=IfCondition(LaunchConfiguration('mapping'))),
        Node(package='rover_nav', executable='safety', output='screen'),
        nav2_node('nav2_planner', 'planner_server'),

        Node(package='rover_nav', executable='navigator', output='screen', condition=custom,
             parameters=[{'decision_log': LaunchConfiguration('decision_log')}]),
        manager('lifecycle_manager', ['planner_server'], custom),

        nav2_node('nav2_controller', 'controller_server', nav2, remappings=raw),
        nav2_node('nav2_behaviors', 'behavior_server', nav2, remappings=raw),
        nav2_node('nav2_bt_navigator', 'bt_navigator', nav2),
        manager('lifecycle_manager',
                ['planner_server', 'controller_server', 'behavior_server', 'bt_navigator'], nav2),
    ])
