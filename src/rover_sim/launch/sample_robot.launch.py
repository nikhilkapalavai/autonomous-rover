"""Start Webots' TurtleBot3 Burger and connect it to ROS 2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from webots_ros2_driver import utils
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher

# On WSL, webots_ros2 2025.0.0 takes the Windows address from /etc/resolv.conf.
# Newer WSL versions put a DNS proxy address there, so the robot never connects.
# The default network route has the right address.
if utils.is_wsl():
    utils.get_wsl_ip_address = utils.get_host_ip


def generate_launch_description():
    world = os.path.join(
        get_package_share_directory('webots_ros2_turtlebot'),
        'worlds', 'turtlebot3_burger_example.wbt')
    description = os.path.join(
        get_package_share_directory('rover_sim'), 'resource', 'sample_robot.urdf')

    webots = WebotsLauncher(world=world, mode=LaunchConfiguration('mode'), ros2_supervisor=True)
    robot = WebotsController(
        robot_name='TurtleBot3Burger',
        parameters=[{'robot_description': description, 'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='realtime'),
        webots,
        webots._supervisor,
        robot,
        RegisterEventHandler(
            OnProcessExit(target_action=webots, on_exit=[EmitEvent(event=Shutdown())])),
    ])
