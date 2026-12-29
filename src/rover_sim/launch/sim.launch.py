"""Start Webots with the rover in a random room.

    ros2 launch rover_sim sim.launch.py seed:=1000

seed      which room to build; the same number always gives the same room
max_pace  run up to this many times faster than real time (1 = real time)
port      change this to run several simulators at once
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from webots_ros2_driver import utils
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher

from rover_sim.course import make_course
from rover_sim.world import world_file

# On WSL, webots_ros2 2025.0.0 takes the Windows address from /etc/resolv.conf.
# Newer WSL versions put a DNS proxy address there, so the robot never connects.
# The default network route has the right address.
if utils.is_wsl():
    utils.get_wsl_ip_address = utils.get_host_ip


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    seed, max_pace, port = int(value('seed')), float(value('max_pace')), value('port')
    folder = tempfile.mkdtemp(prefix='rover_')
    world_path = os.path.join(folder, 'room.wbt')
    with open(world_path, 'w') as file:
        file.write(world_file(make_course(seed)))
    referee_path = os.path.join(folder, 'referee.urdf')
    with open(referee_path, 'w') as file:
        file.write(f'<?xml version="1.0"?><robot name="referee"><webots>'
                   f'<plugin type="rover_sim.referee.Referee"><seed>{seed}</seed>'
                   f'<maxPace>{max_pace}</maxPace></plugin></webots></robot>')
    rover_path = os.path.join(get_package_share_directory('rover_sim'), 'resource', 'rover.urdf')

    webots = WebotsLauncher(world=world_path, port=port,
                            mode='realtime' if max_pace == 1 else 'fast')
    controllers = [
        WebotsController(robot_name=name, port=port, parameters=[{'robot_description': path}])
        for name, path in (('rover', rover_path), ('referee', referee_path))
    ]
    stop_together = RegisterEventHandler(
        OnProcessExit(target_action=webots, on_exit=[EmitEvent(event=Shutdown())]))
    return [webots, *controllers, stop_together]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('seed', default_value='1000'),
        DeclareLaunchArgument('max_pace', default_value='1'),
        DeclareLaunchArgument('port', default_value='1234'),
        OpaqueFunction(function=start),
    ])
