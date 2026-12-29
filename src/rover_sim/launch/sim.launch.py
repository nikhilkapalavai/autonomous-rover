"""Start Webots with the rover in a random room.

    ros2 launch rover_sim sim.launch.py seed:=1000

seed      which room to build; the same number always gives the same room
kind      normal, busy (more moving obstacles) or follow (a person to follow)
max_pace  run up to this many times faster than real time (1 = real time)
port      change this to run several simulators at once
true_position  true = also publish the rover's exact position on the map, for
               testing avoidance separately from mapping
movie     file to film into, started and stopped with /record_movie (window only)
window    true = watch it in Webots; false = run hidden, which is much faster
"""

import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from webots_ros2_driver import utils, webots_launcher
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher

from rover_sim.course import make_course
from rover_sim.world import world_file

LINUX_WEBOTS = '/usr/local/webots'


def choose_webots(window):
    """Pick which copy of Webots to use when running on WSL.

    With a window, use the Windows copy, reached over the network. Without one,
    use the Linux copy, which is faster because nothing crosses the network.
    """
    if not window:
        os.environ['WEBOTS_HOME'] = LINUX_WEBOTS
        if 'ROVER_VIRTUAL_SCREEN' in os.environ:
            os.environ['DISPLAY'] = os.environ['ROVER_VIRTUAL_SCREEN']
        else:
            os.environ['WEBOTS_OFFSCREEN'] = '1'  # start a virtual screen
        utils.is_wsl = webots_launcher.is_wsl = lambda: False
    elif utils.is_wsl():
        # webots_ros2 2025.0.0 takes the Windows address from /etc/resolv.conf.
        # Newer WSL versions put a DNS proxy address there, so the robot never
        # connects. The default network route has the right address.
        utils.get_wsl_ip_address = utils.get_host_ip


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    seed, max_pace, port = int(value('seed')), float(value('max_pace')), value('port')
    window = value('window').lower() == 'true'
    choose_webots(window)
    folder = tempfile.mkdtemp(prefix='rover_')
    world_path = os.path.join(folder, 'room.wbt')
    with open(world_path, 'w') as file:
        file.write(world_file(make_course(seed, value('kind')), angled=bool(value('movie'))))
    # An empty setting would crash the bridge, so leave it out if there is none.
    movie = f'<movie>{value("movie")}</movie>' if value('movie') else ''
    plugins_path = os.path.join(folder, 'plugins.urdf')
    with open(plugins_path, 'w') as file:
        file.write(f'<?xml version="1.0"?><robot name="rover"><webots>'
                   f'<plugin type="rover_sim.rover_driver.RoverDriver"/>'
                   f'<plugin type="rover_sim.referee.Referee"><seed>{seed}</seed>'
                   f'<kind>{value("kind")}</kind>'
                   f'<maxPace>{max_pace}</maxPace>'
                   f'{movie}'
                   f'<truePosition>{value("true_position").lower()}</truePosition></plugin></webots></robot>')

    webots = WebotsLauncher(world=world_path, port=port, gui=window,
                            mode='realtime' if max_pace == 1 else 'fast')
    plugins = WebotsController(robot_name='rover', port=port,
                               parameters=[{'robot_description': plugins_path}])
    stop_together = RegisterEventHandler(
        OnProcessExit(target_action=webots, on_exit=[EmitEvent(event=Shutdown())]))
    return [webots, plugins, stop_together]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('seed', default_value='1000'),
        DeclareLaunchArgument('kind', default_value='normal'),
        DeclareLaunchArgument('max_pace', default_value='1'),
        DeclareLaunchArgument('port', default_value='1234'),
        DeclareLaunchArgument('window', default_value='true'),
        DeclareLaunchArgument('movie', default_value=''),
        DeclareLaunchArgument('true_position', default_value='false'),
        OpaqueFunction(function=start),
    ])
