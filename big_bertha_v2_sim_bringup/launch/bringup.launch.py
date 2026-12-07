"""Start the v2 Isaac simulation and sensor frames."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
    OpaqueFunction, RegisterEventHandler, Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _start_isaac(context):
    """Construct the command after resolving launch arguments."""
    share = Path(get_package_share_directory('big_bertha_v2_sim_bringup'))
    runner = share / 'big_bertha_v2_sim_bringup' / 'simulation' / 'runner.py'
    headless = LaunchConfiguration('headless').perform(context).lower()
    bridge = LaunchConfiguration('ros_bridge').perform(context).lower()
    if headless not in ('true', 'false') or bridge not in ('true', 'false'):
        raise ValueError('headless and ros_bridge must be true or false')
    command = [
        LaunchConfiguration('isaac_python'), str(runner),
        '--package-dir', str(share), '--device', LaunchConfiguration('device'),
        '--headless' if headless == 'true' else '--gui',
    ]
    if bridge == 'true':
        command.append('--ros-bridge')
    if LaunchConfiguration('diagnostics').perform(context).lower() == 'true':
        command.append('--diagnostics')
    process = ExecuteProcess(cmd=command, name='isaac_sim', output='screen')
    # Closing Isaac also ends the ROS bringup instead of leaving a stale node.
    return [RegisterEventHandler(OnProcessExit(
        target_action=process, on_exit=[Shutdown(reason='Isaac simulation exited')])), process]


def generate_launch_description():
    sim_share = Path(get_package_share_directory('big_bertha_v2_sim_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Isaac without a GUI'),
        DeclareLaunchArgument('ros_bridge', default_value='true',
                              description='Enable Isaac ROS 2 bridge'),
        DeclareLaunchArgument('diagnostics', default_value='false',
                              description='Log simulation joint command tracking'),
        DeclareLaunchArgument('device', default_value='cuda:0',
                              description='Isaac Lab physics device (training used cuda:0)'),
        DeclareLaunchArgument('isaac_python', default_value='/home/jayesh/env_isaaclab/bin/python',
                              description='Python interpreter from the Isaac Lab environment'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sim_share / 'launch' / 'sensor_frames.launch.py'))),
        OpaqueFunction(function=_start_isaac),
    ])
