"""Start the v2 policy controller."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('big_bertha_v2_policy_controller'))
    return LaunchDescription([
        Node(
            package='big_bertha_v2_policy_controller',
            executable='policy_controller_node',
            name='big_bertha_v2_policy_controller',
            output='screen',
            parameters=[str(share / 'config' / 'policy.yaml')],
        ),
    ])
