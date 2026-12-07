"""Publish sensor mounting transforms from the simulation configuration."""

from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('big_bertha_v2_sim_bringup'))
    sensors = yaml.safe_load((share / 'config' / 'simulation.yaml').read_text())['sensors']
    nodes = []
    for sensor in ('imu', 'lidar'):
        if not sensors.get(sensor, False):
            continue
        mount = sensors[sensor + '_mount']
        x, y, z = mount['position']
        w, qx, qy, qz = mount['orientation_wxyz']
        nodes.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=sensor + '_static_transform', output='screen',
            arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                       '--qx', str(qx), '--qy', str(qy), '--qz', str(qz), '--qw', str(w),
                       '--frame-id', mount['parent_link'], '--child-frame-id', sensor + '_link']))
    return LaunchDescription(nodes)
