from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackagePrefix


def generate_launch_description():
    prefix = LaunchConfiguration('topic_prefix')
    feet = ('front_right', 'front_left', 'rear_left', 'rear_right')
    return LaunchDescription([
        DeclareLaunchArgument('topic_prefix', default_value='/foot_contacts',
                              description='Namespace containing the four Bool topics'),
        # rqt owns its command-line parser; do not append Node ROS arguments.
        ExecuteProcess(
            cmd=[PathJoinSubstitution([
                FindPackagePrefix('rqt_plot'), 'lib', 'rqt_plot', 'rqt_plot']),
                '--empty',
                *[PathJoinSubstitution([prefix, foot, 'data']) for foot in feet]],
            output='screen'),
    ])
