import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('sensor_monitor'), 'config', 'params.yaml')

    return LaunchDescription([
        Node(
            package='sensor_monitor',
            executable='sensor_node',
            name='sensor_node',
            parameters=[config],
            output='screen',
        ),
        Node(
            package='sensor_monitor',
            executable='monitor_node',
            name='monitor_node',
            parameters=[config],
            output='screen',
        ),
        Node(
            package='sensor_monitor',
            executable='supervisor_node',
            name='supervisor_node',
            parameters=[config],
            output='screen',
        ),
    ])