import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('sensor_monitor_sim')
    params = os.path.join(share, 'config', 'sim_params.yaml')
    use_sim_time = {'use_sim_time': True}

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'robot_sim.launch.py')),
        launch_arguments={'headless': LaunchConfiguration('headless')}.items(),
    )

    heat_gain = {'heat_gain': ParameterValue(LaunchConfiguration('heat_gain'), value_type=float)}

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'raw_cmd_topic', default_value='cmd_vel_raw',
            description='Topic from which the supervisor receives velocity commands (Nav2: cmd_vel)'),
        DeclareLaunchArgument('heat_gain', default_value='2.4'),
        simulation,
        Node(
            package='sensor_monitor',
            executable='thermal_node',
            name='thermal_node',
            parameters=[params, use_sim_time, heat_gain],
            output='screen',
        ),
        Node(
            package='sensor_monitor',
            executable='monitor_node',
            name='monitor_node',
            parameters=[params, use_sim_time],
            output='screen',
        ),
        Node(
            package='sensor_monitor',
            executable='supervisor_node',
            name='supervisor_node',
            parameters=[params, use_sim_time],
            remappings=[('cmd_vel_raw', LaunchConfiguration('raw_cmd_topic'))],
            output='screen',
        ),
    ])