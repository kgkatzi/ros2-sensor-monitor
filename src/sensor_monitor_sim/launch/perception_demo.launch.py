import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('sensor_monitor_sim')
    params = os.path.join(share, 'config', 'sim_params.yaml')
    use_sim_time = {'use_sim_time': True}


    demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'safety_demo.launch.py')),
        launch_arguments={
            'headless': LaunchConfiguration('headless'),
            'heat_gain': LaunchConfiguration('heat_gain'),
        }.items(),
    )

    vision = Node(
        package='sensor_monitor_perception',
        executable='vision_node',
        name='vision_node',
        parameters=[params, use_sim_time],
        output='screen',
    )

    servo = Node(
        package='sensor_monitor_perception',
        executable='visual_servo_node',
        name='visual_servo_node',
        parameters=[params, use_sim_time],
        condition=IfCondition(LaunchConfiguration('servo')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('heat_gain', default_value='2.4'),
        DeclareLaunchArgument('servo', default_value='true',
                              description='false: μόνο ανίχνευση, χωρίς κίνηση'),
        demo,
        vision,
        servo,
    ])