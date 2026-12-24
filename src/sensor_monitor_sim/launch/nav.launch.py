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
    nav2_share = get_package_share_directory('nav2_bringup')
    nav_params = os.path.join(share, 'config', 'nav2_params.yaml')
    sim_params = os.path.join(share, 'config', 'sim_params.yaml')

   
    demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'safety_demo.launch.py')),
        launch_arguments={
            'headless': LaunchConfiguration('headless'),
            'raw_cmd_topic': 'cmd_vel',
            'heat_gain': LaunchConfiguration('heat_gain'),
        }.items(),
    )

    nav2_args = {
        'use_sim_time': 'true',
        'params_file': nav_params,
        'autostart': 'true',
        'use_composition': 'False',
    }

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'localization_launch.py')),
        launch_arguments={**nav2_args, 'map': LaunchConfiguration('map')}.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'navigation_launch.py')),
        launch_arguments=nav2_args.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(nav2_share, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    patrol = Node(
        package='sensor_monitor',
        executable='patrol_node',
        name='patrol_node',
        parameters=[sim_params, {'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('patrol')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('patrol', default_value='false'),
        DeclareLaunchArgument('heat_gain', default_value='2.4'),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'arena.yaml')),
        demo,
        localization,
        navigation,
        rviz,
        patrol,
    ])