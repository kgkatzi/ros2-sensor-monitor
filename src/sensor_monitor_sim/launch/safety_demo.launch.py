import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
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


    thermal_params = [params, use_sim_time, heat_gain, {'autostart': True}]
    supervisor_remap = [('cmd_vel_raw', LaunchConfiguration('raw_cmd_topic'))]

    composed = IfCondition(LaunchConfiguration('compose'))
    separate = UnlessCondition(LaunchConfiguration('compose'))


    separate_nodes = [
        Node(
            package='sensor_monitor', executable='thermal_node', name='thermal_node',
            parameters=thermal_params, condition=separate, output='screen'),
        Node(
            package='sensor_monitor', executable='monitor_node', name='monitor_node',
            parameters=[params, use_sim_time], condition=separate, output='screen'),
        Node(
            package='sensor_monitor', executable='supervisor_node', name='supervisor_node',
            parameters=[params, use_sim_time], remappings=supervisor_remap,
            condition=separate, output='screen'),
    ]


    container = ComposableNodeContainer(
        name='safety_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='sensor_monitor', plugin='sensor_monitor::ThermalNode',
                name='thermal_node', parameters=thermal_params),
            ComposableNode(
                package='sensor_monitor', plugin='sensor_monitor::MonitorNode',
                name='monitor_node', parameters=[params, use_sim_time]),
            ComposableNode(
                package='sensor_monitor', plugin='sensor_monitor::SupervisorNode',
                name='supervisor_node', parameters=[params, use_sim_time],
                remappings=supervisor_remap),
        ],
        condition=composed,
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'raw_cmd_topic', default_value='cmd_vel_raw',
            description='topic από το οποίο ο supervisor διαβάζει εντολές (nav: cmd_vel)'),
        DeclareLaunchArgument('heat_gain', default_value='2.4'),
        DeclareLaunchArgument(
            'compose', default_value='false',
            description='true: τρέχει thermal/monitor/supervisor σε έναν container'),
        simulation,
        *separate_nodes,
        container,
    ])