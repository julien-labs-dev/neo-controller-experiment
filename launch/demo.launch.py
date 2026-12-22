# SPDX-License-Identifier: MIT
"""Run the scenario and the controller in an isolated namespace."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from neo_description import robot_description


def state_publisher(context):
    model = LaunchConfiguration('model').perform(context)
    if model == 'axis09':  # Original numerical preset without a manufacturer URDF.
        return []
    xml = ParameterValue(robot_description(model), value_type=str)
    return [Node(package='robot_state_publisher', executable='robot_state_publisher',
                 namespace=LaunchConfiguration('namespace'),
                 parameters=[{'robot_description': xml}], output='screen')]


def generate_launch_description():
    name = LaunchConfiguration('model')
    namespace = LaunchConfiguration('namespace')
    period_ms = 10
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='panda',
                              choices=['panda', 'ur5e', 'iiwa14', 'axis09']),
        DeclareLaunchArgument('namespace', default_value='neo_demo'),
        DeclareLaunchArgument('start_delay', default_value='0.0'),
        DeclareLaunchArgument('moving', default_value='true'),
        DeclareLaunchArgument('start_paused', default_value='false'),
        OpaqueFunction(function=state_publisher),
        Node(package='neo_controller', executable='neo_scenario', namespace=namespace,
             parameters=[{'model': name, 'period_ms': period_ms,
                          'moving': LaunchConfiguration('moving'),
                          'start_paused': LaunchConfiguration('start_paused')}], output='screen'),
        TimerAction(period=LaunchConfiguration('start_delay'), actions=[
            Node(package='neo_controller', executable='neo_node', namespace=namespace,
                 parameters=[{'model': name, 'period_ms': period_ms}], output='screen'),
        ]),
    ])
