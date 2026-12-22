# SPDX-License-Identifier: MIT
"""Run the scenario and the controller in an isolated namespace."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    name = LaunchConfiguration('model')
    namespace = LaunchConfiguration('namespace')
    period_ms = 20 if os.name == 'nt' else 10
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='panda',
                              choices=['panda', 'ur5e', 'iiwa14', 'axis09']),
        DeclareLaunchArgument('namespace', default_value='neo_demo'),
        Node(package='neo_controller', executable='neo_node', namespace=namespace,
             parameters=[{'model': name, 'period_ms': period_ms}], output='screen'),
        Node(package='neo_controller', executable='neo_scenario', namespace=namespace,
             parameters=[{'model': name, 'period_ms': period_ms}], output='screen'),
    ])
