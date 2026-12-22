# SPDX-License-Identifier: MIT
"""Panda with a ros2_control velocity controller and simulated joint interfaces."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from neo_description import robot_description


def generate_launch_description():
    share = Path(get_package_share_directory('neo_controller'))
    xml = ParameterValue(robot_description('panda', mock=True), value_type=str)
    config = str(share / 'config' / 'controllers.yaml')
    namespace = 'neo_mock'
    period_ms = 10
    states = [('joint_states', 'joint_state_broadcaster/joint_states')]

    def spawner(controller):
        return Node(package='controller_manager', executable='spawner', namespace=namespace,
                    arguments=[controller, '-c', '/neo_mock/controller_manager',
                               '--param-file', config, '--controller-manager-timeout', '30'],
                    output='screen')

    def after_activation(action, name, following):
        def on_exit(event, context):
            if context.is_shutdown:
                return []
            if event.returncode:
                return [EmitEvent(event=Shutdown(reason=f'{name} failed to activate'))]
            return following
        return RegisterEventHandler(OnProcessExit(target_action=action, on_exit=on_exit))

    # Avoid concurrent spawners contending for the controller manager lock.
    # Start streaming only after feedback and velocity control are both active.
    feedback = spawner('joint_state_broadcaster')
    velocity = spawner('velocity_controller')
    tracking = [
        Node(package='neo_controller', executable='neo_node', namespace=namespace,
             remappings=states, parameters=[{'period_ms': period_ms}], output='screen'),
        Node(package='neo_controller', executable='neo_scenario', namespace=namespace,
             parameters=[{'simulate_feedback': False, 'period_ms': period_ms,
                          'moving': LaunchConfiguration('moving'),
                          'start_paused': LaunchConfiguration('start_paused')}], output='screen'),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('start_delay', default_value='0.0'),
        DeclareLaunchArgument('moving', default_value='true'),
        DeclareLaunchArgument('start_paused', default_value='false'),
        after_activation(feedback, 'Joint state broadcaster', [velocity]),
        after_activation(velocity, 'Velocity controller', [
            TimerAction(period=LaunchConfiguration('start_delay'), actions=tracking)]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=namespace, parameters=[{'robot_description': xml}],
             remappings=states, output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             namespace=namespace, parameters=[config, {'update_rate': 1000 // period_ms}],
             output='screen'),
        feedback,
    ])
