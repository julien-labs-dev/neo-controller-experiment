# SPDX-License-Identifier: MIT
"""Run the installed launch file and verify end-to-end closed-loop tracking."""

import math
import os
from pathlib import Path
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from visualization_msgs.msg import MarkerArray

STACK = os.environ.get('NEO_TEST_STACK', 'demo')


def generate_test_description():
    path = Path(get_package_share_directory('neo_controller')) / 'launch' / f'{STACK}.launch.py'
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path))),
        launch_testing.actions.ReadyToTest(),
    ])


class TestDemo(unittest.TestCase):
    def test_convergence(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('test_demo', namespace='neo_' + STACK)
        self.addCleanup(node.destroy_node)
        self.errors = []
        self.orientation_errors = []
        self.gaps = []
        self.speeds = []
        self.positions = []
        self.markers = 0
        self.last_status = 'no diagnostics'
        topic = 'joint_state_broadcaster/joint_states' if STACK == 'mock' else 'joint_states'
        node.create_subscription(DiagnosticArray, 'diagnostics', self.on_report, 10)
        node.create_subscription(JointState, topic, self.on_state, qos_profile_sensor_data)
        node.create_subscription(Float64MultiArray, 'velocity_controller/commands',
                                 self.on_command, 1)
        node.create_subscription(MarkerArray, 'markers', self.on_markers, 1)

        deadline = time.monotonic() + 40
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if (len(self.errors) > 10 and self.errors[-1] < 0.002
                    and self.orientation_errors[-1] < 0.01 and self.markers
                    and self.positions and self.speeds):
                break
        print(f'{STACK} reports={len(self.errors)} commands={len(self.speeds)} '
              f'joint_states={len(self.positions)} markers={self.markers} '
              f'status={self.last_status} final errors={self.errors[-2:]} '
              f'angle={self.orientation_errors[-1:]}')
        self.assertGreater(len(self.errors), 10)
        self.assertGreater(max(self.errors), 0.02)
        self.assertLess(self.errors[-1], 0.002)
        self.assertLess(self.orientation_errors[-1], 0.01)
        self.assertGreater(min(self.gaps), 0.004)
        self.assertGreater(max(self.speeds), 0.1)
        self.assertLessEqual(max(self.speeds), 2.610001)
        self.assertGreater(max(self.positions) - min(self.positions), 0.05)
        self.assertGreater(self.markers, 10)

    def on_report(self, msg):
        status = msg.status[0]
        self.last_status = status.message
        if status.message == 'tracking':
            metrics = {kv.key: float(kv.value) for kv in status.values}
            self.errors.append(metrics['position_error_m'])
            self.orientation_errors.append(metrics['orientation_error_rad'])
            self.gaps.append(metrics['gap_m'])
            self.assertLess(metrics['kkt_residual'], 1e-5)
            self.assertTrue(all(math.isfinite(x) for x in metrics.values()))

    def on_command(self, msg):
        self.assertEqual(len(msg.data), 7)
        self.assertTrue(all(math.isfinite(x) for x in msg.data))
        for value, limit in zip(msg.data, [2.175] * 4 + [2.61] * 3):
            self.assertLessEqual(abs(value), limit + 1e-8)
        self.speeds.append(max(abs(value) for value in msg.data))

    def on_state(self, msg):
        self.positions.append(msg.position[msg.name.index('joint_1')])

    def on_markers(self, msg):
        self.assertTrue(all(m.header.frame_id == 'base_link' for m in msg.markers))
        self.markers = len(msg.markers)
