# SPDX-License-Identifier: MIT
"""Run the installed launch file and verify end-to-end closed-loop tracking."""

import math
import os
from pathlib import Path
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray

STACK = os.environ.get('NEO_TEST_STACK', 'demo')
MODEL = os.environ.get('NEO_TEST_MODEL', 'panda')
MOVING = os.environ.get('NEO_TEST_MOVING') == '1'
LIMITS = {'panda': [2.175] * 4 + [2.61] * 3, 'ur5e': [math.pi] * 6,
          'iiwa14': [math.radians(v) for v in (85, 85, 100, 75, 130, 135, 135)]}


def generate_test_description():
    path = Path(get_package_share_directory('neo_controller')) / 'launch' / f'{STACK}.launch.py'
    args = {'start_paused': 'true', 'moving': str(MOVING).lower()}
    if STACK == 'demo':
        args['model'] = MODEL
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), launch_arguments=args.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestDemo(unittest.TestCase):
    def test_tracking(self):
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
        self.goal = None
        self.active = 0
        self.goal_y = []
        self.paths = []
        frames = Buffer()
        listener = TransformListener(frames, node)
        self.addCleanup(listener.unregister)
        node.create_subscription(PoseStamped, 'target_pose', self.on_goal, 1)
        node.create_subscription(MarkerArray, 'paths', lambda msg: self.paths.extend(msg.markers),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.last_status = 'no diagnostics'
        topic = 'joint_state_broadcaster/joint_states' if STACK == 'mock' else 'joint_states'
        node.create_subscription(DiagnosticArray, 'diagnostics', self.on_report, 10)
        node.create_subscription(JointState, topic, self.on_state, qos_profile_sensor_data)
        node.create_subscription(Float64MultiArray, 'velocity_controller/commands',
                                 self.on_command, 1)
        node.create_subscription(MarkerArray, 'markers', self.on_markers, 1)
        start = node.create_publisher(Empty, 'start', 1)

        deadline = time.monotonic() + 40
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            # DDS discovery can take longer than the entire reach on a CI runner.
            if (not self.goal and self.positions and self.speeds
                    and self.last_status != 'no diagnostics' and start.get_subscription_count()):
                start.publish(Empty())
            if MOVING:
                if len(self.goal_y) >= 1000 and self.paths and self.active:
                    break
            elif (len(self.errors) > 10 and self.errors[-1] < 0.002
                    and self.orientation_errors[-1] < 0.01 and self.markers
                    and self.positions and self.speeds and self.goal
                    and self.tip_reached(frames)):
                break
        print(f'{STACK} reports={len(self.errors)} commands={len(self.speeds)} '
              f'joint_states={len(self.positions)} markers={self.markers} '
              f'status={self.last_status} final errors={self.errors[-2:]} '
              f'angle={self.orientation_errors[-1:]}')
        self.assertGreater(len(self.errors), 10)
        self.assertGreater(max(self.errors), 0.02)
        if MOVING:
            self.assertGreaterEqual(len(self.goal_y), 1000)
            self.assertGreater(max(self.goal_y) - min(self.goal_y), 0.5)
            self.assertGreater(self.active, 5)
            self.assertLess(min(self.errors), 0.1)
            self.assertEqual(len(self.paths), 5)
            self.assertEqual(len({(p.ns, p.id) for p in self.paths}), 5)
            self.assertEqual([p.ns for p in self.paths].count('Target'), 1)
            for path in self.paths:
                self.assertEqual(path.type, path.LINE_STRIP)
                self.assertGreater(len(path.points), 100)
                self.assertEqual(path.header.frame_id, 'base_link')
                first, last = path.points[0], path.points[-1]
                self.assertLess(math.dist((first.x, first.y, first.z),
                                          (last.x, last.y, last.z)), 1e-8)
                for axis in 'xyz':
                    values = [getattr(p, axis) for p in path.points]
                    if max(values) - min(values) > 0.15:
                        break
                else:
                    self.fail(f'No visible motion on {path.ns} {path.id}')
        else:
            self.assertLess(self.errors[-1], 0.002)
            self.assertLess(self.orientation_errors[-1], 0.01)
            self.assertTrue(self.tip_reached(frames), f'{MODEL}: URDF tip does not match NEO target')
        self.assertGreater(min(self.gaps), 0.004)
        self.assertGreater(max(self.speeds), 0.1)
        self.assertGreater(max(self.positions) - min(self.positions), 0.05)
        self.assertGreater(self.markers, 10)

    def tip_reached(self, frames):
        # TF is calculated independently by robot_state_publisher from the installed URDF.
        now = rclpy.time.Time()
        if not self.goal or not frames.can_transform('base_link', 'neo_tip', now):
            return False
        tip = frames.lookup_transform('base_link', 'neo_tip', now).transform
        distance = math.sqrt(sum((getattr(self.goal.position, c) - getattr(tip.translation, c))**2
                                 for c in 'xyz'))
        dot = sum(getattr(self.goal.orientation, c) * getattr(tip.rotation, c) for c in 'xyzw')
        return distance < 0.002 and abs(dot) > math.cos(0.01 / 2)

    def on_goal(self, msg):
        self.goal = msg.pose
        self.goal_y.append(msg.pose.position.y)

    def on_report(self, msg):
        status = msg.status[0]
        self.last_status = status.message
        if status.message == 'tracking':
            metrics = {kv.key: float(kv.value) for kv in status.values}
            self.errors.append(metrics['position_error_m'])
            self.orientation_errors.append(metrics['orientation_error_rad'])
            self.gaps.append(metrics['gap_m'])
            self.active += metrics['active_obstacle_rows'] > 0
            self.assertLess(metrics['kkt_residual'], 1e-5)
            self.assertTrue(all(math.isfinite(x) for x in metrics.values()))

    def on_command(self, msg):
        self.assertEqual(len(msg.data), len(LIMITS[MODEL]))
        self.assertTrue(all(math.isfinite(x) for x in msg.data))
        for value, limit in zip(msg.data, LIMITS[MODEL]):
            self.assertLessEqual(abs(value), limit + 1e-8)
        self.speeds.append(max(abs(value) for value in msg.data))

    def on_state(self, msg):
        self.positions.append(msg.position[msg.name.index('joint_1')])

    def on_markers(self, msg):
        self.assertTrue(all(m.header.frame_id == 'base_link' for m in msg.markers))
        self.assertEqual({m.ns for m in msg.markers}, {'Scene', 'Capsules'})
        self.markers = len(msg.markers)
