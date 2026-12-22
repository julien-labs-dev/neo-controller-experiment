# SPDX-License-Identifier: MIT
"""Exercise the actual DDS boundary, including faults and recovery."""

import math
import time
import unittest

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
from neo_controller.msg import MovingSphere, Scene
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


def generate_test_description():
    controller = Node(package='neo_controller', executable='neo_node',
                      namespace='neo_test', output='screen')
    return LaunchDescription([controller, launch_testing.actions.ReadyToTest()])


class TestFeedback(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node('observer', namespace='neo_test')
        self.addCleanup(rclpy.shutdown)
        self.addCleanup(self.node.destroy_node)
        self.joints = self.node.create_publisher(JointState, 'joint_states', 1)
        self.goals = self.node.create_publisher(PoseStamped, 'target_pose', 1)
        self.scenes = self.node.create_publisher(Scene, 'obstacles', 1)
        self.node.create_subscription(Float64MultiArray, 'velocity_controller/commands',
                                      self.on_command, 1)
        self.node.create_subscription(DiagnosticArray, 'diagnostics', self.on_report, 5)
        self.home = [math.radians(x) for x in (0, -35, 0, -125, 0, 100, 45)]
        self.last = []
        self.reason = ''
        self.saved_stamp = None

    def on_command(self, cmd):
        self.last = list(cmd.data)

    def on_report(self, report):
        self.reason = report.status[0].message

    def send(self, fault):
        stamp = self.node.get_clock().now().to_msg()
        state = JointState()
        state.header.stamp = stamp
        state.name = [f'joint_{i}' for i in range(1, 8)]
        state.position = self.home
        if fault == 'reverse':
            state.name = state.name[::-1]
            state.position = state.position[::-1]
        if fault == 'duplicate':
            state.name[0] = state.name[1]
        if fault == 'short':
            state.position = self.home[:-1]
        if fault == 'nan':
            state.position[2] = math.nan
        if fault == 'old':
            state.header.stamp = self.saved_stamp
        if fault == 'future':
            state.header.stamp = self.node.get_clock().now().to_msg()
            state.header.stamp.sec += 2
        if fault != 'drop':
            self.joints.publish(state)

        target = PoseStamped()
        target.header.frame_id = 'world' if fault == 'frame' else 'base_link'
        target.header.stamp = stamp
        target.pose.position.x = 0.4
        target.pose.position.y = 0.2
        target.pose.position.z = 0.62
        target.pose.orientation.w = 0.0 if fault == 'quaternion' else 1.0
        if fault != 'no_target':
            self.goals.publish(target)

        scene = Scene()
        scene.header.frame_id = 'map' if fault == 'map' else 'base_link'
        scene.header.stamp = stamp
        if fault in ('obstacle', 'radius'):
            # Inside the fixed pedestal.
            s = MovingSphere()
            s.center.z = 0.1
            s.radius = -0.01 if fault == 'radius' else 0.03
            scene.spheres = [s]
        if fault != 'no_scene':
            self.scenes.publish(scene)

    def observe(self, fault, expected, timeout=4.0):
        self.last = []
        self.reason = ''
        deadline = time.monotonic() + timeout
        consecutive = 0
        publish_at = 0.0
        while time.monotonic() < deadline:
            if time.monotonic() >= publish_at:
                self.send(fault)
                publish_at = time.monotonic() + 0.015
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if not self.last:
                continue
            command, self.last = self.last, []
            self.assertEqual(len(command), 7)
            self.assertTrue(all(math.isfinite(x) for x in command))
            moving = any(abs(x) > 1e-7 for x in command)
            valid = moving if expected == 'tracking' else all(x == 0 for x in command)
            consecutive = consecutive + 1 if self.reason == expected and valid else 0
            if consecutive == 3:
                return command
        self.fail(f'{fault}: expected {expected}, last status {self.reason}')

    def test_commands_and_watchdogs(self):
        self.saved_stamp = self.node.get_clock().now().to_msg()
        reference = self.observe('normal', 'tracking', timeout=15.0)
        reverse = self.observe('reverse', 'tracking')
        for a, b in zip(reference, reverse):
            self.assertAlmostEqual(a, b, places=7)
        for fault in ('duplicate', 'short', 'nan', 'future', 'old', 'drop'):
            self.observe(fault, 'invalid or stale joint state')
            self.observe('normal', 'tracking')
        for fault in ('frame', 'quaternion', 'no_target'):
            self.observe(fault, 'invalid or stale target')
            self.observe('normal', 'tracking')
        for fault in ('map', 'radius', 'no_scene'):
            self.observe(fault, 'invalid or stale scene')
            self.observe('normal', 'tracking')
        self.observe('obstacle', 'insufficient initial clearance')
        self.observe('normal', 'tracking')
