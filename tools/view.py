#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Start simulated tracking once RViz is ready. Linux and WSLg only."""

import argparse
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory, get_package_prefix
import rclpy
import rclpy.signals


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stack', choices=('mock', 'demo'), default='mock', nargs='?')
    parser.add_argument('--model', choices=('panda', 'iiwa14', 'ur5e'), default='panda')
    parser.add_argument('--fixed', action='store_true', help='Use the fixed reference goal')
    args = parser.parse_args()
    if args.stack == 'mock' and args.model != 'panda':
        parser.error('The ros2_control mock has a Panda URDF. Use demo for other models.')
    if not os.getenv('DISPLAY') and not os.getenv('WAYLAND_DISPLAY'):
        parser.error('No graphical display. See docs/ros2.md for headless operation.')
    os.environ.setdefault('ROS_DOMAIN_ID', '76')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    config = Path(get_package_share_directory('neo_controller')) / 'config' / 'neo.rviz'
    rviz = Path(get_package_prefix('rviz2')) / 'lib' / 'rviz2' / 'rviz2'
    viewer = [str(rviz), '-d', str(config)]
    topic = f'/neo_{args.stack}/markers'
    # Show the initial joint state while RViz loads meshes, before motion begins.
    launch = ['ros2', 'launch', 'neo_controller', args.stack + '.launch.py', 'start_delay:=2.0']
    if args.fixed:
        launch.append('moving:=false')
    if args.stack == 'demo':
        launch.append('model:=' + args.model)
    else:
        viewer.extend(['--ros-args', '-r', '/neo_demo/markers:=' + topic,
                       '-r', '/neo_demo/robot_description:=/neo_mock/robot_description',
                       '-r', '/neo_demo/paths:=/neo_mock/paths'])

    processes = []
    try:
        processes.append(subprocess.Popen(viewer, start_new_session=True))
        rclpy.init(args=[], signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        node = rclpy.create_node('neo_view_startup')
        try:
            deadline = time.monotonic() + 40
            pending = {topic, f'/neo_{args.stack}/robot_description', f'/neo_{args.stack}/paths'}
            while pending:
                pending = {t for t in pending if not any(
                    info.node_name in ('rviz', 'rviz2')
                    for info in node.get_subscriptions_info_by_topic(t))}
                if processes[0].poll() is not None:
                    return processes[0].returncode
                if pending and time.monotonic() > deadline:
                    raise SystemExit(f'RViz did not subscribe to {sorted(pending)}. Check the preset.')
                time.sleep(0.1)
            if node.count_publishers(topic):
                raise SystemExit(f'{topic} already has a publisher. Stop the previous simulation first.')
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
        processes.append(subprocess.Popen(launch, start_new_session=True))
        while True:
            for process in processes:
                if process.poll() is not None:
                    return process.returncode
            time.sleep(0.2)
    except KeyboardInterrupt:
        return 0
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5)


if __name__ == '__main__':
    raise SystemExit(main())
