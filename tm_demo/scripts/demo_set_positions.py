#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Copyright (c) 2026, TECHMAN ROBOT INC.
# SPDX-License-Identifier: BSD-3-Clause
# SPDX-FileContributor: yh.wang

"""
Demo: Set Positions (PTP_J)

Notice:
This demo involves robot movement!

Usage:
- Default pose [0.0, 0.0, 1.58, 0.0, 1.58, 0.0]:
  ros2 run tm_demo demo_set_positions.py
- Custom joint angles (rad):
  ros2 run tm_demo demo_set_positions.py [j1, j2, j3, j4, j5, j6]
"""

import sys

import rclpy
from rclpy.client import Client
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

try:
    from tm_msgs.srv import SetPositions
except ImportError:
    print(
        "Error: Cannot find 'tm_msgs' package. Please source your ROS 2 workspace first.",
        file=sys.stderr,
    )
    sys.exit(1)

DEFAULT_JOINTS: list[float] = [0.0, 0.0, 1.58, 0.0, 1.58, 0.0]


def parse_target_joints(argv: list[str] | None = None) -> list[float]:
    """Parse 6 joint angles (rad) from CLI arguments, or return default."""
    clean_args = remove_ros_args(args=argv if argv is not None else sys.argv)[1:]
    if not clean_args:
        return DEFAULT_JOINTS.copy()

    tokens = ' '.join(clean_args).replace(',', ' ').split()
    try:
        joints = [float(val) for val in tokens]
    except ValueError as exc:
        raise ValueError(f"Invalid number format in arguments: {' '.join(clean_args)}") from exc

    if len(joints) != 6:
        raise ValueError(f'Expected 6 joint values, but got {len(joints)}: {joints}')

    return joints


class DemoSetPositionsNode(Node):
    """Node to send a single PTP joint motion command to the TM Robot."""

    def __init__(self) -> None:
        super().__init__('demo_set_positions')
        self.client = self.create_client(SetPositions, 'set_positions')
        self._wait_for_service(self.client, 'set_positions')

    def _wait_for_service(self, client: Client, service_name: str) -> None:
        while not client.wait_for_service(timeout_sec=1.0):
            if not rclpy.ok():
                self.get_logger().error(f"Interrupted while waiting for '{service_name}'.")
                raise SystemExit(1)
            self.get_logger().info(f"Service '{service_name}' not available, waiting...")
        self.get_logger().info(f"Service '{service_name}' connected successfully.")

    def send_motion(self, target_joints: list[float], timeout_sec: float = 5.0) -> None:
        request = SetPositions.Request()
        request.motion_type = SetPositions.Request.PTP_J
        request.positions = target_joints
        request.velocity = 0.4
        request.acc_time = 0.2
        request.blend_percentage = 10
        request.fine_goal = False

        self.get_logger().info(f'Sending PTP_J command: {target_joints}')
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)

        if not future.done():
            self.get_logger().error('Service call timed out.')
            return

        try:
            response = future.result()
            if response is not None and response.ok:
                self.get_logger().info('OK')
            else:
                self.get_logger().warn('Response returned not OK.')
        except Exception as exc:
            self.get_logger().error(f'Service call failed: {exc}')


def main(args: list[str] | None = None) -> None:
    try:
        target_joints = parse_target_joints(args)
    except ValueError as exc:
        print(f'Argument Error: {exc}', file=sys.stderr)
        print(
            'Usage: ros2 run tm_demo demo_set_positions.py [j1, j2, j3, j4, j5, j6]',
            file=sys.stderr,
        )
        sys.exit(1)

    rclpy.init(args=args)
    node = None
    try:
        node = DemoSetPositionsNode()
        node.send_motion(target_joints)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()