#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Copyright (c) 2026, TECHMAN ROBOT INC.
# SPDX-License-Identifier: BSD-3-Clause
# SPDX-FileContributor: yh.wang

"""
Demo: Ask & Write Item Test

Description: Demonstrates how to call ask_item and write_item services in a loop
to control and monitor TM Robot parameters (e.g., Project_Run, Project_Pause).

Notice:
Ensure the TM Robot is in Auto Mode (Blue light) before running, otherwise writing
to 'Stick_PlayPause' will trigger a 'ModeError' from the controller.

Usage:
- Default mode (3 loops, 1.0s interval):
  ros2 run tm_demo demo_ask_write_item.py
- Custom parameters:
  ros2 run tm_demo demo_ask_write_item.py --ros-args -p max_loops:=5 -p wait_interval:=0.5
"""

import sys

import rclpy
from rclpy.client import Client
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

try:
    from tm_msgs.srv import AskItem, WriteItem
except ImportError:
    print(
        "Error: Cannot find 'tm_msgs' package. Please source your ROS 2 workspace first.",
        file=sys.stderr,
    )
    sys.exit(1)


class AskWriteItemTestNode(Node):
    """Node to run looped WriteItem and AskItem service tests."""

    def __init__(self) -> None:
        super().__init__('ask_write_item_test_node')

        # Declare configurable ROS 2 parameters matching ask_write_item_test.sh
        self.declare_parameter('max_loops', 3)
        self.declare_parameter('wait_interval', 1.0)

        self.max_loops: int = (
            self.get_parameter('max_loops').get_parameter_value().integer_value
        )
        self.wait_interval: float = (
            self.get_parameter('wait_interval').get_parameter_value().double_value
        )

        # Initialize service clients
        self.ask_client = self.create_client(AskItem, 'ask_item')
        self.write_client = self.create_client(WriteItem, 'write_item')

        self._wait_for_all_services()

    def _wait_for_all_services(self) -> None:
        services: list[tuple[Client, str]] = [
            (self.ask_client, 'ask_item'),
            (self.write_client, 'write_item'),
        ]
        self.get_logger().info('Waiting for TM Robot services to come online...')
        for client, name in services:
            while not client.wait_for_service(timeout_sec=1.0):
                if not rclpy.ok():
                    self.get_logger().error(f"Interrupted while waiting for '{name}'.")
                    raise SystemExit(1)
                self.get_logger().info(f"Service '{name}' not available, waiting...")
        self.get_logger().info('All services are online!')

    def call_write_item(
        self, id_str: str, item: str, value: str, timeout_sec: float = 5.0
    ) -> bool:
        """Sends a request to the 'write_item' service."""
        request = WriteItem.Request()
        request.id = id_str
        request.item = item
        request.value = value

        self.get_logger().info(
            f"[WriteItem Request] id: '{id_str}', item: '{item}', value: '{value}'"
        )
        future = self.write_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)

        if not future.done():
            self.get_logger().error('[WriteItem Error] Service call timed out.')
            return False

        try:
            response = future.result()
            if response is not None:
                self.get_logger().info(f'[WriteItem Response] success: {response.ok}')
                return bool(response.ok)
            self.get_logger().warn('[WriteItem Response] Empty response received.')
            return False
        except Exception as exc:
            self.get_logger().error(f'[WriteItem Error] Service call failed: {exc}')
            return False

    def call_ask_item(self, id_str: str, item: str, wait_time: float = 1.0) -> bool:
        """Sends a request to the 'ask_item' service."""
        request = AskItem.Request()
        request.id = id_str
        request.item = item
        request.wait_time = float(wait_time)

        self.get_logger().info(
            f"[AskItem Request] id: '{id_str}', item: '{item}', wait_time: {wait_time}"
        )
        future = self.ask_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=wait_time + 2.0)

        if not future.done():
            self.get_logger().error('[AskItem Error] Service call timed out.')
            return False

        try:
            response = future.result()
            if response is not None:
                val_output = getattr(response, 'value', 'N/A')
                self.get_logger().info(
                    f"[AskItem Response] success: {response.ok}, value: '{val_output}'"
                )
                return bool(response.ok)
            self.get_logger().warn('[AskItem Response] Empty response received.')
            return False
        except Exception as exc:
            self.get_logger().error(f'[AskItem Error] Service call failed: {exc}')
            return False

    def _post_action_wait(self) -> None:
        """Handles interrupt-safe delay between service calls."""
        if self.wait_interval > 0.0 and rclpy.ok():
            self.get_logger().info(f'Waiting for {self.wait_interval} second(s)...')
            rclpy.spin_once(self, timeout_sec=self.wait_interval)

    def execute_test_loop(self) -> None:
        """Executes the test sequence for max_loops iterations."""
        # Format: ('write', id, item, value) or ('ask', id, item, wait_time)
        sequence: list[tuple[str, str, str, str | float]] = [
            ('write', '1', 'Stick_PlayPause', '1'),
            ('ask', '1', 'Project_Run', 1.0),
            ('write', '1', 'Stick_PlayPause', '1'),
            ('ask', '2', 'Project_Run', 1.0),
            ('ask', '1', 'Project_Pause', 1.0),
            ('ask', '20', 'Project_Run', 1.0),
            ('write', '1', 'Stick_PlayPause', '0'),
            ('ask', '1', 'Project_Pause', 1.0),
        ]

        self.get_logger().info(
            f'\n{"=" * 52}\n'
            f' Starting TM Robot Service Test Loop (Total: {self.max_loops} times)\n'
            f' Press [Ctrl+C] at any time to abort safely.\n'
            f'{"=" * 52}'
        )

        for iteration in range(1, self.max_loops + 1):
            if not rclpy.ok():
                break

            self.get_logger().info(
                f'\n{"-" * 40}\n  [Iteration {iteration} / {self.max_loops}]\n{"-" * 40}'
            )

            for action, id_str, item, param in sequence:
                if not rclpy.ok():
                    break

                if action == 'write':
                    self.call_write_item(id_str, item, str(param))
                elif action == 'ask':
                    self.call_ask_item(id_str, item, float(param))

                self._post_action_wait()

            self.get_logger().info(f'Finished Iteration {iteration}.')

        self.get_logger().info(
            f'\n{"=" * 52}\n'
            f' All {self.max_loops} iterations completed successfully!\n'
            f'{"=" * 52}'
        )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = AskWriteItemTestNode()
        node.execute_test_loop()
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        if node is not None:
            node.get_logger().info('Ctrl+C detected! Gracefully exiting the test suite...')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
