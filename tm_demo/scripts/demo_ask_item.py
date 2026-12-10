#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Copyright (c) 2026, TECHMAN ROBOT INC.
# SPDX-License-Identifier: BSD-3-Clause
# SPDX-FileContributor: yh.wang

"""
Demo: Ask Item

Usage:
- Query default item (Project_Speed):
  ros2 run tm_demo demo_ask_item.py
"""

import sys

import rclpy
from rclpy.client import Client
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

try:
    from tm_msgs.srv import AskItem
except ImportError:
    print(
        "Error: Cannot find 'tm_msgs' package. Please source your ROS 2 workspace first.",
        file=sys.stderr,
    )
    sys.exit(1)


class DemoAskItemNode(Node):
    """Node to query a specific item value from the TM Robot."""

    def __init__(self) -> None:
        super().__init__('demo_ask_item')
        self.client = self.create_client(AskItem, 'ask_item')
        self._wait_for_service(self.client, 'ask_item')

    def _wait_for_service(self, client: Client, service_name: str) -> None:
        while not client.wait_for_service(timeout_sec=1.0):
            if not rclpy.ok():
                self.get_logger().error(f"Interrupted while waiting for '{service_name}'.")
                raise SystemExit(1)
            self.get_logger().info(f"Service '{service_name}' not available, waiting...")
        self.get_logger().info(f"Service '{service_name}' connected successfully.")

    def send_request(self, item_name: str = 'Project_Speed', wait_time: float = 1.0) -> None:
        request = AskItem.Request()
        request.id = 'demo'
        request.item = item_name
        request.wait_time = wait_time

        self.get_logger().info(f"Sending request to ask item: '{request.item}'")
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=wait_time + 2.0)

        if not future.done():
            self.get_logger().error('Service call timed out.')
            return

        try:
            response = future.result()
            if response is not None and response.ok:
                self.get_logger().info(f'OK - Received Value: {response.value}')
            else:
                self.get_logger().warn('Response returned not OK.')
        except Exception as exc:
            self.get_logger().error(f'Service call failed: {exc}')


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = DemoAskItemNode()
        node.send_request()
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
