#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# Copyright (c) 2026, TECHMAN ROBOT INC.
# SPDX-License-Identifier: BSD-3-Clause
# SPDX-FileContributor: yh.wang

"""
Demo: Ask QueueTag

Notice:
1. This demo involves robot movement!
   Robot will move to home pose and rotate J3 to about 70 degrees.
2. Start from a new project flow so that the Tag state is reset to 'false'.

Usage:
- Topic listener mode (default):
  ros2 run tm_demo demo_queue_tag.py
- Active polling mode:
  ros2 run tm_demo demo_queue_tag.py --ros-args -p by_polling:=true
"""

import sys
from typing import Any

import rclpy
from rclpy.client import Client
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

try:
    from tm_msgs.msg import StaResponse
    from tm_msgs.srv import AskSta, SetEvent, SetPositions
except ImportError:
    print(
        "Error: Cannot find 'tm_msgs' package. Please source your ROS 2 workspace first.",
        file=sys.stderr,
    )
    sys.exit(1)


class QueueTagDemoNode(Node):
    """Node demonstrating motion queueing and QueueTag status monitoring."""

    def __init__(self) -> None:
        super().__init__('demo_queue_tag')

        # Declare parameter to toggle between topic subscription and service polling
        self.declare_parameter('by_polling', False)
        self.by_polling: bool = bool(self.get_parameter('by_polling').value)

        # Initialize service clients
        self.set_positions_client = self.create_client(SetPositions, 'set_positions')
        self.set_event_client = self.create_client(SetEvent, 'set_event')
        self.ask_sta_client = self.create_client(AskSta, 'ask_sta')

        # Initialize subscriber
        if not self.by_polling:
            self.get_logger().info("Mode: Listening to 'sta_response' topic.")
            self.create_subscription(StaResponse, 'sta_response', self._sta_callback, 10)
        else:
            self.get_logger().info("Mode: Polling via 'ask_sta' service.")

        self._wait_for_all_services()

        # Target joint angles in radians
        self.points: list[list[float]] = [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.4, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.8, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.2, 0.0, 0.0, 0.0],
        ]

    def _wait_for_all_services(self) -> None:
        services: list[tuple[Client[Any, Any], str]] = [
            (self.set_positions_client, 'set_positions'),
            (self.set_event_client, 'set_event'),
            (self.ask_sta_client, 'ask_sta'),
        ]
        self.get_logger().info('Waiting for TM Robot services to come online...')
        for client, name in services:
            while not client.wait_for_service(timeout_sec=1.0):
                if not rclpy.ok():
                    self.get_logger().error(f"Interrupted while waiting for '{name}'.")
                    raise SystemExit(1)
                self.get_logger().info(f"Service '{name}' not available, waiting...")
        self.get_logger().info('All services are ready!')

    def _sta_callback(self, msg: StaResponse) -> None:
        """Callback for 'sta_response' topic (SubCmd 01: QueueTag status)."""
        if msg.subcmd == '01':
            data = msg.subdata.split(',')
            if len(data) >= 2 and data[1].strip().lower() == 'true':
                self.get_logger().info(f'[Topic Notice] Point (Tag {data[0].strip()}) reached.')

    def send_motion_sequence(self, timeout_sec: float = 5.0) -> None:
        """Sends motion commands paired with sequential QueueTags."""
        self.get_logger().info('Sending motion commands and setting QueueTags...')
        start_tag_id = 1

        for i, point in enumerate(self.points):
            tag_id = start_tag_id + i

            # 1. Send position command and wait for acknowledgement
            pos_req = SetPositions.Request()
            pos_req.motion_type = SetPositions.Request.PTP_J
            pos_req.positions = point
            pos_req.velocity = 0.2
            pos_req.acc_time = 0.4
            pos_req.blend_percentage = 10
            pos_req.fine_goal = False

            pos_future = self.set_positions_client.call_async(pos_req)
            rclpy.spin_until_future_complete(self, pos_future, timeout_sec=timeout_sec)

            if not pos_future.done():
                self.get_logger().error(f'Timed out sending Point {i + 1}.')
                return

            # 2. Send QueueTag event immediately after motion is queued
            event_req = SetEvent.Request()
            event_req.func = SetEvent.Request.TAG
            event_req.arg0 = tag_id
            event_req.arg1 = 0  # 0: do not wait

            event_future = self.set_event_client.call_async(event_req)
            rclpy.spin_until_future_complete(self, event_future, timeout_sec=timeout_sec)

            if not event_future.done():
                self.get_logger().error(f'Timed out sending Tag {tag_id}.')
                return

            self.get_logger().info(f'Sent Point {i + 1} and Tag {tag_id}')

    def poll_until_complete(self) -> None:
        """Actively polls 'ask_sta' until all QueueTags are reached."""
        self.get_logger().info('Starting active polling loop...')
        current_idx = 0

        while current_idx < len(self.points) and rclpy.ok():
            # Keep ROS callbacks responsive during the 0.5s polling interval
            rclpy.spin_once(self, timeout_sec=0.5)

            ask_req = AskSta.Request()
            ask_req.subcmd = '01'
            ask_req.subdata = str(current_idx + 1)
            ask_req.wait_time = 1.0

            future = self.ask_sta_client.call_async(ask_req)
            rclpy.spin_until_future_complete(
                self, future, timeout_sec=ask_req.wait_time + 2.0
            )

            if not future.done():
                self.get_logger().warn('Polling service call timed out, retrying...')
                continue

            try:
                res = future.result()
                if res is not None and res.subcmd == '01':
                    data = res.subdata.split(',')
                    if len(data) >= 2 and data[1].strip().lower() == 'true':
                        self.get_logger().info(
                            f'[Polling Notice] Point {current_idx + 1} '
                            f'(Tag {data[0].strip()}) reached.'
                        )
                        current_idx += 1
            except Exception as exc:
                self.get_logger().error(f'Polling call failed: {exc}')
                break

        if current_idx == len(self.points):
            self.get_logger().info('All sequential points reached successfully.')


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = None

    try:
        node = QueueTagDemoNode()
        node.send_motion_sequence()

        if node.by_polling:
            node.poll_until_complete()
        else:
            node.get_logger().info(
                'Commands sent. Listening to topics... Press Ctrl+C to exit.'
            )
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        if node is not None:
            node.get_logger().info('Node stopped.')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
