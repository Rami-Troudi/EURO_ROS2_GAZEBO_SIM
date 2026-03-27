#!/usr/bin/env python3
"""Simulate mechanism command completion for BT dry-runs."""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


class FakeMechanismStatus(Node):
    def __init__(self):
        super().__init__('fake_mechanism_status')
        self.success_delay_sec = float(self.declare_parameter('success_delay_sec', 0.75).value)
        raw_fail_actions = str(self.declare_parameter('fail_actions', '').value)
        self.fail_actions = {item.strip() for item in raw_fail_actions.split(',') if item.strip()}
        self.publisher = self.create_publisher(Bool, '/mechanism/action_completed', 10)
        self.subscription = self.create_subscription(
            String,
            '/mechanism/action_command',
            self._action_callback,
            10,
        )
        self.get_logger().info('Fake mechanism status ready')

    def _action_callback(self, msg: String):
        action = msg.data.strip()
        success = action not in self.fail_actions
        self.get_logger().info(f'Simulating mechanism action "{action}" -> {"success" if success else "failure"}')
        timer = None

        def publish_result():
            nonlocal timer
            self.publisher.publish(Bool(data=success))
            if timer is not None:
                timer.cancel()

        timer = self.create_timer(self.success_delay_sec, publish_result)


def main(args=None):
    rclpy.init(args=args)
    node = FakeMechanismStatus()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
