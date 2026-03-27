#!/usr/bin/env python3
"""Publish a deterministic start signal for simulation."""

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool


class FakeJackSignal(Node):
    def __init__(self):
        super().__init__('fake_jack_signal')
        self.delay_sec = float(self.declare_parameter('startup_delay_sec', 1.5).value)
        self.publish_period_sec = float(self.declare_parameter('publish_period_sec', 0.5).value)
        self.trigger_time = self.get_clock().now() + Duration(seconds=self.delay_sec)
        self.started = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(Bool, 'jack_signal', qos)
        self.timer = self.create_timer(self.publish_period_sec, self._tick)
        self.get_logger().info(f'Fake jack signal armed, will publish True after {self.delay_sec:.2f}s')

    def _tick(self):
        now = self.get_clock().now()
        started = now >= self.trigger_time
        if started and not self.started:
            self.get_logger().info('Publishing match start jack signal')
        self.started = started
        self.publisher.publish(Bool(data=self.started))


def main(args=None):
    rclpy.init(args=args)
    node = FakeJackSignal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
