#!/usr/bin/env python3
"""Publish deterministic color-combo detections for BT dry-runs."""

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


class FakeVisionCombo(Node):
    def __init__(self):
        super().__init__('fake_vision_combo')
        self.combo = str(self.declare_parameter('combo', 'b,y,b,y').value)
        self.start_delay_sec = float(self.declare_parameter('start_delay_sec', 1.0).value)
        self.publish_period_sec = float(self.declare_parameter('publish_period_sec', 1.0).value)
        self.ready_time = self.get_clock().now() + Duration(seconds=self.start_delay_sec)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(String, '/vision/color_combo_actions', qos)
        self.timer = self.create_timer(self.publish_period_sec, self._tick)
        self.get_logger().info(f'Fake vision combo will publish "{self.combo}"')

    def _tick(self):
        if self.get_clock().now() < self.ready_time:
            return
        self.publisher.publish(String(data=self.combo))


def main(args=None):
    rclpy.init(args=args)
    node = FakeVisionCombo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
