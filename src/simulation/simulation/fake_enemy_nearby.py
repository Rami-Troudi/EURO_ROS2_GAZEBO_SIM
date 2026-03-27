#!/usr/bin/env python3
"""Publish deterministic enemy-proximity events for simulation."""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


class FakeEnemyNearby(Node):
    def __init__(self):
        super().__init__('fake_enemy_nearby')
        self.trigger_at_sec = float(self.declare_parameter('trigger_at_sec', -1.0).value)
        self.duration_sec = float(self.declare_parameter('duration_sec', 1.5).value)
        self.publish_period_sec = float(self.declare_parameter('publish_period_sec', 0.2).value)
        self.enemy_pub = self.create_publisher(Bool, '/lidar/enemy_nearby', 10)
        self.legacy_pub = self.create_publisher(Bool, 'Obstacle_Enemy_Detected', 10)
        self.start_time = self.get_clock().now()
        self.timer = self.create_timer(self.publish_period_sec, self._tick)
        self.get_logger().info('Fake enemy monitor ready')

    def _tick(self):
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        active = (
            self.trigger_at_sec >= 0.0
            and elapsed >= self.trigger_at_sec
            and elapsed <= self.trigger_at_sec + self.duration_sec
        )
        msg = Bool(data=active)
        self.enemy_pub.publish(msg)
        self.legacy_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeEnemyNearby()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
