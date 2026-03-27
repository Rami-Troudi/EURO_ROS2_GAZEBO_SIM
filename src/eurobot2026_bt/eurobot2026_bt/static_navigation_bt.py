"""Static navigation entrypoint with a sim-safe fallback."""

from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from ros_custom_messages.msg import (
    MasterAcknowledgeSignal,
    MasterNavigationMessage,
    MasterResetSignal,
    NavigatorNavigationMessage,
)
from std_msgs.msg import Bool


class StaticNavigationFallback(Node):
    """Minimal static navigation runner used when smach is unavailable."""

    STATE_READY = 1
    STATE_WAIT_ACK = 3
    STATE_INIT = 8

    def __init__(self):
        super().__init__('static_navigation_bt')
        self.nav_state = None
        self.started = False
        self.ready_for_next = False
        self.current_index = -1
        self.last_send_sec = 0.0
        self.waypoints = [
            (250.0, 200.0, 90.0, True),
            (500.0, 800.0, 180.0, True),
            (500.0, 1600.0, 180.0, False),
            (700.0, 1750.0, 0.0, True),
            (1100.0, 1500.0, 90.0, True),
            (300.0, 200.0, 90.0, True),
        ]

        self.nav_pub = self.create_publisher(MasterNavigationMessage, '/ros_can_interface/master_nav', 10)
        self.ack_pub = self.create_publisher(MasterAcknowledgeSignal, '/ros_can_interface/master_acknowledge', 10)
        self.reset_pub = self.create_publisher(MasterResetSignal, '/ros_can_interface/master_reset', 10)

        self.create_subscription(NavigatorNavigationMessage, '/ros_can_interface/navigator_nav', self._nav_state_cb, 10)
        self.create_subscription(Bool, 'jack_signal', self._jack_cb, 10)
        self.timer = self.create_timer(0.2, self._tick)
        self.get_logger().warning('smach unavailable, using static navigation fallback sequence')

        reset = MasterResetSignal()
        reset.master_reset_signal = True
        self.reset_pub.publish(reset)

    def _jack_cb(self, msg: Bool):
        if msg.data and not self.started:
            self.started = True
            self.ready_for_next = True
            self.get_logger().info('Static navigation fallback started by jack signal')

    def _nav_state_cb(self, msg: NavigatorNavigationMessage):
        self.nav_state = msg.nav_current_state
        if self.nav_state == self.STATE_WAIT_ACK:
            ack = MasterAcknowledgeSignal()
            ack.master_acknowledge_signal = True
            self.ack_pub.publish(ack)
            self.ready_for_next = True
        elif self.nav_state == self.STATE_READY and self.current_index >= 0:
            self.ready_for_next = True

    def _tick(self):
        if not self.started or not self.ready_for_next:
            return
        if self.nav_state not in (self.STATE_READY, self.STATE_WAIT_ACK, self.STATE_INIT, None):
            return

        now = time.monotonic()
        if now - self.last_send_sec < 0.6:
            return

        self.current_index += 1
        self.ready_for_next = False
        self.last_send_sec = now

        if self.current_index >= len(self.waypoints):
            self.get_logger().info('Static navigation fallback completed all waypoints')
            return

        x_mm, y_mm, angle_deg, is_forward = self.waypoints[self.current_index]
        msg = MasterNavigationMessage()
        msg.nav_target_x = x_mm
        msg.nav_target_y = y_mm
        msg.nav_target_angle = angle_deg
        msg.nav_is_forward = is_forward
        msg.nav_linear_velocity_choice = 1
        msg.nav_angular_velocity_choice = 1
        msg.nav_linear_acceleration_choice = 1
        msg.nav_angular_acceleration_choice = 1
        msg.nav_is_with_platforms = False
        self.nav_pub.publish(msg)
        self.get_logger().info(
            f'Static fallback waypoint {self.current_index + 1}/{len(self.waypoints)} -> '
            f'({x_mm:.0f}, {y_mm:.0f}, {angle_deg:.0f})'
        )


def _run_fallback():
    rclpy.init()
    node = StaticNavigationFallback()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    try:
        from eurobot2026_bt.static_smach import main as smach_main
    except ModuleNotFoundError as exc:
        if exc.name != 'smach':
            raise
        _run_fallback()
        return

    smach_main()


if __name__ == '__main__':
    main()
