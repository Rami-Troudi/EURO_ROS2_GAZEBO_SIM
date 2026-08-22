#!/usr/bin/env python3
"""Translate BT CAN-style navigation commands into simulated robot motion."""

import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
from ros_custom_messages.msg import (
    MasterAcknowledgeSignal,
    MasterNavigationMessage,
    MasterResetSignal,
    MasterStopSignal,
    NavigatorNavigationMessage,
)


def normalize_angle_deg(angle_deg: float) -> float:
    while angle_deg > 180.0:
        angle_deg -= 360.0
    while angle_deg < -180.0:
        angle_deg += 360.0
    return angle_deg


class FakeNavigatorBridge(Node):
    STATE_READY = 1
    STATE_MOVING = 2
    STATE_WAIT_ACK = 3
    STATE_STOPPED = 7
    STATE_INIT = 8
    STATE_BLOCKED = 9

    def __init__(self):
        super().__init__('fake_navigator_bridge')
        self.control_period_sec = float(self.declare_parameter('control_period_sec', 0.05).value)
        self.odom_topic = str(self.declare_parameter('odom_topic', '/diff_drive_base_controller/odom').value)
        self.cmd_vel_topic = str(
            self.declare_parameter('cmd_vel_topic', '/diff_drive_base_controller/cmd_vel_unstamped').value
        )
        self.navigator_topic = str(
            self.declare_parameter('navigator_topic', 'ros_can_interface/navigator_nav').value
        )
        self.simulate_odom = bool(self.declare_parameter('simulate_odom', False).value)
        self.initial_x_m = float(self.declare_parameter('initial_x_m', 0.0).value)
        self.initial_y_m = float(self.declare_parameter('initial_y_m', 0.0).value)
        self.initial_yaw_deg = float(self.declare_parameter('initial_yaw_deg', 0.0).value)
        self.odom_frame_id = str(self.declare_parameter('odom_frame_id', 'odom').value)
        self.base_frame_id = str(self.declare_parameter('base_frame_id', 'base_footprint').value)
        self.position_tolerance_m = float(self.declare_parameter('position_tolerance_m', 0.05).value)
        self.angle_tolerance_deg = float(self.declare_parameter('angle_tolerance_deg', 8.0).value)
        self.init_duration_sec = float(self.declare_parameter('init_duration_sec', 1.0).value)
        self.block_after_sec = float(self.declare_parameter('block_after_sec', -1.0).value)
        self.max_linear_speed = float(self.declare_parameter('max_linear_speed', 0.35).value)
        self.max_angular_speed = float(self.declare_parameter('max_angular_speed', 1.4).value)

        self.state = self.STATE_INIT
        self.state_since = self.get_clock().now()
        self.target = None
        self.current_x_m = self.initial_x_m
        self.current_y_m = self.initial_y_m
        self.current_yaw_deg = self.initial_yaw_deg
        self.odom_received = self.simulate_odom
        self.last_cmd = Twist()
        self.last_control_time = self.get_clock().now()

        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10) if self.simulate_odom else None
        self.nav_pub = self.create_publisher(NavigatorNavigationMessage, self.navigator_topic, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/visualization_marker_array', 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.simulate_odom else None
        if not self.simulate_odom:
            self.create_subscription(Odometry, self.odom_topic, self._odom_callback, 10)
        self.create_subscription(MasterNavigationMessage, '/ros_can_interface/master_nav', self._nav_callback, 10)
        self.create_subscription(MasterAcknowledgeSignal, '/ros_can_interface/master_acknowledge', self._ack_callback, 10)
        self.create_subscription(MasterResetSignal, '/ros_can_interface/master_reset', self._reset_callback, 10)
        self.create_subscription(MasterStopSignal, '/ros_can_interface/stop_signal', self._stop_callback, 10)

        self.control_timer = self.create_timer(self.control_period_sec, self._control_tick)
        self.status_timer = self.create_timer(0.1, self._publish_status)
        if self.simulate_odom:
            self.odom_timer = self.create_timer(self.control_period_sec, self._publish_odom)
        self.marker_timer = self.create_timer(0.5, self._publish_field_markers)
        self.get_logger().info('Fake navigator bridge ready')

    def _publish_field_markers(self):
        array = MarkerArray()
        # Field Table base
        m_table = Marker()
        m_table.header.frame_id = self.odom_frame_id
        m_table.header.stamp = self.get_clock().now().to_msg()
        m_table.ns = 'eurobot_field'
        m_table.id = 0
        m_table.type = Marker.CUBE
        m_table.action = Marker.ADD
        m_table.pose.position.x = 1.5
        m_table.pose.position.y = 1.0
        m_table.pose.position.z = -0.01
        m_table.pose.orientation.w = 1.0
        m_table.scale.x = 3.0
        m_table.scale.y = 2.0
        m_table.scale.z = 0.02
        m_table.color.r = 0.15
        m_table.color.g = 0.45
        m_table.color.b = 0.25
        m_table.color.a = 0.9
        array.markers.append(m_table)

        # Field Border Walls
        walls = [
            (1.5, 2.01, 3.0, 0.02, 0.07), # North
            (1.5, -0.01, 3.0, 0.02, 0.07), # South
            (-0.01, 1.0, 0.02, 2.0, 0.07), # West
            (3.01, 1.0, 0.02, 2.0, 0.07), # East
        ]
        for i, (wx, wy, sx, sy, sz) in enumerate(walls, start=1):
            m_wall = Marker()
            m_wall.header.frame_id = self.odom_frame_id
            m_wall.header.stamp = self.get_clock().now().to_msg()
            m_wall.ns = 'eurobot_field'
            m_wall.id = i
            m_wall.type = Marker.CUBE
            m_wall.action = Marker.ADD
            m_wall.pose.position.x = wx
            m_wall.pose.position.y = wy
            m_wall.pose.position.z = sz / 2.0
            m_wall.pose.orientation.w = 1.0
            m_wall.scale.x = sx
            m_wall.scale.y = sy
            m_wall.scale.z = sz
            m_wall.color.r = 0.6
            m_wall.color.g = 0.6
            m_wall.color.b = 0.6
            m_wall.color.a = 0.8
            array.markers.append(m_wall)

        self.marker_pub.publish(array)

    def _odom_callback(self, msg: Odometry):
        self.current_x_m = msg.pose.pose.position.x
        self.current_y_m = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw_deg = math.degrees(math.atan2(siny_cosp, cosy_cosp))
        self.odom_received = True

    def _nav_callback(self, msg: MasterNavigationMessage):
        self.target = {
            'x_m': msg.nav_target_x / 1000.0,
            'y_m': msg.nav_target_y / 1000.0,
            'angle_deg': msg.nav_target_angle,
        }
        self.state = self.STATE_MOVING
        self.state_since = self.get_clock().now()
        self.get_logger().info(
            f'New simulated nav target ({self.target["x_m"]:.3f}, {self.target["y_m"]:.3f}, {self.target["angle_deg"]:.1f})'
        )

    def _ack_callback(self, msg: MasterAcknowledgeSignal):
        if msg.master_acknowledge_signal and self.state == self.STATE_WAIT_ACK:
            self.state = self.STATE_READY
            self.state_since = self.get_clock().now()

    def _reset_callback(self, msg: MasterResetSignal):
        if not msg.master_reset_signal:
            return
        self.target = None
        self.state = self.STATE_INIT
        self.state_since = self.get_clock().now()
        self._publish_zero()

    def _stop_callback(self, msg: MasterStopSignal):
        if not msg.stop_signal_state:
            return
        self.state = self.STATE_STOPPED
        self.state_since = self.get_clock().now()
        self._publish_zero()

    def _publish_zero(self):
        self.last_cmd = Twist()
        self.cmd_vel_pub.publish(self.last_cmd)

    def _publish_cmd(self, cmd: Twist):
        self.last_cmd = cmd
        self.cmd_vel_pub.publish(cmd)

    def _integrate_internal_odom(self):
        if not self.simulate_odom:
            return
        now = self.get_clock().now()
        dt = max(0.0, (now - self.last_control_time).nanoseconds / 1e9)
        self.last_control_time = now
        if dt == 0.0:
            return
        yaw_rad = math.radians(self.current_yaw_deg)
        self.current_x_m += self.last_cmd.linear.x * math.cos(yaw_rad) * dt
        self.current_y_m += self.last_cmd.linear.x * math.sin(yaw_rad) * dt
        self.current_yaw_deg = normalize_angle_deg(
            self.current_yaw_deg + math.degrees(self.last_cmd.angular.z * dt)
        )

    def _publish_odom(self):
        if not self.simulate_odom or self.odom_pub is None:
            return
        now_msg = self.get_clock().now().to_msg()
        msg = Odometry()
        msg.header.stamp = now_msg
        msg.header.frame_id = self.odom_frame_id
        msg.child_frame_id = self.base_frame_id
        msg.pose.pose.position.x = self.current_x_m
        msg.pose.pose.position.y = self.current_y_m
        half_yaw = math.radians(self.current_yaw_deg) * 0.5
        msg.pose.pose.orientation.z = math.sin(half_yaw)
        msg.pose.pose.orientation.w = math.cos(half_yaw)
        msg.twist.twist.linear.x = self.last_cmd.linear.x
        msg.twist.twist.angular.z = self.last_cmd.angular.z
        self.odom_pub.publish(msg)

        if self.tf_broadcaster:
            t = TransformStamped()
            t.header.stamp = now_msg
            t.header.frame_id = self.odom_frame_id
            t.child_frame_id = self.base_frame_id
            t.transform.translation.x = self.current_x_m
            t.transform.translation.y = self.current_y_m
            t.transform.translation.z = 0.0
            t.transform.rotation.z = math.sin(half_yaw)
            t.transform.rotation.w = math.cos(half_yaw)
            self.tf_broadcaster.sendTransform(t)

    def _publish_status(self):
        msg = NavigatorNavigationMessage()
        msg.nav_current_x = float(self.current_x_m * 1000.0)
        msg.nav_current_y = float(self.current_y_m * 1000.0)
        msg.nav_current_angle = float(self.current_yaw_deg)
        msg.nav_current_state = int(self.state)
        self.nav_pub.publish(msg)

    def _control_tick(self):
        self._integrate_internal_odom()

        if self.state == self.STATE_INIT:
            if self.get_clock().now() - self.state_since >= Duration(seconds=self.init_duration_sec):
                self.state = self.STATE_READY
                self.state_since = self.get_clock().now()
            self._publish_zero()
            return

        if self.state in (self.STATE_READY, self.STATE_WAIT_ACK, self.STATE_STOPPED, self.STATE_BLOCKED):
            self._publish_zero()
            return

        if self.target is None or not self.odom_received:
            self._publish_zero()
            return

        moving_for = (self.get_clock().now() - self.state_since).nanoseconds / 1e9
        if self.block_after_sec >= 0.0 and moving_for >= self.block_after_sec:
            self.state = self.STATE_BLOCKED
            self._publish_zero()
            return

        dx = self.target['x_m'] - self.current_x_m
        dy = self.target['y_m'] - self.current_y_m
        distance = math.hypot(dx, dy)
        target_heading_deg = math.degrees(math.atan2(dy, dx))
        heading_error_deg = normalize_angle_deg(target_heading_deg - self.current_yaw_deg)
        final_angle_error_deg = normalize_angle_deg(self.target['angle_deg'] - self.current_yaw_deg)

        cmd = Twist()
        if distance > self.position_tolerance_m:
            cmd.angular.z = max(-self.max_angular_speed, min(self.max_angular_speed, math.radians(heading_error_deg) * 2.0))
            if abs(heading_error_deg) < 20.0:
                cmd.linear.x = min(self.max_linear_speed, distance * 0.8)
        elif abs(final_angle_error_deg) > self.angle_tolerance_deg:
            cmd.angular.z = max(-self.max_angular_speed, min(self.max_angular_speed, math.radians(final_angle_error_deg) * 2.0))
        else:
            self.state = self.STATE_WAIT_ACK
            self.state_since = self.get_clock().now()
            self._publish_zero()
            return

        self._publish_cmd(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = FakeNavigatorBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
