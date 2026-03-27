#!/usr/bin/env python3
"""Enemy proximity monitor using the lidar_script1 map-frame flow."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Point
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from ros_custom_messages.msg import MasterNavigationMessage, NavigatorNavigationMessage


class EnemyProximityMonitor(Node):
    """Coordinate-based enemy detection, compatible with BT and legacy topics."""

    def __init__(self):
        super().__init__('enemy_proximity_monitor')

        qos_profile = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, depth=10)

        self.scan_topic = self.declare_parameter('scan_topic', '/scan').value
        self.nav_topic = self.declare_parameter('nav_topic', 'ros_can_interface/navigator_nav').value
        self.init_position_topic = self.declare_parameter('init_position_topic', 'init_position').value
        self.jack_topic = self.declare_parameter('jack_topic', 'jack_signal').value

        # BT-compatible topic names.
        self.enemy_topic = self.declare_parameter('enemy_topic', '/lidar/enemy_nearby').value
        self.enemy_position_topic = self.declare_parameter('enemy_position_topic', '/lidar/enemy_position').value

        # Legacy topic names from lidar_script1 for backward compatibility.
        self.legacy_enemy_topic = self.declare_parameter(
            'legacy_enemy_topic', 'Obstacle_Enemy_Detected'
        ).value
        self.legacy_enemy_position_topic = self.declare_parameter(
            'legacy_enemy_position_topic', 'Enemy_Robot_Position'
        ).value

        self.map_min_x_m = float(self.declare_parameter('map_min_x_m', 0.0).value)
        self.map_max_x_m = float(self.declare_parameter('map_max_x_m', 3.0).value)
        self.map_min_y_m = float(self.declare_parameter('map_min_y_m', 0.0).value)
        self.map_max_y_m = float(self.declare_parameter('map_max_y_m', 2.0).value)
        self.min_enemy_distance_m = float(self.declare_parameter('min_enemy_distance_m', 0.15).value)
        self.max_enemy_distance_m = float(self.declare_parameter('max_enemy_distance_m', 0.45).value)
        self.lidar_angle_offset_deg = float(self.declare_parameter('lidar_angle_offset_deg', -5.0).value)
        self.require_jack_signal = bool(self.declare_parameter('require_jack_signal', False).value)
        self.min_cluster_points = int(self.declare_parameter('min_cluster_points', 3).value)
        self.cluster_range_jump_m = float(self.declare_parameter('cluster_range_jump_m', 0.08).value)
        self.detection_confirm_scans = int(self.declare_parameter('detection_confirm_scans', 2).value)
        self.clear_confirm_scans = int(self.declare_parameter('clear_confirm_scans', 3).value)

        # Same startup pose defaults as last year's lidar_script1.
        self.nav_current_x_m = 1.2
        self.nav_current_y_m = 0.154
        self.nav_current_angle_deg = 90.0
        self.robot_current_state = 0
        self.enemy_nearby = False
        self.jack_state = False
        self.counter = 0
        self.consecutive_detected = 0
        self.consecutive_clear = 0

        self.enemy_pub = self.create_publisher(Bool, self.enemy_topic, 10)
        self.legacy_enemy_pub = self.create_publisher(Bool, self.legacy_enemy_topic, qos_profile)
        self.enemy_position_pub = self.create_publisher(Point, self.enemy_position_topic, qos_profile)
        self.legacy_enemy_position_pub = self.create_publisher(
            Point, self.legacy_enemy_position_topic, qos_profile
        )

        self.init_position_sub = self.create_subscription(
            MasterNavigationMessage, self.init_position_topic, self.init_position_callback, 10
        )
        self.jack_sub = self.create_subscription(Bool, self.jack_topic, self.jack_callback, 10)
        self.nav_sub = self.create_subscription(
            NavigatorNavigationMessage, self.nav_topic, self.nav_callback, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, self.scan_topic, self.scan_callback, qos_profile
        )

        self.get_logger().info(
            f'Enemy proximity monitor using lidar_script1 flow started '
            f'(scan={self.scan_topic}, nav={self.nav_topic}, enemy={self.enemy_topic})'
        )

    def init_position_callback(self, msg: MasterNavigationMessage):
        if self.counter == 0:
            self.nav_current_x_m = msg.nav_target_x / 1000.0
            self.nav_current_y_m = msg.nav_target_y / 1000.0
            self.nav_current_angle_deg = msg.nav_target_angle
            self.counter += 1

    def jack_callback(self, msg: Bool):
        self.jack_state = bool(msg.data)

    def nav_callback(self, msg: NavigatorNavigationMessage):
        self.robot_current_state = msg.nav_current_state
        if self.robot_current_state != 0:
            self.nav_current_x_m = msg.nav_current_x / 1000.0
            self.nav_current_y_m = msg.nav_current_y / 1000.0
            self.nav_current_angle_deg = msg.nav_current_angle
        else:
            self.nav_current_x_m = 1.2
            self.nav_current_y_m = 0.154
            self.nav_current_angle_deg = 90.0

    def scan_callback(self, scan_data: LaserScan):
        if self.require_jack_signal and not self.jack_state:
            self.enemy_nearby = False
            self.consecutive_detected = 0
            self.consecutive_clear = 0
            self._publish_enemy_state(False)
            return

        min_value, min_index = self.min_range_index(scan_data.ranges, len(scan_data.ranges), scan_data)
        map_x, map_y = self._closest_point_map(min_value, min_index, scan_data)
        cluster_points = self._cluster_size_around_min(min_index, min_value, scan_data)

        pos_msg = Point()
        pos_msg.x = map_x * 1000.0
        pos_msg.y = map_y * 1000.0
        pos_msg.z = 0.0
        self.enemy_position_pub.publish(pos_msg)
        self.legacy_enemy_position_pub.publish(pos_msg)

        detected = (
            (min_value > self.min_enemy_distance_m)
            and (min_value < self.max_enemy_distance_m)
            and (self.map_min_x_m < map_x < self.map_max_x_m)
            and (self.map_min_y_m < map_y < self.map_max_y_m)
            and (cluster_points >= self.min_cluster_points)
        )

        # Hysteresis avoids rapid flapping from single noisy scans.
        if detected:
            self.consecutive_detected += 1
            self.consecutive_clear = 0
        else:
            self.consecutive_clear += 1
            self.consecutive_detected = 0

        if not self.enemy_nearby and self.consecutive_detected >= self.detection_confirm_scans:
            self.enemy_nearby = True
        elif self.enemy_nearby and self.consecutive_clear >= self.clear_confirm_scans:
            self.enemy_nearby = False

        self._publish_enemy_state(self.enemy_nearby)

    def _publish_enemy_state(self, value: bool):
        msg = Bool(data=value)
        self.enemy_pub.publish(msg)
        self.legacy_enemy_pub.publish(msg)

    def _closest_point_map(self, min_value: float, min_index: int, scan_data: LaserScan):
        if min_index < 0:
            return 0.0, 0.0

        angle_deg = math.degrees(min_index * scan_data.angle_increment) + self.lidar_angle_offset_deg
        x_lidar = min_value * math.cos(math.radians(angle_deg))
        y_lidar = min_value * math.sin(math.radians(angle_deg))

        yaw_rad = math.radians(self.nav_current_angle_deg)
        x_map = (x_lidar * math.cos(yaw_rad)) + (-y_lidar * math.sin(yaw_rad)) + self.nav_current_x_m
        y_map = (x_lidar * math.sin(yaw_rad)) + (y_lidar * math.cos(yaw_rad)) + self.nav_current_y_m
        return x_map, y_map

    def _cluster_size_around_min(self, min_index: int, min_value: float, scan_data: LaserScan) -> int:
        if min_index < 0 or not math.isfinite(min_value):
            return 0

        ranges = scan_data.ranges
        count = len(ranges)
        if count == 0:
            return 0

        cluster_count = 1

        # Expand right in scan order while points remain close in range and valid.
        i = min_index + 1
        while i < count:
            r = ranges[i]
            if not math.isfinite(r) or r == 0.0 or abs(r - min_value) > self.cluster_range_jump_m:
                break
            cluster_count += 1
            i += 1

        # Expand left in scan order while points remain close in range and valid.
        i = min_index - 1
        while i >= 0:
            r = ranges[i]
            if not math.isfinite(r) or r == 0.0 or abs(r - min_value) > self.cluster_range_jump_m:
                break
            cluster_count += 1
            i -= 1

        return cluster_count

    def min_range_index(self, ranges, count, scan_data: LaserScan):
        if count == 0:
            return float('inf'), -1

        i = 0
        while i < count and (not math.isfinite(ranges[i]) or ranges[i] == 0.0):
            i += 1

        if i >= count:
            return float('inf'), -1

        index_min = -1
        min_range = float('inf')

        while i < count:
            r = ranges[i]
            if not math.isfinite(r) or r == 0.0:
                i += 1
                continue

            angle_deg = math.degrees(i * scan_data.angle_increment) + self.lidar_angle_offset_deg
            x_lidar = r * math.cos(math.radians(angle_deg))
            y_lidar = r * math.sin(math.radians(angle_deg))

            yaw_rad = math.radians(self.nav_current_angle_deg)
            x_map = (x_lidar * math.cos(yaw_rad)) + (-y_lidar * math.sin(yaw_rad)) + self.nav_current_x_m
            y_map = (x_lidar * math.sin(yaw_rad)) + (y_lidar * math.cos(yaw_rad)) + self.nav_current_y_m

            if (
                self.map_min_x_m < x_map < self.map_max_x_m
                and self.map_min_y_m < y_map < self.map_max_y_m
                and r < min_range
            ):
                min_range = r
                index_min = i

            i += 1

        if index_min < 0:
            return float('inf'), -1

        return min_range, index_min


def main(args=None):
    rclpy.init(args=args)
    node = EnemyProximityMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
