#!/usr/bin/env python3
"""
Crate Color Combo Detector — ROS 2 Node (ArUco Only)
=====================================================
Detects yellow, blue, and rotten crates via ArUco markers on an
onboard robot camera, sorts them left-to-right, and publishes the
color combination as a comma-separated string on
``/vision/color_combo_actions`` (``std_msgs/String``).

Published format examples:
    ``y,b,y,b``   — 4 crates detected
    ``b,y``       — 2 crates detected

The node publishes immediately when the combo changes and also
republishes a stable unchanged combo at a fixed interval so
downstream nodes can require fresh observations.

Marker IDs:
    36 → 'b' (Blue)
    47 → 'y' (Yellow)
    41 → 'r' (Rotten)

ROS 2 Parameters:
    camera_index  (int, default 0)   — /dev/video index
    publish_rate  (float, default 5.0) — detection loop rate in Hz
    republish_interval_sec (float, default 0.5) — periodic resend when combo is unchanged
"""

import cv2
import numpy as np
import argparse
import sys
from typing import List, Dict
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


# ============================================================================
# CONFIGURATION
# ============================================================================

ARUCO_DICT_TYPE = cv2.aruco.DICT_4X4_50
BLUE_MARKER_ID = 36
YELLOW_MARKER_ID = 47
ROTTEN_MARKER_ID = 41

MARKER_COLORS: Dict[int, str] = {
    BLUE_MARKER_ID: 'b',
    YELLOW_MARKER_ID: 'y',
    ROTTEN_MARKER_ID: 'r',
}


# ============================================================================
# DETECTION LOGIC
# ============================================================================

def get_aruco_crates(frame: np.ndarray) -> List[Dict]:
    """
    Detect ArUco markers, filter for known crate IDs, calculate
    centers, and sort them from left to right.

    Returns:
        Sorted list of dicts with keys: id, color, cx, cy, corners.
    """
    aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT_TYPE)
    aruco_params = cv2.aruco.DetectorParameters()

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = cv2.aruco.detectMarkers(
        gray, aruco_dict, parameters=aruco_params
    )

    crates: List[Dict] = []

    if ids is not None:
        for i, marker_id in enumerate(ids.flatten()):
            marker_id = int(marker_id)
            if marker_id in MARKER_COLORS:
                marker_corners = corners[i][0]
                cx = int(np.mean(marker_corners[:, 0]))
                cy = int(np.mean(marker_corners[:, 1]))
                crates.append({
                    'id': marker_id,
                    'color': MARKER_COLORS[marker_id],
                    'cx': cx,
                    'cy': cy,
                    'corners': marker_corners,
                })

    crates.sort(key=lambda c: c['cx'])
    return crates


# ============================================================================
# ROS 2 NODE
# ============================================================================

class ColorComboDetectorNode(Node):
    """ROS 2 node that captures frames, detects ArUco crate markers,
    and publishes the left-to-right color combo string."""

    def __init__(self, camera_index_override: int = None):
        super().__init__('color_combo_detector')

        # Declare parameters
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('publish_rate', 5.0)
        self.declare_parameter('republish_interval_sec', 0.5)

        camera_index: int = self.get_parameter('camera_index').value
        if camera_index_override is not None:
            camera_index = int(camera_index_override)
        publish_rate: float = self.get_parameter('publish_rate').value
        republish_interval_sec: float = self.get_parameter('republish_interval_sec').value

        # Publisher
        self.combo_pub = self.create_publisher(
            String, '/vision/color_combo_actions', 10
        )

        # Open camera
        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            self.get_logger().error(
                f'Could not open camera {camera_index}'
            )
            raise RuntimeError(f'Camera {camera_index} unavailable')

        frame_w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        frame_h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.get_logger().info(
            f'Camera {camera_index} opened: {frame_w}x{frame_h}'
        )

        # State for change detection
        self._last_combo_str: str = ''
        self._last_publish_time_sec: float = 0.0
        self._republish_interval_sec: float = max(float(republish_interval_sec), 0.1)

        # Timer drives the detection loop
        period = 1.0 / max(publish_rate, 0.1)
        self.timer = self.create_timer(period, self._detect_and_publish)
        self.get_logger().info(
            f'Color combo detector running at {publish_rate:.1f} Hz '
            f'on /vision/color_combo_actions '
            f'(republish_interval={self._republish_interval_sec:.2f}s)'
        )

    # ------------------------------------------------------------------ #
    def _detect_and_publish(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('Failed to read frame from camera')
            return

        crates = get_aruco_crates(frame)
        combo_str = ','.join(c['color'] for c in crates)
        now_sec = time.monotonic()

        # Publish when changed, or periodically when unchanged but stable.
        should_publish = False
        combo_changed = False
        if combo_str:
            if combo_str != self._last_combo_str:
                should_publish = True
                combo_changed = True
            elif (now_sec - self._last_publish_time_sec) >= self._republish_interval_sec:
                should_publish = True

        if should_publish:
            msg = String()
            msg.data = combo_str
            self.combo_pub.publish(msg)
            if combo_changed:
                self.get_logger().info(f'Published combo: {combo_str}')
            else:
                self.get_logger().debug(f'Republished stable combo: {combo_str}')
            self._last_combo_str = combo_str
            self._last_publish_time_sec = now_sec

    # ------------------------------------------------------------------ #
    def destroy_node(self):
        if self.cap is not None and self.cap.isOpened():
            self.cap.release()
            self.get_logger().info('Camera released')
        super().destroy_node()


# ============================================================================
# ENTRY POINT
# ============================================================================

def main(args=None):
    cli_args = args if args is not None else sys.argv[1:]
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--camera-index', type=int, default=None)
    parsed_args, remaining_args = parser.parse_known_args(cli_args)

    rclpy.init(args=remaining_args)
    node = ColorComboDetectorNode(camera_index_override=parsed_args.camera_index)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down color combo detector')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()