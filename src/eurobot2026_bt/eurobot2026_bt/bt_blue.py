#!/usr/bin/env python3
"""
Simple Behavior Tree for ArUco Navigation with Real-time Replanning
This script implements a behavior tree for the yellow side of Eurobot 2026, focusing on ArUco-based navigation and mechanism control. The tree handles initialization, navigation through a sequence of waypoints, and execution of mechanism actions at specific points.
hbaieb's strategy"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
import py_trees
from py_trees.composites import Sequence, Selector, Parallel
from py_trees.decorators import FailureIsRunning
from py_trees.behaviour import Behaviour
from py_trees.common import Status
import json
import time


from ros_custom_messages.msg import (
    MasterNavigationMessage,
    MasterAcknowledgeSignal,
    MasterStopSignal,
    MasterResetSignal,
    NavigatorNavigationMessage,
)
from std_msgs.msg import Bool, String


class Blackboard:
    """Shared data storage for the behavior tree"""
    def __init__(self):
        self.current_navigator_state = 0  # STM32 navigator state
        self.current_robot_x = 0.0
        self.current_robot_y = 0.0
        self.current_robot_angle = 0.0
        self.target_aruco = None  # Currently targeted ArUco position (x, y)
        self.init_done = False
        self.jack_state = False  # state of the jack signal
        self.mechanism_connected = True  # Set to True when ESP32 mechanism is connected
        
        # Static point sequence (positions in meters, angle in degrees, isforward flag)
        self.point_list = [
            # --- INITIAL APPROACH ---
            (2.400, 0.550, 180, True),     # [0] Mirror of yellow [0]

            # --- TRANSITION TO PICKUP 1 ---
            (1.900, 0.550, 270, True),      # [1] Mirror of yellow [1]

            # --- PICKUP 1 ---
            (1.900, 0.420, 270, True),     # [2] Mirror of yellow [3]

            # ---cursor down ---
            (1.500, 0.225, 180, True),     # [3] Mirror of yellow [3]

            # --- CURSOR TRANSPORT PHASE ---
            (2.300, 0.225, 180, False), # [4] Mirror of yellow [7]

            # --- DROP 1 (FIRST Pantry) ---
            (2.262, 0.42, 270, False),  # [5] Mirror of yellow [8]

            # --- TRANSITION TO PICKUP 2 ---
            #(2.300, 0.4, 0, False),      # [6] Mirror of yellow [9]

            # --- PICKUP 2 ---
            (2.580, 0.4, 0, True),    # [6] Mirror of yellow [10]

            # --- DROP 2  (Second Pantry)---
            (2.625, 0.8, 0, True),     # [7] Intermediate alignment point (no mechanism action)

            # --- lineup after DROP 2  (Second Pantry)---
            (2.500, 0.8, 0, True),     # [8] Intermediate alignment point (no mechanism action)

            # --- transition to PICKUP 3 ---
            (2.500, 1.200, 0, True),    # [9] Pickup zone 3 → pick up 4 crates

            # --- PICKUP 3 ---
            (2.620, 1.200, 0, True),    # [10] Pickup zone 3 → pick up 4 crates

            # --- FINAL DROP (Nest) ---
            (2.6, 1.55, 90, True),    # [11] Mirror of yellow [11]

            # --- advance to enter the nest fully
            (2.6, 1.687, 90, True)
        ]
        
        # Action map: defines which ESP32 mechanism sequence to execute at each waypoint
        # Actions are executed AFTER arrival at waypoint
        # Available ESP32 sequences (sent via CAN ID 0x100):
        #   'seq_pickup1_fwd_pickup2'     (0x20): Bwd → P1(store) → Fwd → P2(hold)
        #   'seq_fwd_pickup1_bwd_pickup2' (0x21): Fwd → P1(store) → Bwd → P2(hold)
        #   'seq_3_both_normal'           (0x22): Bwd → D1 → Fwd → D2 (Both Flat)
        #   'seq_3_both_inverse'          (0x23): Bwd → D1 → Fwd → D2 (Both Dump)
        #   'seq_3_mixed_n1_i2'           (0x24): Bwd → D1 → Fwd → D2 (Int1:Flat, Int2:Dump)
        #   'seq_3_mixed_i1_n2'           (0x25): Bwd → D1 → Fwd → D2 (Int1:Dump, Int2:Flat)
        #   'cursor_init_pos'             (0x29): Cursor init position
        #   'cursor_blue_down'            (0x30): Activate blue cursor
        #   'cursor_yellow_down'          (0x31): Activate yellow cursor
        #   'stepper_fwd'                 (0x28): Stepper forward
        #   'init_pos'                    (0xFF): Initialize all subsystems
        self.action_map = {
            # --- CURSOR PHASE ---
            3: 'cursor_blue_down',
            4: 'cursor_init_pos',

            # --- PICKUP 3 ---
            10: 'seq_pickup1_fwd_pickup2',

            # --- DROP 3 ---
            11: 'seq_3_both_normal',
        }

        # Non-blocking mechanism trigger while robot is navigating.
        # This sends exactly one known command at selected waypoint indices,
        # without STOP signal and without waiting for /mechanism/action_completed.
        self.non_blocking_action_name = 'stepper_fwd'
        self.non_blocking_action_points = set()
        self.non_blocking_action_sent_points = set()
        
        self.current_point_index = 0  # Track which point we're navigating to
        self.all_points_done = False  # Flag to indicate all points completed
        self.navigation_started = False  # Track if STM32 acknowledged navigation (state 2/3 seen)
        self.waypoint_arrived = False  # True once current waypoint is reached (before mechanism action)
        self.executing_waypoint_action = False  # True while ExecuteWaypointAction owns current waypoint
        self.mechanism_action_completed = False  # Track mechanism action completion from ESP32

        # Lidar
        self.enemy_nearby = False
        self.paused_by_enemy = False
        self.last_nav_command = None  # (x_mm, y_mm, theta_deg, isforward)
        self.enemy_last_seen_time = None
        self.enemy_resume_timeout_sec = 1.0
        self.last_nav_send_time = None
        self.last_nav_sent_point_index = None
        self.nav_command_sent_points = set()

        # Dynamic vision payload cache
        self.vision_latest_combo = None
        self.vision_latest_combo_seq = 0
        self.vision_last_used_combo_seq_by_point = {}
        self.vision_arrival_combo_seq_by_point = {}
        self.pickup_combo_for_drop_point = {}
        self.skip_mechanism_points = set()
        self.action_progress_by_point = {}
        self.resolved_action_name_by_point = {}

        # Waypoints that compute their mechanism action from the latest vision combo.
        # Value is the resolver mode used at that point: 'pickup' or 'drop'.
        self.vision_action_mode_by_point = {
            2: 'pickup',
            5: 'drop',
            6: 'pickup',
            7: 'drop',
        }

        # If pickup combo is missing/invalid after timeout, skip its paired drop action.
        self.pickup_to_drop_point = {
            2: 5,
            6: 7,
        }

        # Points requiring a fresh valid combo after arrival before executing action.
        self.vision_required_action_points = {2, 7}
        self.vision_combo_wait_timeout_sec = 2.0


class SimpleArucoBTNode(Node):
    """ROS 2 Node that runs the Behavior Tree"""
    
    def __init__(self):
        super().__init__('simple_aruco_bt_node')
        
        # Initialize blackboard
        self.blackboard = Blackboard()
        
        # Publishers for STM32 communication
        self.nav_pub = self.create_publisher(
            MasterNavigationMessage, '/ros_can_interface/master_nav', 10
        )
        self.ack_pub = self.create_publisher(
            MasterAcknowledgeSignal, '/ros_can_interface/master_acknowledge', 10
        )
        self.reset_pub = self.create_publisher(
            MasterResetSignal, '/ros_can_interface/master_reset', 10
        )
        self.stop_pub = self.create_publisher(
            MasterStopSignal, '/ros_can_interface/stop_signal', 10
        )
        self.mechanism_action_pub = self.create_publisher(
            String, '/mechanism/action_command', 10
        )
        
        # Subscribers
        self.navigator_state_sub = self.create_subscription(
            NavigatorNavigationMessage,
            'ros_can_interface/navigator_nav',
            self.navigator_state_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        )

        # Subscribe to both relative and absolute names to avoid namespace-related misses.
        self.jack_state_sub = self.create_subscription(Bool, 'jack_signal', self.jack_signal_callback, 10)
        self.jack_state_sub_abs = self.create_subscription(Bool, '/jack_signal', self.jack_signal_callback, 10)
        
        # Subscriber for mechanism action completion from ESP32
        self.mechanism_status_sub = self.create_subscription(
            Bool,
            '/mechanism/action_completed',
            self.mechanism_completion_callback,
            10
        )

        # Lidar enemy proximity status (integration in navigation phase is pending)
        self.enemy_nearby_sub = self.create_subscription(
            Bool,
            '/lidar/enemy_nearby',
            self.enemy_nearby_callback,
            10
        )

        # Vision payload with detected color combinations and dynamic action overrides.
        self.vision_combo_sub = self.create_subscription(
            String,
            '/vision/color_combo_actions',
            self.vision_combo_callback,
            10
        )

        self._last_logged_jack_state = None
        
        self.get_logger().info('BT Node initialized (Blue side)')
        
    def navigator_state_callback(self, msg):
        """Update navigator state from STM32"""

        self.blackboard.current_navigator_state = msg.nav_current_state
        self.blackboard.current_robot_x = msg.nav_current_x
        self.blackboard.current_robot_y = msg.nav_current_y
        self.blackboard.current_robot_angle = msg.nav_current_angle

    def jack_signal_callback(self, msg):
        """Receive jack signal state"""
        self.blackboard.jack_state = msg.data

    def send_reset_signal(self):
        """Send reset signal to STM32"""
        reset_msg = MasterResetSignal()
        reset_msg.master_reset_signal = True
        self.reset_pub.publish(reset_msg)
        self.get_logger().warn('🔄 Reset signal sent to STM32')
    
    def send_stop_signal(self):
        """Send stop signal to STM32"""
        stop_msg = MasterStopSignal()
        stop_msg.stop_signal_state = True
        self.stop_pub.publish(stop_msg)
        self.get_logger().warn('🛑 Stop signal sent to STM32')
    
    def send_acknowledge_signal(self):
        """Send acknowledge signal to STM32"""
        ack_msg = MasterAcknowledgeSignal()
        ack_msg.master_acknowledge_signal = True
        self.ack_pub.publish(ack_msg)
        self.get_logger().debug('ACK sent to STM32')
    
    def send_navigation_command(self, target_x, target_y, target_angle=0.0, isforward=True):
        """Send navigation command to STM32"""
        nav_msg = MasterNavigationMessage()
        nav_msg.nav_target_x = float(target_x)
        nav_msg.nav_target_y = float(target_y)
        nav_msg.nav_target_angle = float(target_angle)
        nav_msg.nav_is_forward = isforward
        nav_msg.nav_linear_velocity_choice = 1  # Medium speed
        nav_msg.nav_angular_velocity_choice = 1
        nav_msg.nav_linear_acceleration_choice = 1
        nav_msg.nav_angular_acceleration_choice = 1
        nav_msg.nav_is_with_platforms = False
        self.nav_pub.publish(nav_msg)
        self.blackboard.last_nav_send_time = time.monotonic()
        self.get_logger().debug(f'Nav command sent: ({target_x}, {target_y})')
    
    def mechanism_completion_callback(self, msg):
        """Callback for mechanism action completion status from ESP32"""
        self.blackboard.mechanism_action_completed = msg.data
        status_str = "✅ SUCCESS" if msg.data else "⚠️ TIMEOUT/ERROR"
        self.get_logger().info(f'Mechanism action completed: {status_str}')

    def enemy_nearby_callback(self, msg):
        """Receive lidar enemy proximity status for future BT safety handling."""
        self.blackboard.enemy_nearby = msg.data

    def normalize_combo(self, combo_value):
        """Normalize combo payload into 4 tokens among y/b/u."""
        if isinstance(combo_value, str):
            tokens = [token.strip().lower() for token in combo_value.split(',') if token.strip()]
        elif isinstance(combo_value, (list, tuple)):
            tokens = [str(token).strip().lower() for token in combo_value if str(token).strip()]
        else:
            tokens = []

        normalized = []
        for token in tokens[:4]:
            if token in ('y', 'yellow'):
                normalized.append('y')
            elif token in ('b', 'blue'):
                normalized.append('b')
            else:
                normalized.append('u')

        while len(normalized) < 4:
            normalized.append('u')

        return normalized

    def resolve_pickup_action_from_combo(self, combo):
        """Resolve pickup mechanism action from normalized color combo."""
        combo_key = ','.join(combo)
        mapping = {
            'y,b,y,b': 'seq_fwd_pickup1_bwd_pickup2',
            'b,y,b,y': 'seq_pickup1_fwd_pickup2',
            'y,y,b,b': 'seq_pickup1_fwd_pickup2',
            'b,b,y,y': 'seq_pickup1_fwd_pickup2',
            'y,b,b,y': 'seq_pickup1_fwd_pickup2',
            'b,y,y,b': 'seq_pickup1_fwd_pickup2',
        }
        return mapping.get(combo_key, 'seq_pickup1_fwd_pickup2')

    def is_valid_combo_for_mode(self, combo, mode):
        """Check whether combo is valid for resolver mode."""
        combo_key = ','.join(combo)
        pickup_keys = {
            'y,b,y,b',
            'b,y,b,y',
            'y,y,b,b',
            'b,b,y,y',
            'y,b,b,y',
            'b,y,y,b',
        }
        if mode == 'pickup':
            return combo_key in pickup_keys
        return combo_key in pickup_keys

    def resolve_drop_action_from_combo(self, combo):
        """Resolve drop mechanism action from normalized color combo."""
        combo_key = ','.join(combo)
        mapping = {
            'y,b,y,b': 'seq_3_both_inverse',
            'b,y,b,y': 'seq_3_both_inverse',
            'y,y,b,b': 'seq_3_mixed_n1_i2',
            'b,b,y,y': 'seq_3_mixed_i1_n2',
            'y,b,b,y': 'seq_3_mixed_i1_n2',
            'b,y,y,b': 'seq_3_mixed_n1_i2',
        }
        return mapping.get(combo_key, 'seq_3_mixed_n1_i2')

    def vision_combo_callback(self, msg):
        """Cache the latest vision combination for per-waypoint action resolution."""
        raw_data = msg.data.strip()

        if not raw_data:
            return

        # Support plain payloads like "y,b,y,b" or single-token values.
        if raw_data[0] not in '{[':
            combo = self.normalize_combo(raw_data)
            self.blackboard.vision_latest_combo = combo
            self.blackboard.vision_latest_combo_seq += 1
            self.get_logger().debug(f'Vision combo received: {combo}')
            return

        try:
            payload = json.loads(raw_data)
        except json.JSONDecodeError:
            # Ignore malformed payloads quietly to avoid flooding logs.
            return

        combo_value = None
        if isinstance(payload, dict):
            combo_value = payload.get('combo', payload.get('combination', payload.get('colors')))
        elif isinstance(payload, list):
            combo_value = payload

        if combo_value is None:
            # Ignore non-combo payload variants quietly.
            return

        combo = self.normalize_combo(combo_value)
        self.blackboard.vision_latest_combo = combo
        self.blackboard.vision_latest_combo_seq += 1
        self.get_logger().debug(f'Vision combo received: {combo}')
    
    def send_mechanism_action(self, action_name):
        """Send mechanism action command"""
        action_msg = String()
        action_msg.data = action_name
        self.mechanism_action_pub.publish(action_msg)
        self.get_logger().info(f'🤖 Mechanism action sent: {action_name}')


# ============================================================================
# Behavior Tree Node Classes
# ============================================================================

class WaitForNavigatorInit(Behaviour):
    """Wait for navigator to be in init state (state == 8)"""
    
    def __init__(self, name, ros_node):
        super().__init__(name)
        self.ros_node = ros_node
        self.blackboard = ros_node.blackboard
        

    def update(self):
        state = self.blackboard.current_navigator_state
        self.ros_node.get_logger().debug(f'WaitForNavigatorInit: state={state}')

        self.ros_node.send_acknowledge_signal()
        time.sleep(0.01)

        if state == 8:
            self.ros_node.get_logger().info('Navigator initialized (state 8)')
            return Status.SUCCESS
        return Status.RUNNING

class CheckNavigatorReady(Behaviour): #to be changed to init
    """Check if navigator is ready (state == 1)"""
    
    def __init__(self, name, ros_node):
        super().__init__(name)
        self.ros_node = ros_node
        self.blackboard = ros_node.blackboard
        self.sent = False
        self.last_init_nav_send_time = None
        self.init_nav_resend_timeout_sec = 2.0
        
    def initialise(self):
        # Keep state to allow resend timeout while this behavior remains active.
        pass

    def update(self):
        state = self.blackboard.current_navigator_state

        # While still in state 8, send INIT nav once then retry periodically.
        if state == 8:
            now = time.monotonic()
            should_send = (
                not self.sent
                or self.last_init_nav_send_time is None
                or (now - self.last_init_nav_send_time) >= self.init_nav_resend_timeout_sec
            )

            if should_send:
                self.ros_node.send_acknowledge_signal()
                #self.ros_node.send_navigation_command(2650, 1750, 270)
                self.ros_node.send_navigation_command(2600, 1100, 270)
                self.sent = True
                self.last_init_nav_send_time = now

                self.ros_node.get_logger().info(
                    'Init nav command sent (state 8 retry logic active)'
                )

            return Status.RUNNING

        # Navigator ready → success
        if state == 1 and self.sent:
            self.ros_node.get_logger().info('Navigator ready (state 1)')
            return Status.SUCCESS

        # Handle error state
        if state == 9:
            self.ros_node.get_logger().warn('⚠️ Navigator error (state 9), sending reset')
            self.ros_node.send_reset_signal()
            self.ros_node.send_acknowledge_signal()
            return Status.RUNNING

        # Handle "needs ACK" state
        if state == 3:
            self.ros_node.send_acknowledge_signal()
            return Status.RUNNING

        # Default: keep waiting
        return Status.RUNNING
        
    

class WaitForSignal(Behaviour):
    def __init__(self, name, ros_node):
        super().__init__(name)
        self.ros_node = ros_node
        self.blackboard = ros_node.blackboard
    
    def update(self):
        self.ros_node.get_logger().info('waiting for jack signal')
        if self.blackboard.jack_state == True:  # TODO: change to self.blackboard.jack_state for production!
            self.ros_node.get_logger().info('✅ Jack signal received')
            self.blackboard.init_done = True
            return Status.SUCCESS
        return Status.RUNNING


class LidarSafetyMonitor(Behaviour):
    """Continuously monitors enemy proximity and handles STOP/RESUME signaling."""

    def __init__(self, name, ros_node):
        super().__init__(name)
        self.ros_node = ros_node
        self.blackboard = ros_node.blackboard
        self.prev_enemy_nearby = False
        self.stop_sent = False
        self.resume_sent = False
        self.enemy_cleared_time = None
        self.last_resume_time = None
        self.resume_cooldown_sec = 1.0
        self.nav_resend_min_interval_sec = 0.5

    def initialise(self):
        # Keep monitor state across ticks; no reset on initialise.
        pass

    def update(self):
        enemy_nearby = self.blackboard.enemy_nearby
        navigator_state = self.blackboard.current_navigator_state
        now = time.monotonic()

        # Rising edge: enemy newly detected.
        if enemy_nearby and not self.prev_enemy_nearby:
            self.ros_node.get_logger().warn('🚨 Enemy detected by lidar')

        if enemy_nearby:
            self.blackboard.enemy_last_seen_time = now
            self.enemy_cleared_time = None

            # Avoid interfering with mechanism sequence while STM32 is in STOP state for action handling.
            if navigator_state == 7:
                self.prev_enemy_nearby = enemy_nearby
                return Status.RUNNING

            if not self.blackboard.paused_by_enemy and not self.stop_sent:
                self.ros_node.send_stop_signal()
                self.blackboard.paused_by_enemy = True
                self.stop_sent = True
                self.resume_sent = False
                self.ros_node.get_logger().warn('🛑 Lidar safety STOP sent')

            self.prev_enemy_nearby = enemy_nearby
            return Status.RUNNING

        # Falling edge: enemy no longer detected.
        if not enemy_nearby and self.prev_enemy_nearby:
            self.ros_node.get_logger().info('🟢 Enemy cleared by lidar, waiting debounce')
            self.ros_node.send_acknowledge_signal()

        if self.blackboard.paused_by_enemy:
            if self.enemy_cleared_time is None:
                self.enemy_cleared_time = now

            debounce_sec = max(0.0, float(self.blackboard.enemy_resume_timeout_sec))
            if now - self.enemy_cleared_time >= debounce_sec and not self.resume_sent:
                if self.last_resume_time is not None:
                    if now - self.last_resume_time < self.resume_cooldown_sec:
                        self.prev_enemy_nearby = enemy_nearby
                        return Status.RUNNING

                self.ros_node.send_acknowledge_signal()

                recent_nav_send = (
                    self.blackboard.last_nav_send_time is not None
                    and (now - self.blackboard.last_nav_send_time) < self.nav_resend_min_interval_sec
                )

                should_resend_nav = (
                    self.blackboard.last_nav_command is not None
                    and not self.blackboard.waypoint_arrived
                    and not self.blackboard.all_points_done
                    and navigator_state == 1
                    and not recent_nav_send
                )

                if should_resend_nav:
                    target_x_mm, target_y_mm, target_theta, isforward = self.blackboard.last_nav_command
                    self.ros_node.send_navigation_command(
                        target_x_mm,
                        target_y_mm,
                        target_theta,
                        isforward,
                    )
                    self.ros_node.get_logger().info(
                        f'▶️ Lidar safety resume nav: ({target_x_mm:.1f}, {target_y_mm:.1f}, θ={target_theta:.1f}, fwd={isforward})'
                    )
                else:
                    self.ros_node.get_logger().info(
                        'ℹ️ Lidar safety resume ACK sent without nav resend '
                        '(robot already at waypoint or mission complete)'
                    )

                self.blackboard.paused_by_enemy = False
                self.stop_sent = False
                self.resume_sent = True
                self.enemy_cleared_time = None
                self.last_resume_time = now
                self.ros_node.get_logger().info('✅ Lidar safety resume ACK sent')

        self.prev_enemy_nearby = enemy_nearby
        return Status.RUNNING


class PauseNavigationWhenEnemy(Behaviour):
    """Gate node that pauses navigation subtree while enemy stop is active."""

    def __init__(self, name, ros_node):
        super().__init__(name)
        self.ros_node = ros_node
        self.blackboard = ros_node.blackboard
        self._was_paused = False

    def update(self):
        paused = self.blackboard.enemy_nearby #or self.blackboard.paused_by_enemy

        # Do not freeze the waypoint action state machine while a mechanism action
        # is being executed/completed at an already reached waypoint.
        if self.blackboard.executing_waypoint_action:
            self._was_paused = False
            return Status.FAILURE

        # RUNNING here causes parent Selector to short-circuit and not tick navigation subtree.
        if paused:
            if not self._was_paused:
                self.ros_node.get_logger().info('nav currently paused (lidar)')
                self._was_paused = True
            return Status.RUNNING

        if self._was_paused:
            self.ros_node.get_logger().info('nav pause released (lidar)')
            self._was_paused = False
        return Status.FAILURE



class SendNavigationOrder(Behaviour):
    """Send navigation command to current point in the static sequence"""
    
    def __init__(self, name, ros_node):
        super().__init__(name)
        self.ros_node = ros_node
        self.sent = False
        self.blackboard = ros_node.blackboard
        
    def initialise(self):
        # Preserve "already sent" state across INVALID->RUNNING transitions (e.g. lidar pause gate).
        current_idx = self.blackboard.current_point_index
        self.sent = current_idx in self.blackboard.nav_command_sent_points
        
    def update(self):
        state = self.blackboard.current_navigator_state
        
        if not self.sent:
            # Check if we have completed all points
            if self.blackboard.current_point_index >= len(self.blackboard.point_list):
                # All points done
                self.blackboard.all_points_done = True
                return Status.SUCCESS
            
            # Reset navigation_started flag for new waypoint
            self.blackboard.navigation_started = False
            self.blackboard.waypoint_arrived = False
            
            # Get current point from the static list (x, y, theta, isforward)
            point_idx = self.blackboard.current_point_index
            target_x, target_y, target_theta, isforward = self.blackboard.point_list[point_idx]
            
            # Convert meters to millimeters
            target_x_mm = target_x * 1000
            target_y_mm = target_y * 1000
            
            # Send with angle and forward flag: send_navigation_command(x, y, theta, isforward)
            self.blackboard.last_nav_command = (
                target_x_mm,
                target_y_mm,
                target_theta,
                isforward,
            )
            self.ros_node.send_navigation_command(target_x_mm, target_y_mm, target_theta, isforward)
            self.blackboard.nav_command_sent_points.add(point_idx)
            self.blackboard.last_nav_sent_point_index = point_idx

            # Optional fire-and-forget mechanism action at known points.
            # This path intentionally does not send STOP and does not block navigation.
            nb_action = self.blackboard.non_blocking_action_name
            if (
                self.blackboard.mechanism_connected
                and nb_action
                and point_idx in self.blackboard.non_blocking_action_points
                and point_idx not in self.blackboard.non_blocking_action_sent_points
            ):
                if point_idx in self.blackboard.action_map:
                    self.ros_node.get_logger().warn(
                        f'⚠️ Point {point_idx}: both blocking and non-blocking actions configured'
                    )
                self.ros_node.send_mechanism_action(nb_action)
                self.blackboard.non_blocking_action_sent_points.add(point_idx)
                self.ros_node.get_logger().info(
                    f'⚡ Non-blocking mechanism action sent at point {point_idx}: "{nb_action}"'
                )

            self.sent = True
            
            self.ros_node.get_logger().info(
                f'🎯 Nav command sent for point {point_idx}/{len(self.blackboard.point_list)-1}: '
                f'({target_x:.2f}, {target_y:.2f}, θ={target_theta:.2f}°, fwd={isforward})'
            )
        
        # Wait for navigator to acknowledge and start moving (state 2 or 3)
        if state in [2, 3]:
            # Mark navigation as started in blackboard so WaitForDestination knows
            self.blackboard.navigation_started = True
            self.ros_node.get_logger().info(
                f'✓ STM32 acknowledged point {self.blackboard.current_point_index} (state {state})'
            )
            return Status.SUCCESS
        
        # If state is 1 and we already sent the command, pass through to WaitForDestination
        if state == 1 and self.sent:
            return Status.SUCCESS
        
        return Status.RUNNING


class WaitForDestination(Behaviour):
    """Wait until robot reaches destination and move to next point"""
    
    def __init__(self, name, ros_node):
        super().__init__(name)
        self.ros_node = ros_node
        self.blackboard = ros_node.blackboard
        
    def initialise(self):
        # navigation_started is now in blackboard, set by SendNavigationOrder
        pass
        
    def update(self):
        state = self.blackboard.current_navigator_state
        
        # Check for error states
        if state in [9, 10]:  # Blockage detected
            self.ros_node.get_logger().warn('⚠️ Blockage detected - sending reset signal')
            self.ros_node.send_reset_signal()
            return Status.RUNNING  # Stay in RUNNING until blockage clears
        
        # Also track state 2/3 here as backup (in case we miss it in SendNavigationOrder)
        if state in [2, 3]:
            self.blackboard.navigation_started = True
        
        if state == 3:  # Navigator busy, requires ACK
            self.ros_node.send_acknowledge_signal()
            return Status.RUNNING
        
        if state == 2:  # Navigator busy
            return Status.RUNNING
        
        # Only process state 1 as "arrived" if navigation actually started.
        # Keep this idempotent so lidar pause/resume interruptions do not re-ack
        # and re-log the same waypoint repeatedly.
        if state == 1 and self.blackboard.navigation_started:
            current_idx = self.blackboard.current_point_index
            if not self.blackboard.waypoint_arrived:
                self.blackboard.waypoint_arrived = True
                self.blackboard.vision_arrival_combo_seq_by_point[current_idx] = (
                    self.blackboard.vision_latest_combo_seq
                )
                self.ros_node.get_logger().info(
                    f'✅ Reached point {current_idx}/{len(self.blackboard.point_list)-1}'
                )

                # Send ACK only once for this waypoint arrival.
                self.ros_node.send_acknowledge_signal()
            
            # Return SUCCESS - the next behavior (ExecuteWaypointAction) will handle post-arrival action
            return Status.SUCCESS
            
        # State 1 but navigation hasn't started yet - wait for STM32 to process command
        return Status.RUNNING


class ExecuteWaypointAction(Behaviour):
    """Execute mechanism action associated with current waypoint (if any)"""
    
    def __init__(self, name, ros_node):
        super().__init__(name)
        self.ros_node = ros_node
        self.blackboard = ros_node.blackboard
        self.stop_sent = False
        self.stop_acked = False
        self.action_sent = False
        self._cached_action_name = None  # Lock action once resolved
        self._vision_wait_started_at = None
    
    def initialise(self):
        """Restore or reset per-point execution state when behavior starts."""
        current_idx = self.blackboard.current_point_index
        self.blackboard.executing_waypoint_action = True
        progress = self.blackboard.action_progress_by_point.get(current_idx)

        if progress is None:
            self.stop_sent = False
            self.stop_acked = False
            self.action_sent = False
        else:
            self.stop_sent = progress.get('stop_sent', False)
            self.stop_acked = progress.get('stop_acked', False)
            self.action_sent = progress.get('action_sent', False)

        self._cached_action_name = self.blackboard.resolved_action_name_by_point.get(current_idx)
        self._vision_wait_started_at = None

    def _save_progress(self, point_idx):
        self.blackboard.action_progress_by_point[point_idx] = {
            'stop_sent': self.stop_sent,
            'stop_acked': self.stop_acked,
            'action_sent': self.action_sent,
        }
    
    def update(self):
        current_idx = self.blackboard.current_point_index
        state = self.blackboard.current_navigator_state
        
        # Use cached action if already resolved (prevents mid-sequence combo changes)
        if self._cached_action_name is not None:
            action_name = self._cached_action_name
        else:
            if current_idx in self.blackboard.skip_mechanism_points:
                self.blackboard.skip_mechanism_points.discard(current_idx)
                action_name = None
                self.ros_node.get_logger().info(
                    f'📍 Point {current_idx}: Skipping mechanism action due to pickup vision timeout'
                )
                self._cached_action_name = action_name
            else:
            # Check if there's an action defined for this waypoint
                action_name = self.blackboard.action_map.get(current_idx, None)

            # Vision-driven action override at selected waypoints.
                vision_mode = self.blackboard.vision_action_mode_by_point.get(current_idx)
                if vision_mode is not None:
                    # For drop points paired with a pickup, reuse the combo saved at pickup.
                    paired_pickup_idx = None
                    for pickup_idx, drop_idx in self.blackboard.pickup_to_drop_point.items():
                        if drop_idx == current_idx:
                            paired_pickup_idx = pickup_idx
                            break

                    if vision_mode == 'drop' and paired_pickup_idx is not None:
                        combo = self.blackboard.pickup_combo_for_drop_point.get(current_idx)
                        if combo is None:
                            self.ros_node.get_logger().warn(
                                f'⚠️ Point {current_idx}: no stored pickup combo, skipping drop action'
                            )
                            action_name = None
                        else:
                            action_name = self.ros_node.resolve_drop_action_from_combo(combo)
                            self.ros_node.get_logger().info(
                                f'👁️ Point {current_idx}: reusing pickup combo {combo} -> action "{action_name}"'
                            )
                    else:
                        combo = self.blackboard.vision_latest_combo
                        combo_seq = self.blackboard.vision_latest_combo_seq
                        arrival_seq = self.blackboard.vision_arrival_combo_seq_by_point.get(
                            current_idx,
                            0,
                        )
                        requires_fresh_vision = current_idx in self.blackboard.vision_required_action_points
                        has_fresh_combo = combo is not None and combo_seq > arrival_seq
                        has_valid_combo = (
                            combo is not None and self.ros_node.is_valid_combo_for_mode(combo, vision_mode)
                        )

                        if requires_fresh_vision and (not has_fresh_combo or not has_valid_combo):
                            now = time.monotonic()
                            if self._vision_wait_started_at is None:
                                self._vision_wait_started_at = now

                            elapsed = now - self._vision_wait_started_at
                            if elapsed < self.blackboard.vision_combo_wait_timeout_sec:
                                self.ros_node.get_logger().info(
                                    f'👁️ Point {current_idx}: waiting for valid vision combo ({elapsed:.1f}s)'
                                )
                                return Status.RUNNING

                            # Timeout: skip this pickup action and skip associated drop action.
                            self.ros_node.get_logger().warn(
                                f'⚠️ Point {current_idx}: no valid combo within '
                                f'{self.blackboard.vision_combo_wait_timeout_sec:.1f}s, skipping pickup action'
                            )
                            if vision_mode == 'pickup':
                                drop_idx = self.blackboard.pickup_to_drop_point.get(current_idx)
                                if drop_idx is not None:
                                    self.blackboard.pickup_combo_for_drop_point.pop(drop_idx, None)
                                    self.blackboard.skip_mechanism_points.add(drop_idx)
                                    self.ros_node.get_logger().warn(
                                        f'⚠️ Will also skip associated drop action at point {drop_idx}'
                                    )
                            action_name = None
                        elif combo is None:
                            self.ros_node.get_logger().warn(
                                f'⚠️ Point {current_idx}: no vision combo, fallback to static action map'
                            )
                        else:
                            self._vision_wait_started_at = None
                            if vision_mode == 'pickup':
                                action_name = self.ros_node.resolve_pickup_action_from_combo(combo)
                                drop_idx = self.blackboard.pickup_to_drop_point.get(current_idx)
                                if drop_idx is not None:
                                    self.blackboard.pickup_combo_for_drop_point[drop_idx] = list(combo)
                            else:
                                action_name = self.ros_node.resolve_drop_action_from_combo(combo)

                            self.blackboard.vision_last_used_combo_seq_by_point[current_idx] = combo_seq
                            self.ros_node.get_logger().info(
                                f'👁️ Point {current_idx}: vision combo {combo} -> action "{action_name}"'
                            )

                # Cache the resolved action so it won't change on subsequent ticks
                self._cached_action_name = action_name
                self.blackboard.resolved_action_name_by_point[current_idx] = action_name
        
        # No action for this waypoint - skip to incrementing point index
        if action_name is None:
            self.ros_node.get_logger().info(f'📍 Point {current_idx}: No mechanism action')
        # Mechanism disconnected - skip all mechanism actions
        elif not self.blackboard.mechanism_connected:
            self.ros_node.get_logger().info(f'⚠️ Point {current_idx}: Mechanism disconnected, skipping action "{action_name}"')
        else:
            # Step 1: Send STOP signal to prevent STM32 from compensating during mechanism movement
            if not self.stop_sent:
                self.ros_node.get_logger().info(f'🛑 Point {current_idx}: Sending STOP signal before mechanism action')
                self.ros_node.send_stop_signal()
                self.stop_sent = True
                self._save_progress(current_idx)
                return Status.RUNNING

            # Step 2: Wait for STM32 to enter STOP state (state 7)
            if not self.stop_acked and state != 7:
                self.ros_node.get_logger().debug(f'⏳ Waiting for STOP state (current: {state})')
                return Status.RUNNING

            # Step 3: Send mechanism action command
            if not self.action_sent:
                # Reset completion flag right before sending to guard against stale True
                # from a non-blocking action that completed between initialise() and now.
                self.blackboard.mechanism_action_completed = False
                self.ros_node.get_logger().info(f'🎯 Point {current_idx}: Executing action "{action_name}"')
                self.ros_node.send_mechanism_action(action_name)
                self.action_sent = True
                self._save_progress(current_idx)
                return Status.RUNNING

            # Step 4: Wait for completion feedback from ESP32
            if not self.blackboard.mechanism_action_completed:
                # Still waiting for action to complete
                return Status.RUNNING

            # Step 5: Send ACK to transition from state 7 back to state 1
            if not self.stop_acked and state == 7:
                self.ros_node.get_logger().info(f'✅ STOP state reached (7), sending ACK to return to ready')
                self.ros_node.send_acknowledge_signal()
                self.stop_acked = True
                self._save_progress(current_idx)
                return Status.RUNNING
            self.ros_node.get_logger().info(f'✅ Point {current_idx}: Action "{action_name}" completed')

        self.blackboard.action_progress_by_point.pop(current_idx, None)
        self.blackboard.resolved_action_name_by_point.pop(current_idx, None)
        self.blackboard.executing_waypoint_action = False
        
        # Action completed (or no action needed) - move to next point
        self.blackboard.current_point_index += 1
        
        # Check if all points are done
        if self.blackboard.current_point_index >= len(self.blackboard.point_list):
            self.blackboard.all_points_done = True
            self.ros_node.get_logger().info('🏁 All points in sequence completed!')
            return Status.SUCCESS
        else:
            self.ros_node.get_logger().info(
                f'📍 Moving to next point {self.blackboard.current_point_index}'
            )
            return Status.FAILURE  # Return FAILURE to loop back to SendNavigationOrder


class CheckAllPointsDone(Behaviour):
    """Check if all points are completed - if so, send STOP and complete mission"""
    
    def __init__(self, name, ros_node):
        super().__init__(name)
        self.ros_node = ros_node
        self.blackboard = ros_node.blackboard
        self.stop_sent = False
    
    def update(self):
        if self.blackboard.all_points_done:
            if not self.stop_sent:
                self.ros_node.get_logger().info('🏁 Mission complete - sending STOP signal')
                self.ros_node.send_stop_signal()
                self.stop_sent = True
            return Status.SUCCESS
        # Return FAILURE so Selector tries next child (the navigation loop)
        return Status.FAILURE


# ============================================================================
# Behavior Tree Construction
# ============================================================================

def create_behavior_tree(ros_node):
    """Create and return the behavior tree structure"""
    
    # Root sequence - with memory so it doesn't restart from beginning
    root = Sequence(name="Root", memory=True)
    
    # Initialization phase - with memory so it remembers progress through init steps
    init_sequence = Sequence(name="Initialization", memory=True)
    init_sequence.add_children([
        WaitForNavigatorInit("WaitForNavigatorInit", ros_node),
        CheckNavigatorReady("CheckNavigatorReady", ros_node),
        WaitForSignal("WaitForSignal", ros_node),
    ])
    
    # Execute navigation loop through all points
    execute_nav = Sequence(name="ExecuteNavigationLoop", memory=True)  # MEMORY=TRUE prevents re-sending nav
    execute_nav.add_children([
        SendNavigationOrder("SendNavigationOrder", ros_node),
        WaitForDestination("WaitForDestination", ros_node),  # Handles flip commands for cursor waypoint
        ExecuteWaypointAction("ExecuteWaypointAction", ros_node),  # Single blocking action after arrival
    ])
    
    # Wrap execute_nav in a loop to handle multiple points
    # When all points done, this will return SUCCESS and complete the tree
    point_loop = FailureIsRunning(name="PointLoop", child=execute_nav)
    
    # Wrap point loop with completion check
    navigation_with_check = Selector(name="NavigationOrFinish", memory=False)
    navigation_with_check.add_children([
        CheckAllPointsDone("CheckAllPointsDone", ros_node),
        point_loop
    ])

    # Gate: when enemy pause is active, do not tick the navigation subtree.
    navigation_gate = Selector(name="NavigationGate", memory=False)
    navigation_gate.add_children([
        PauseNavigationWhenEnemy("PauseNavigationWhenEnemy", ros_node),
        navigation_with_check,
    ])

    # Parallel safety layer: navigation runs while lidar safety continuously monitors and gates motion.
    navigation_with_safety = Parallel(
        name="NavigationAndSafety",
        policy=py_trees.common.ParallelPolicy.SuccessOnAll(synchronise=False),
    )
    navigation_with_safety.add_children([
        navigation_gate,
        LidarSafetyMonitor("LidarSafetyMonitor", ros_node),
    ])
    
    # Build final tree
    root.add_children([
        init_sequence,
        navigation_with_safety
    ])
    
    return root


# ============================================================================
# Main Function
# ============================================================================

def main(args=None):
    """Main entry point"""
    rclpy.init(args=args)
    
    # Create ROS node
    ros_node = SimpleArucoBTNode()
    
    # Create behavior tree
    tree = create_behavior_tree(ros_node)
    
    # Setup tree
    tree.setup_with_descendants()
    
    ros_node.get_logger().info('Behavior Tree initialized and ready')
    
    # Main loop
    tick_rate = 10.0  # Hz
    tick_period = 1.0 / tick_rate

    try:
        last_tick_time = time.time()
        
        while rclpy.ok():
            # Process ROS callbacks
            spin_duration = 0.0
            while spin_duration < tick_period * 0.9:
                rclpy.spin_once(ros_node, timeout_sec=0.01)
                spin_duration = time.time() - last_tick_time
            
            # Tick the tree
            tree.tick_once()
            
            # Check if mission completed
            if tree.status == Status.SUCCESS:
                ros_node.get_logger().info('Behavior tree completed successfully - exiting')
                break

            # Sleep for remaining time to maintain tick rate
            elapsed = time.time() - last_tick_time
            if elapsed < tick_period:
                time.sleep(tick_period - elapsed)
            last_tick_time = time.time()
            
    except KeyboardInterrupt:
        ros_node.get_logger().info('Shutting down...')
    finally:
        ros_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
