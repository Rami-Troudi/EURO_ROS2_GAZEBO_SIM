#!/usr/bin/env python3
"""
Mechanism Action Controller
Provides high-level mechanism actions for Behavior Tree integration.

Translates human-readable ESP32 sequence names (sent by BT as String messages)
into CAN command IDs (UInt8) for transmission to the ESP32 via can_sendMessage.

ESP32 CAN COMMAND ENCODING (sent via CAN ID 0x100):
┌──────────────────────────────┬──────────┬─────────────────────────────────────────────────────┐
│ Action Name                  │ Hex Code │ Description                                         │
├──────────────────────────────┼──────────┼─────────────────────────────────────────────────────┤
│ seq_pickup1_fwd_pickup2      │ 0x20     │ Backward → P1(store) → Forward → P2(hold)           │
│ seq_fwd_pickup1_bwd_pickup2  │ 0x21     │ Forward → P1(store) → Backward → P2(hold)           │
│ seq_3_both_normal            │ 0x22     │ Backward → D1 → Forward → D2 (Both Flat)            │
│ seq_3_both_inverse           │ 0x23     │ Backward → D1 → Forward → D2 (Both Dump)            │
│ seq_3_mixed_n1_i2            │ 0x24     │ Backward → D1 → Forward → D2 (Int1:Flat, Int2:Dump) │
│ seq_3_mixed_i1_n2            │ 0x25     │ Backward → D1 → Forward → D2 (Int1:Dump, Int2:Flat) │
│ seq_pickup_not_right         │ 0x26     │ Pickup sequence avoiding right side                   │
│ seq_pickup_not_left          │ 0x27     │ Pickup sequence avoiding left side                    │
│ stepper_fwd                  │ 0x28     │ Move stepper motor forward                            │
│ cursor_init_pos              │ 0x29     │ Move cursor to initial position                       │
│ cursor_blue_down             │ 0x30     │ Activate blue cursor                                  │
│ cursor_yellow_down           │ 0x31     │ Activate yellow cursor                                │
│ init_pos                     │ 0xFF     │ Initialize all subsystems to safe position           │
└──────────────────────────────┴──────────┴─────────────────────────────────────────────────────┘

CAN FRAME FORMAT:
- Arbitration ID: 0x100
- Data: [command_id, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00]
- ESP32 sends completion via CAN ID 0x103 after action finishes
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, UInt8


class MechanismActionController(Node):
    def __init__(self):
        super().__init__('mechanism_action_controller')
        
        # Publisher sends just the command ID (UInt8)
        self.publisher = self.create_publisher(
            UInt8,
            '/ros_can_interface/mechanism_command',
            10
        )
        
        # Subscribe to action commands from BT
        self.subscription = self.create_subscription(
            String,
            '/mechanism/action_command',
            self.action_callback,
            10
        )
        
        # High-level action to CAN command ID mapping
        self.ACTION_COMMANDS = {
            # --- PICKUP SEQUENCES (ARM 1) ---
            'seq_pickup1_fwd_pickup2':     0x20,  # Backward → P1(store) → Forward → P2(hold)
            'seq_fwd_pickup1_bwd_pickup2': 0x21,  # Forward → P1(store) → Backward → P2(hold)
            # --- DROP SEQUENCES (ARM 1) ---
            'seq_3_both_inverse':          0x23,  # Backward → D1 → Forward → D2 (Both Dump)
            'seq_3_both_normal':           0x22,  # Bwd → D1 → Fwd → D2 (Both Flat)
            'seq_3_mixed_n1_i2':           0x24,  # Bwd → D1 → Fwd → D2 (Int1:Flat, Int2:Dump)
            'seq_3_mixed_i1_n2':           0x25,  # Bwd → D1 → Fwd → D2 (Int1:Dump, Int2:Flat)
            'seq_pickup_not_right':        0x26,  # Pickup sequence avoiding right side
            'seq_pickup_not_left':         0x27,  # Pickup sequence avoiding left side
            'stepper_fwd':                 0x28,  # Move stepper forward
            'cursor_init_pos':             0x29,  # Cursor init position
            'cursor_blue_down':            0x30,  # Blue cursor activation
            'cursor_yellow_down':          0x31,  # Yellow cursor activation
            # --- SYSTEM ---
            'init_pos':                    0xFF,  # Initialize all subsystems to safe position
        }
        
        self.get_logger().info('Mechanism Action Controller initialized')
        self.get_logger().info(f'Available ESP32 actions: {list(self.ACTION_COMMANDS.keys())}')
        self.get_logger().info('Listening for action commands on /mechanism/action_command')
    
    def action_callback(self, msg):
        """
        Callback for action commands from BT.
        
        Args:
            msg (String): Action name to execute
        """
        action_name = msg.data
        self.get_logger().info(f'📥 Received action command: {action_name}')
        self.execute_action(action_name)
    
    def execute_action(self, action_name):
        """
        Execute a high-level mechanism action by sending command ID to ESP32.
        
        Args:
            action_name (str): Name of the action to execute
            
        Returns:
            bool: True if command sent successfully, False otherwise
        """
        if action_name not in self.ACTION_COMMANDS:
            self.get_logger().error(f'❌ Unknown action: {action_name}')
            self.get_logger().info(f'Available actions: {list(self.ACTION_COMMANDS.keys())}')
            return False
        
        # Get command ID for this action
        command_id = self.ACTION_COMMANDS[action_name]
        
        # Create and send UInt8 message with just the command ID
        msg = UInt8()
        msg.data = command_id
        
        self.publisher.publish(msg)
        
        self.get_logger().info(f'✅ Sent action: {action_name} (command ID: 0x{command_id:02X})')
        
        return True


def main(args=None):
    rclpy.init(args=args)
    node = MechanismActionController()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
