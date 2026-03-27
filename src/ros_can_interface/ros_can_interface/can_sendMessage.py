import rclpy
import can
import struct
from rclpy.node import Node
from std_msgs.msg import UInt8
from ros_custom_messages.msg import MasterNavigationMessage

class CanSendNavigationMessage(Node):
    def __init__(self):
        super().__init__('can_sendNavigationMessage')
        
        # Initialize CAN bus
        self.bus = can.interface.Bus(channel='can0', bustype='socketcan')
        
        self.get_logger().info("can_sendNavigationMessage node has started.")
        
        # Create subscription to '/ros_can_interface/master_nav' for STM32
        self.Nav_subscription = self.create_subscription(
            MasterNavigationMessage,
            'ros_can_interface/master_nav',
            self.NavigationMessage_callback,
            10
        )
        
        # Create subscription to '/ros_can_interface/esp32_mechanism_cmd' for ESP32
        self.servo_subscription = self.create_subscription(
            UInt8,
            '/ros_can_interface/mechanism_command',
            self.mechanism_callback,
            10
        )


    def encode_navigationMessage(self, msg):
        """Encode navigation message into a 64-bit integer."""
        nav_targetX_bits = int(msg.nav_target_x * 100) & 0x7FFFF  # 19 bits
        nav_targetY_bits = int(msg.nav_target_y * 100) & 0x3FFFF  # 18 bits
        nav_targetAngle_bits = int(msg.nav_target_angle * 100) & 0xFFFF  # 16 bits
        nav_isForward_bits = int(msg.nav_is_forward) & 0x1  # 1 bit (bool)
        nav_linearVilocityChoice_bits = int(msg.nav_linear_velocity_choice) & 0x3  # 2 bits
        nav_angularVilocityChoice_bits = int(msg.nav_angular_velocity_choice) & 0x3  # 2 bits
        nav_linearAccelerationChoice_bits = int(msg.nav_linear_acceleration_choice) & 0x3  # 2 bits
        nav_angularAccelerationChoice_bits = int(msg.nav_angular_acceleration_choice) & 0x3  # 2 bits
        nav_isWith_Platforms = int(msg.nav_is_with_platforms) & 0x1 #1 bit (bool)
        # Combine the bits into a 64-bit integer
        combined_value = (
            (nav_targetX_bits << 45)
            | (nav_targetY_bits << 27)
            | (nav_targetAngle_bits << 11)
            | (nav_isForward_bits << 10)
            | (nav_linearVilocityChoice_bits << 8)
            | (nav_angularVilocityChoice_bits << 6)
            | (nav_linearAccelerationChoice_bits << 4)
            | (nav_angularAccelerationChoice_bits << 2)
            | (nav_isWith_Platforms << 1  ))
        return combined_value

    def NavigationMessage_callback(self, msg):
        """Callback to handle navigation messages."""
        encoded_message = self.encode_navigationMessage(msg)
        
        # Convert the 64-bit integer to bytes
        data_bytes = struct.pack('>Q', encoded_message)
        
        # Create a CAN message object
        message_obj = can.Message(arbitration_id=0x002, data=list(data_bytes[:8]), is_extended_id=False)
        
        # Send the CAN message
        self.bus.send(message_obj)
        
        self.get_logger().info(
            "Transmitted Navigation Order: X=%.2f, Y=%.2f, Angle=%.2f°, Forward=%d" %
            (msg.nav_target_x, msg.nav_target_y, msg.nav_target_angle, int(msg.nav_is_forward)))

    def mechanism_callback(self, msg):
        """
        Callback to handle mechanism commands for ESP32.
        
        ┌─────────────────────────────────────────────────────────────────┐
        │ ESP32 CAN PROTOCOL (RX ID: 0x100, 500 kbps)                     │
        ├─────────────────────────────────────────────────────────────────┤
        │ Data Format: [command_id, 0x00, 0x00, ..., 0x00]                │
        │                                                                  │
        │ MACRO SEQUENCES (ARM 1 ONLY):                                   │
        │   0x20 -> SEQ_1: Backward -> P1 -> Forward -> P2                │
        │   0x21 -> SEQ_2: Forward -> P1 -> Backward -> P2                │
        │   0x22 -> SEQ_3_NORMAL: Bwd -> D1 -> Fwd -> D2 (Both Flat)      │
        │   0x23 -> SEQ_3_INVERSE: Bwd -> D1 -> Fwd -> D2 (Both Dump)     │
        │   0x24 -> SEQ_3_MIXED_N1I2: Bwd -> D1 -> Fwd -> D2 (1:Flat,2:Dump) │
        │   0x25 -> SEQ_3_MIXED_I1N2: Bwd -> D1 -> Fwd -> D2 (1:Dump,2:Flat) │
        │   0x26 -> PICKUP_1_SIMPLE                                        │
        │   0x27 -> DROPDOWN_SIMPLE                                        │
        │   0x28 -> STEPPER_FWD                                            │
        │   0x29 -> CURSOR_INIT_POS                                        │
        │   0x30 -> CURSOR_BLUE_DOWN                                       │
        │   0x31 -> CURSOR_YELLOW_DOWN                                     │
        │                                                                  │
        │ SYSTEM:                                                          │
        │   0xFF -> Initialize all subsystems to safe position            │
        └─────────────────────────────────────────────────────────────────┘
        
        ESP32 RESPONSE (TX ID: 0x103):
        - 0xFF: Init complete
        - 0x20: Sequence 1 complete
        - 0x21: Sequence 2 complete
        - 0x22: Sequence 3 (Normal) complete
        - 0x23: Sequence 3 (Inverse) complete
        - 0x24: Sequence 3 (Mixed N1/I2) complete
        - 0x25: Sequence 3 (Mixed I1/N2) complete
        """
        
        command_id = msg.data
        
        # Command mapping with descriptions (only implemented ESP32 commands)
        cmd_map = {
            # --- MACRO SEQUENCES ---
            0x20: '⚙️  SEQ_1 (Backward -> P1 -> Forward -> P2)',
            0x21: '⚙️  SEQ_2 (Forward -> P1 -> Backward -> P2)',
            0x22: '⚙️  SEQ_3_NORMAL (Backward -> D1 -> Forward -> D2 Both Flat)',
            0x23: '⚙️  SEQ_3_INVERSE (Backward -> D1 -> Forward -> D2 Both Dump)',
            0x24: '⚙️  SEQ_3_MIXED_N1I2 (Bwd -> D1 -> Fwd -> D2 Int1:Flat Int2:Dump)',
            0x25: '⚙️  SEQ_3_MIXED_I1N2 (Bwd -> D1 -> Fwd -> D2 Int1:Dump Int2:Flat)',
            0x26: '⚙️  PICKUP_1_SIMPLE',
            0x27: '⚙️  DROPDOWN_SIMPLE',
            0x28: '⚙️  STEPPER_FWD',
            0x29: '🎯 CURSOR_INIT_POS',
            0x30: '🔵 CURSOR_BLUE_DOWN',
            0x31: '🟡 CURSOR_YELLOW_DOWN',
            
            # --- SYSTEM ---
            0xFF: '🏠 INIT_ALL (Home position & system init)'
        }

        if command_id not in cmd_map:
            self.get_logger().warn(f"⚠️  Unknown Command ID received: 0x{command_id:02X}")
            return
        
        # Create CAN message for ESP32 (ID 0x100)
        message = can.Message(
            arbitration_id=0x100,
            data=[command_id, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00],
            is_extended_id=False
        )
        
        try:
            self.bus.send(message)
            action_desc = cmd_map[command_id]
            self.get_logger().info(f"📤 ESP32 [0x100]: {action_desc}")
        except can.CanError as e:
            self.get_logger().error(f"❌ Failed to send CAN message to ESP32: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = CanSendNavigationMessage()  
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


