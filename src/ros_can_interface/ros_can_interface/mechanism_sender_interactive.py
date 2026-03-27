import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8
import time


class MechanismInteractive(Node):
    def __init__(self):
        super().__init__('mechanism_sender_interactive')

        self.get_logger().info("mechanism_sender_interactive node has started.")

        # Publisher for ESP32 mechanism commands
        self.mechanism_pub = self.create_publisher(
            UInt8, '/ros_can_interface/mechanism_command', 10
        )

        # Start interactive session immediately
        self.send_messages()

    def send_messages(self):
        # Display menu
        print("\n" + "="*70)
        print("ESP32 MECHANISM CONTROLLER - Interactive Interface")
        print("="*70)
        print("\nPickup Sequences:")
        print("  p1   - Pickup Seq 1: Backward -> Pickup1(store) -> Fwd -> Pickup2(hold)")
        print("  p2   - Pickup Seq 2: Forward -> Pickup1(store) -> Bwd -> Pickup2(hold)")
        print("\nDrop Sequences:")
        print("  d1   - Drop Seq: Both Normal (Flat orientation)")
        print("  d2   - Drop Seq: Both Inverse (Dump orientation)")
        print("  d3   - Drop Seq: Mixed (Int1:Flat, Int2:Dump)")
        print("  d4   - Drop Seq: Mixed (Int1:Dump, Int2:Flat)")
        print("  pnr  - Pickup sequence avoiding right side")
        print("  pnl  - Pickup sequence avoiding left side")
        print("  sf   - Stepper forward")
        print("\nCursor:")
        print("  ci   - Cursor Init Position")
        print("  cb   - Cursor Blue Down")
        print("  cy   - Cursor Yellow Down")
        print("\nSystem:")
        print("  init - Initialize ESP32 position")
        print("="*70)
        
        message_type = input("\nEnter command: ").lower().strip()

        # ESP32 Mechanism Commands
        if message_type == 'p1':
            # Pickup Sequence 1: 0x20
            cmd_msg = UInt8()
            cmd_msg.data = 0x20
            self.mechanism_pub.publish(cmd_msg)
            self.get_logger().info("Published: Pickup Seq 1 (0x20)")
            # Give time for message to transmit
            time.sleep(0.5)

        elif message_type == 'p2':
            # Pickup Sequence 2: 0x21
            cmd_msg = UInt8()
            cmd_msg.data = 0x21
            self.mechanism_pub.publish(cmd_msg)
            self.get_logger().info("Published: Pickup Seq 2 (0x21)")
            # Give time for message to transmit
            time.sleep(0.5)

        elif message_type == 'd1':
            # Drop Sequence - Both Normal: 0x22
            cmd_msg = UInt8()
            cmd_msg.data = 0x22
            self.mechanism_pub.publish(cmd_msg)
            self.get_logger().info("Published: Drop Both Normal/Flat (0x22)")
            # Give time for message to transmit
            time.sleep(0.5)

        elif message_type == 'd2':
            # Drop Sequence - Both Inverse: 0x23
            cmd_msg = UInt8()
            cmd_msg.data = 0x23
            self.mechanism_pub.publish(cmd_msg)
            self.get_logger().info("Published: Drop Both Inverse/Dump (0x23)")
            # Give time for message to transmit
            time.sleep(0.5)

        elif message_type == 'd3':
            # Drop Sequence - Mixed N1/I2: 0x24
            cmd_msg = UInt8()
            cmd_msg.data = 0x24
            self.mechanism_pub.publish(cmd_msg)
            self.get_logger().info("Published: Drop Mixed N1/I2 (0x24)")
            # Give time for message to transmit
            time.sleep(0.5)

        elif message_type == 'd4':
            # Drop Sequence - Mixed I1/N2: 0x25
            cmd_msg = UInt8()
            cmd_msg.data = 0x25
            self.mechanism_pub.publish(cmd_msg)
            self.get_logger().info("Published: Drop Mixed I1/N2 (0x25)")
            # Give time for message to transmit
            time.sleep(0.5)

        elif message_type == 'pnr' or message_type == 'seq_pickup_not_right':
            # Pickup sequence avoiding right side: 0x26
            cmd_msg = UInt8()
            cmd_msg.data = 0x26
            self.mechanism_pub.publish(cmd_msg)
            self.get_logger().info("Published: Pickup Not Right (0x26)")
            # Give time for message to transmit
            time.sleep(0.5)

        elif message_type == 'pnl' or message_type == 'seq_pickup_not_left':
            # Pickup sequence avoiding left side: 0x27
            cmd_msg = UInt8()
            cmd_msg.data = 0x27
            self.mechanism_pub.publish(cmd_msg)
            self.get_logger().info("Published: Pickup Not Left (0x27)")
            # Give time for message to transmit
            time.sleep(0.5)

        elif message_type == 'sf' or message_type == 'stepper_fwd':
            # Stepper forward: 0x28
            cmd_msg = UInt8()
            cmd_msg.data = 0x28
            self.mechanism_pub.publish(cmd_msg)
            self.get_logger().info("Published: Stepper Forward (0x28)")
            # Give time for message to transmit
            time.sleep(0.5)

        elif message_type == 'ci' or message_type == 'cursor_init_pos':
            # Cursor Init Position: 0x29
            cmd_msg = UInt8()
            cmd_msg.data = 0x29
            self.mechanism_pub.publish(cmd_msg)
            self.get_logger().info("Published: Cursor Init Position (0x29)")
            # Give time for message to transmit
            time.sleep(0.5)

        elif message_type == 'cb' or message_type == 'cursor_blue_down':
            # Cursor Blue Down: 0x30
            cmd_msg = UInt8()
            cmd_msg.data = 0x30
            self.mechanism_pub.publish(cmd_msg)
            self.get_logger().info("Published: Cursor Blue Down (0x30)")
            # Give time for message to transmit
            time.sleep(0.5)

        elif message_type == 'cy' or message_type == 'cursor_yellow_down':
            # Cursor Yellow Down: 0x31
            cmd_msg = UInt8()
            cmd_msg.data = 0x31
            self.mechanism_pub.publish(cmd_msg)
            self.get_logger().info("Published: Cursor Yellow Down (0x31)")
            # Give time for message to transmit
            time.sleep(0.5)

        elif message_type == 'init' or message_type == 'init_pos':
            # Initialize Position: 0xFF
            cmd_msg = UInt8()
            cmd_msg.data = 0xFF
            self.mechanism_pub.publish(cmd_msg)
            self.get_logger().info("Published: Initialize Position (0xFF)")
            # Give time for message to transmit
            time.sleep(0.5)

        else:
            self.get_logger().warn(f"Invalid command '{message_type}'. Please check available options.")
        
        # Ask if user wants to send another message
        another = input("\nSend another command? (y/n): ").lower()
        if another == 'y' or another == 'yes':
            self.send_messages()
        else:
            self.get_logger().info("Exiting...")
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)

    node = MechanismInteractive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
