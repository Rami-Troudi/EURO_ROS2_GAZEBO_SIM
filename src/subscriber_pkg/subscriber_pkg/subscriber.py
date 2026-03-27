#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped

class Subscriber(Node):
    def __init__(self):
        super().__init__('subscriber_node')
        
        # Subscribe to enemy position from laptop
        self.enemy_sub = self.create_subscription(
            PointStamped,
            '/vision/enemy_pose',
            self.enemy_callback,
            10
        )

        self.nav_pub = self.create_publisher(
            PointStamped, '/vision/toBT', 10
        )

        self.timer = self.create_timer(0.1, self.publish_to_bt)
        self.enemy_x = 0.0
        self.enemy_y = 0.0
        self.get_logger().info("Robot controller waiting for enemy position...")
    
    def publish_to_bt(self):
        msg = PointStamped()
        msg.point.x = self.enemy_x
        msg.point.y = self.enemy_y
        self.nav_pub.publish(msg)

    def enemy_callback(self, msg):
        # Extract enemy position
        self.enemy_x = msg.point.x
        self.enemy_y = msg.point.y
        
        self.get_logger().info(f"Enemy detected at: ({self.enemy_x:.2f}, {self.enemy_y:.2f})")
        
        # Your robot logic here:
        # - Avoid enemy
        # - Track enemy
        # - Plan strategy
        
def main(args=None):
    rclpy.init(args=args)
    subscriber = Subscriber()
    rclpy.spin(subscriber)
    subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()