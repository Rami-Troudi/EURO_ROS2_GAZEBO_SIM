import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from geometry_msgs.msg import Point
from rclpy.qos import QoSProfile, ReliabilityPolicy
from ros_custom_messages.msg import NavigatorNavigationMessage
import math
import numpy as np

jack_state = False

class KalmanFilter:
    """
    2D Kalman Filter for tracking enemy robot position with velocity estimation.
    State vector: [x, y, vx, vy]
    """
    def __init__(self, dt=0.1):
        # State vector: [x, y, vx, vy]
        self.x = np.zeros((4, 1))
        
        # State transition matrix (constant velocity model)
        self.F = np.array([
            [1, 0, dt, 0],
            [0, 1, 0, dt],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])
        
        # Measurement matrix (we only measure position)
        self.H = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0]
        ])
        
        # Process noise covariance
        q = 0.1  # Process noise magnitude
        self.Q = np.array([
            [q*dt**4/4, 0, q*dt**3/2, 0],
            [0, q*dt**4/4, 0, q*dt**3/2],
            [q*dt**3/2, 0, q*dt**2, 0],
            [0, q*dt**3/2, 0, q*dt**2]
        ])
        
        # Measurement noise covariance
        self.R = np.array([
            [0.05, 0],      # Position measurement noise
            [0, 0.05]
        ])
        
        # Error covariance matrix
        self.P = np.eye(4) * 1000  # High initial uncertainty
        
        self.initialized = False
        
    def predict(self):
        """Predict step of Kalman filter"""
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q
        
    def update(self, measurement):
        """Update step of Kalman filter
        Args:
            measurement: numpy array [x, y]
        """
        z = measurement.reshape(2, 1)
        
        if not self.initialized:
            # Initialize state with first measurement
            self.x[0:2] = z
            self.x[2:4] = 0  # Zero velocity initially
            self.initialized = True
            return
        
        # Innovation
        y = z - self.H @ self.x
        
        # Innovation covariance
        S = self.H @ self.P @ self.H.T + self.R
        
        # Kalman gain
        K = self.P @ self.H.T @ np.linalg.inv(S)
        
        # Update state
        self.x = self.x + K @ y
        
        # Update covariance
        I = np.eye(4)
        self.P = (I - K @ self.H) @ self.P
        
    def get_state(self):
        """Get current state estimate [x, y, vx, vy]"""
        return self.x.flatten()
        
    def get_position(self):
        """Get current position estimate [x, y]"""
        return self.x[0:2].flatten()
        
    def get_velocity(self):
        """Get current velocity estimate [vx, vy]"""
        return self.x[2:4].flatten()


class LidarReaderKalman(Node):
    def __init__(self):
        super().__init__('Lidar_Reader_Kalman')
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )

        # Publisher for obstacle detection
        self.obstacle_enemy_pub = self.create_publisher(Bool, 'Obstacle_Enemy_Detected', qos_profile)

        # Publisher for enemy position
        self.enemy_position_pub = self.create_publisher(Point, 'Enemy_Robot_Position', qos_profile)

        self.jack_state_subscriber = self.create_subscription(
            Bool,'jack_signal',self.jack_signal_callback ,10
        )

        # Subscriber to navigation parameters
        self.nav_subscription = self.create_subscription(
            NavigatorNavigationMessage,
            'ros_can_interface/navigator_nav',
            self.nav_callback,
            10
        )

        # Subscriber to scan parameters
        self.scan_subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile
        )

        # Initialize navigation parameters with default values
        self.nav_current_x = 1
        self.nav_current_y = 1
        self.nav_current_angle = 0.0  # In radians
        self.robot_current_state = 0
        self.ObstacleDetected = False
        
        # Kalman filter for position tracking
        self.kalman = KalmanFilter(dt=0.1)  # Assuming ~10Hz scan rate
        
        # Outlier rejection parameters
        self.max_position_jump = 0.5  # meters - max expected position change per scan
        self.consecutive_outliers = 0
        self.max_outliers_before_reset = 5
        
        # Median filter buffer for additional smoothing
        self.position_buffer = []
        self.buffer_size = 5
        
        self.get_logger().info(f'LiDAR Reader with Kalman Filter initialized')
        self.get_logger().info(f'Default position: ({self.nav_current_x}, {self.nav_current_y}, {self.nav_current_angle:.3f} rad)')

    def jack_signal_callback(self, msg):
        global jack_state
        jack_state = msg.data

    def nav_callback(self, msg):
        """Callback for navigator_nav topic - converts STM32 degrees to radians"""
        try:
            self.robot_current_state = msg.nav_current_state
            # Extract navigation parameters
            if self.robot_current_state != 0:
                self.nav_current_x = msg.nav_current_x / 1000.0
                self.nav_current_y = msg.nav_current_y / 1000.0
                self.nav_current_angle = math.radians(msg.nav_current_angle)  # Convert STM32 degrees to radians
            else:
                self.nav_current_x = 1.0
                self.nav_current_y = 1.0 
                self.nav_current_angle = 0.0
            
        except Exception as e:
            self.get_logger().error(f"Error in nav_callback: {e}")

    def is_outlier(self, new_pos):
        """Check if new measurement is an outlier based on previous position"""
        if not self.kalman.initialized:
            return False
            
        prev_pos = self.kalman.get_position()
        distance = np.linalg.norm(new_pos - prev_pos)
        
        return distance > self.max_position_jump

    def median_filter(self, new_pos):
        """Apply median filter to reduce noise spikes"""
        self.position_buffer.append(new_pos)
        
        # Keep buffer at fixed size
        if len(self.position_buffer) > self.buffer_size:
            self.position_buffer.pop(0)
        
        # Return median if buffer has enough samples
        if len(self.position_buffer) >= 3:
            buffer_array = np.array(self.position_buffer)
            return np.median(buffer_array, axis=0)
        else:
            return new_pos

    def scan_callback(self, scan_data):
        global jack_state
        if True:  # Bypassed jack_state for testing
            # Get closest obstacle (returns world coordinates directly)
            min_value, min_index, ClosestObstacle_X_Map, ClosestObstacle_Y_Map = self.min_range_index(
                scan_data.ranges, len(scan_data.ranges), scan_data
            )

            msg = Point()

            if min_index != -1:
                # Proper angle computation using angle_min (already in radians)
                theta_lidar = scan_data.angle_min + min_index * scan_data.angle_increment
                
                # Convert from polar to cartesian in LiDAR frame (for logging only)
                ClosestObstacle_X_LIDAR = min_value * math.cos(theta_lidar)
                ClosestObstacle_Y_LIDAR = min_value * math.sin(theta_lidar)
                
                # Create measurement vector
                measurement = np.array([ClosestObstacle_X_Map, ClosestObstacle_Y_Map])
                
                # Apply median filter first to reduce noise spikes
                filtered_measurement = self.median_filter(measurement)
                
                # Outlier rejection
                if self.is_outlier(filtered_measurement):
                    self.consecutive_outliers += 1
                    self.get_logger().warn(
                        f"Outlier detected: distance={np.linalg.norm(filtered_measurement - self.kalman.get_position()):.3f}m"
                    )
                    
                    # If too many consecutive outliers, reset filter
                    if self.consecutive_outliers > self.max_outliers_before_reset:
                        self.get_logger().warn("Too many outliers, resetting Kalman filter")
                        self.kalman.initialized = False
                        self.position_buffer.clear()
                        self.consecutive_outliers = 0
                else:
                    self.consecutive_outliers = 0
                    
                    # Kalman filter predict and update
                    self.kalman.predict()
                    self.kalman.update(filtered_measurement)
                
                # Get filtered position from Kalman filter
                filtered_pos = self.kalman.get_position()
                velocity = self.kalman.get_velocity()
                
                # Publish filtered coordinates (in mm)
                msg.x = filtered_pos[0] * 1000
                msg.y = filtered_pos[1] * 1000
                msg.z = 0.0 
                self.enemy_position_pub.publish(msg)

                # Logging
                self.get_logger().info(f"Robot: ({self.nav_current_x:.3f}, {self.nav_current_y:.3f}, {math.degrees(self.nav_current_angle):.1f}°)")
                self.get_logger().info(f"LiDAR: dist={min_value:.3f}m, angle={math.degrees(theta_lidar):.1f}°")
                self.get_logger().info(f"LiDAR frame: X={ClosestObstacle_X_LIDAR:.3f}, Y={ClosestObstacle_Y_LIDAR:.3f}")
                self.get_logger().info(f"World frame (raw): X={ClosestObstacle_X_Map:.3f}, Y={ClosestObstacle_Y_Map:.3f}")
                self.get_logger().info(f"World frame (Kalman): X={filtered_pos[0]:.3f}, Y={filtered_pos[1]:.3f}")
                self.get_logger().info(f"Velocity estimate: vx={velocity[0]:.3f}, vy={velocity[1]:.3f} m/s")
                
                # Detection logic
                if (0 < filtered_pos[0] < 3) and (0 < filtered_pos[1] < 2):
                    self.ObstacleDetected = True
                    self.get_logger().info('Obstacle Detected!')
                    self.obstacle_enemy_pub.publish(Bool(data=True))
                else:
                    self.ObstacleDetected = False
                    self.get_logger().info('No Obstacle Detected')
                    self.obstacle_enemy_pub.publish(Bool(data=False))
            else:
                # No valid measurement, just predict
                if self.kalman.initialized:
                    self.kalman.predict()
                    filtered_pos = self.kalman.get_position()
                    
                    msg.x = filtered_pos[0] * 1000
                    msg.y = filtered_pos[1] * 1000
                    msg.z = 0.0
                    self.enemy_position_pub.publish(msg)
                    
                    self.get_logger().info("No valid measurement, using prediction only")
                    
                self.ObstacleDetected = False
                self.obstacle_enemy_pub.publish(Bool(data=False))

    def min_range_index(self, ranges, count, scan_data):
        """Find closest obstacle within map bounds using proper angle computation
        Returns: (min_range, min_index, x_world, y_world)
        """
        min_range = 13.0
        min_index = -1
        x_world_closest = 0.0
        y_world_closest = 0.0
        
        cos_yaw = math.cos(self.nav_current_angle)
        sin_yaw = math.sin(self.nav_current_angle)

        # Search through all ranges
        for i in range(count):
            range_val = ranges[i]
            
            # Skip invalid readings
            if range_val == 0.0 or range_val > 12.0:
                continue
            
            # Proper angle computation using angle_min (already in radians)
            theta = scan_data.angle_min + i * scan_data.angle_increment
            
            # Convert from polar to cartesian in LiDAR frame
            x_lidar = range_val * math.cos(theta)
            y_lidar = range_val * math.sin(theta)
            
            # Transform to world frame using rotation matrix
            x_world = cos_yaw * x_lidar - sin_yaw * y_lidar + self.nav_current_x
            y_world = sin_yaw * x_lidar + cos_yaw * y_lidar + self.nav_current_y
            
            # Check if point is within map bounds and closer than current minimum
            if (0 < x_world < 3) and (0 < y_world < 2) and (range_val < min_range):
                min_range = range_val
                min_index = i
                x_world_closest = x_world
                y_world_closest = y_world

        return min_range, min_index, x_world_closest, y_world_closest


def main(args=None):
    rclpy.init(args=args)
    node = LidarReaderKalman()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
