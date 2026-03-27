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
    
    def reset(self):
        """Reset filter to uninitialized state"""
        self.x = np.zeros((4, 1))
        self.P = np.eye(4) * 1000
        self.initialized = False


class LidarReaderHybrid(Node):
    """
    Hybrid LiDAR tracking combining:
    1. DBSCAN clustering for robust obstacle detection
    2. Kalman filtering for precise position tracking and velocity estimation
    
    Pipeline: LiDAR Scan → Clustering → Enemy Selection → Kalman Filter → Precise Position
    """
    def __init__(self):
        super().__init__('Lidar_Reader_Hybrid')
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )

        # Publisher for obstacle detection
        self.obstacle_enemy_pub = self.create_publisher(Bool, 'Obstacle_Enemy_Detected', qos_profile)

        # Publisher for enemy position
        self.enemy_position_pub = self.create_publisher(Point, 'Enemy_Robot_Position', qos_profile)

        self.jack_state_subscriber = self.create_subscription(
            Bool, 'jack_signal', self.jack_signal_callback, 10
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
        self.nav_current_x = 1000
        self.nav_current_y = 1000
        self.nav_current_angle = 0.0  # In radians
        self.robot_current_state = 0
        self.ObstacleDetected = False
        
        # Kalman filter for position tracking
        self.kalman = KalmanFilter(dt=0.1)  # Assuming ~10Hz scan rate
        
        # Clustering parameters
        self.cluster_distance_threshold = 0.20  # meters - max distance between points in a cluster (increased)
        self.min_cluster_size = 3  # minimum points to form a valid cluster (increased for stability)
        self.max_cluster_size = 40  # maximum points in a cluster (increased for real-world detection)
        
        # Enemy robot expected size (approximate)
        self.expected_robot_radius = 0.20  # meters (relaxed tolerance)
        
        # Tracking parameters
        self.max_position_jump = 0.8  # meters - max expected position change per scan (increased for stationary noise)
        self.consecutive_no_detection = 0
        self.max_no_detection_before_reset = 10  # Reset after 1 second of no detection
        
        # Additional smoothing for stationary targets
        self.smoothing_buffer = []
        self.smoothing_buffer_size = 5  # Median over 5 measurements
        
        # Previous cluster center for association
        self.prev_cluster_center = None
        
        self.get_logger().info('LiDAR Reader with Hybrid Clustering + Kalman Filter initialized')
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
                self.nav_current_x = msg.nav_current_x
                self.nav_current_y = msg.nav_current_y
                self.nav_current_angle = math.radians(msg.nav_current_angle)  # Convert STM32 degrees to radians
            else:
                self.nav_current_x = 1000
                self.nav_current_y = 1000 
                self.nav_current_angle = 0.0
            
        except Exception as e:
            self.get_logger().error(f"Error in nav_callback: {e}")

    def extract_valid_points(self, scan_data):
        """
        Extract all valid LiDAR points within map bounds and detection range.
        Returns list of (x, y) tuples in world coordinates.
        """
        valid_points = []
        
        cos_yaw = math.cos(self.nav_current_angle)
        sin_yaw = math.sin(self.nav_current_angle)
        
        # Robot position in meters for coordinate transformation
        robot_x_m = self.nav_current_x / 1000.0
        robot_y_m = self.nav_current_y / 1000.0
        
        for i in range(len(scan_data.ranges)):
            range_val = scan_data.ranges[i]
            
            # Skip invalid readings (rely on world coordinate bounds for range filtering)
            if range_val == 0.0 or range_val > 12.0 or range_val < 0.10:
                continue
            
            # Proper angle computation using angle_min (already in radians)
            theta = scan_data.angle_min + i * scan_data.angle_increment
            
            # Convert from polar to cartesian in LiDAR frame
            x_lidar = range_val * math.cos(theta)
            y_lidar = range_val * math.sin(theta)
            
            # Transform to world frame using rotation matrix
            x_world = cos_yaw * x_lidar - sin_yaw * y_lidar + robot_x_m
            y_world = sin_yaw * x_lidar + cos_yaw * y_lidar + robot_y_m
            
            # Check if point is within map bounds
            if (0 < x_world < 3) and (0 < y_world < 2):
                valid_points.append((x_world, y_world))
        
        return valid_points

    def cluster_points(self, points):
        """
        Simple clustering algorithm to group nearby points.
        Returns list of clusters, where each cluster is a list of (x, y) points.
        """
        if len(points) == 0:
            return []
        
        clusters = []
        used = [False] * len(points)
        
        for i in range(len(points)):
            if used[i]:
                continue
            
            # Start new cluster
            cluster = [points[i]]
            used[i] = True
            
            # Find all points close to this cluster
            changed = True
            while changed:
                changed = False
                for j in range(len(points)):
                    if used[j]:
                        continue
                    
                    # Check if point j is close to any point in current cluster
                    for cluster_point in cluster:
                        dist = math.sqrt(
                            (points[j][0] - cluster_point[0])**2 + 
                            (points[j][1] - cluster_point[1])**2
                        )
                        
                        if dist < self.cluster_distance_threshold:
                            cluster.append(points[j])
                            used[j] = True
                            changed = True
                            break
            
            clusters.append(cluster)
        
        return clusters

    def find_enemy_cluster(self, clusters):
        """
        Find the cluster most likely to be the enemy robot.
        Uses multiple criteria including temporal consistency with Kalman filter.
        """
        if len(clusters) == 0:
            return None
        
        best_cluster = None
        best_score = -1
        
        for cluster in clusters:
            # Filter by size
            if len(cluster) < self.min_cluster_size or len(cluster) > self.max_cluster_size:
                continue
            
            # Calculate cluster center
            center_x = sum(p[0] for p in cluster) / len(cluster)
            center_y = sum(p[1] for p in cluster) / len(cluster)
            
            # Calculate cluster radius (average distance from center)
            distances = [math.sqrt((p[0]-center_x)**2 + (p[1]-center_y)**2) for p in cluster]
            avg_radius = sum(distances) / len(distances)
            
            # Score based on multiple factors
            score = 0
            
            # Factor 1: Size preference (prefer beacon support size)
            size_score = 1.0 - abs(len(cluster) - 28) / 40.0  # Prefer ~28 points (typical beacon)
            score += size_score * 0.2
            
            # Factor 2: Expected beacon support radius (70-100mm diameter)
            if abs(avg_radius - self.expected_robot_radius) < 0.05:  # Tighter tolerance for beacon
                score += 0.2
            
            # Factor 3: Temporal consistency with Kalman prediction
            if self.kalman.initialized:
                predicted_pos = self.kalman.get_position()
                distance_from_prediction = math.sqrt(
                    (center_x - predicted_pos[0])**2 + (center_y - predicted_pos[1])**2
                )
                
                # Strong preference for clusters near Kalman prediction
                if distance_from_prediction < 0.3:
                    consistency_score = 1.0 - (distance_from_prediction / 0.3)
                    score += consistency_score * 0.6  # Highest weight
            else:
                # If not initialized, prefer clusters closer to robot
                dist_from_robot = math.sqrt(
                    (center_x - self.nav_current_x)**2 + (center_y - self.nav_current_y)**2
                )
                if dist_from_robot < 1.0:
                    score += 0.3
            
            if score > best_score:
                best_score = score
                best_cluster = cluster
        
        return best_cluster

    def scan_callback(self, scan_data):
        global jack_state
        if True:  # Bypassed jack_state for testing
            # STAGE 1: Extract all valid points in world coordinates
            valid_points = self.extract_valid_points(scan_data)
            
            msg = Point()
            
            if len(valid_points) > 0:
                # STAGE 2: Cluster the points
                clusters = self.cluster_points(valid_points)
                
                self.get_logger().info(f"Found {len(clusters)} clusters from {len(valid_points)} points")
                
                # STAGE 3: Find the enemy cluster
                enemy_cluster = self.find_enemy_cluster(clusters)
                
                if enemy_cluster is not None:
                    # Calculate cluster center (measurement for Kalman filter)
                    center_x = sum(p[0] for p in enemy_cluster) / len(enemy_cluster)
                    center_y = sum(p[1] for p in enemy_cluster) / len(enemy_cluster)
                    center = np.array([center_x, center_y])
                    
                    # Calculate cluster statistics
                    distances = [math.sqrt((p[0]-center_x)**2 + (p[1]-center_y)**2) for p in enemy_cluster]
                    avg_radius = sum(distances) / len(distances)
                    
                    # Median smoothing for stationary targets
                    self.smoothing_buffer.append(center)
                    if len(self.smoothing_buffer) > self.smoothing_buffer_size:
                        self.smoothing_buffer.pop(0)
                    
                    if len(self.smoothing_buffer) >= 3:
                        buffer_array = np.array(self.smoothing_buffer)
                        smoothed_center = np.median(buffer_array, axis=0)
                    else:
                        smoothed_center = center
                    
                    # Check for large position jumps (after smoothing)
                    if self.kalman.initialized:
                        predicted_pos = self.kalman.get_position()
                        jump_distance = np.linalg.norm(smoothed_center - predicted_pos)
                        
                        if jump_distance > self.max_position_jump:
                            self.get_logger().warn(
                                f"Large position jump detected: {jump_distance:.3f}m, resetting Kalman filter"
                            )
                            self.kalman.reset()
                            self.smoothing_buffer.clear()
                    
                    # STAGE 4: Apply Kalman filter with smoothed measurement
                    if self.kalman.initialized:
                        self.kalman.predict()
                    
                    self.kalman.update(smoothed_center)
                    
                    # Get filtered position and velocity
                    filtered_pos = self.kalman.get_position()
                    velocity = self.kalman.get_velocity()
                    
                    # Reset no-detection counter
                    self.consecutive_no_detection = 0
                    self.prev_cluster_center = (center_x, center_y)
                    
                    # Calculate distance to robot (convert robot position to meters)
                    robot_x_m = self.nav_current_x / 1000.0
                    robot_y_m = self.nav_current_y / 1000.0
                    distance_to_robot = math.sqrt(
                        (filtered_pos[0] - robot_x_m)**2 + 
                        (filtered_pos[1] - robot_y_m)**2
                    )
                    
                    # Publish filtered coordinates (in mm)
                    msg.x = filtered_pos[0] * 1000
                    msg.y = filtered_pos[1] * 1000
                    msg.z = 0.0
                    self.enemy_position_pub.publish(msg)
                    
                    # Logging
                    self.get_logger().info(f"Robot: ({self.nav_current_x}mm, {self.nav_current_y}mm, {math.degrees(self.nav_current_angle):.1f}°)")
                    self.get_logger().info(f"Cluster: {len(enemy_cluster)} points, radius={avg_radius:.3f}m")
                    self.get_logger().info(f"Raw center: X={center_x:.3f}, Y={center_y:.3f}")
                    self.get_logger().info(f"Smoothed (median): X={smoothed_center[0]:.3f}, Y={smoothed_center[1]:.3f}")
                    self.get_logger().info(f"Kalman filtered: X={filtered_pos[0]:.3f}, Y={filtered_pos[1]:.3f}")
                    self.get_logger().info(f"Velocity: vx={velocity[0]:.3f}, vy={velocity[1]:.3f} m/s")
                    self.get_logger().info(f"Distance to robot: {distance_to_robot:.3f}m")
                    
                    # Detection logic (world coordinate bounds only)
                    if (0 < filtered_pos[0] < 3) and (0 < filtered_pos[1] < 2):
                        self.ObstacleDetected = True
                        self.get_logger().info('Enemy Robot Detected!')
                        self.obstacle_enemy_pub.publish(Bool(data=True))
                    else:
                        self.ObstacleDetected = False
                        self.get_logger().info('Enemy out of detection range')
                        self.obstacle_enemy_pub.publish(Bool(data=False))
                else:
                    # No valid cluster found
                    self.consecutive_no_detection += 1
                    
                    # If Kalman is initialized, use prediction only
                    if self.kalman.initialized:
                        self.kalman.predict()
                        filtered_pos = self.kalman.get_position()
                        
                        msg.x = filtered_pos[0] * 1000
                        msg.y = filtered_pos[1] * 1000
                        msg.z = 0.0
                        self.enemy_position_pub.publish(msg)
                        
                        self.get_logger().info(
                            f"No valid cluster, using Kalman prediction: ({filtered_pos[0]:.3f}, {filtered_pos[1]:.3f})"
                        )
                    
                    # Reset if too many consecutive failures
                    if self.consecutive_no_detection > self.max_no_detection_before_reset:
                        self.get_logger().warn("Too many consecutive no-detections, resetting Kalman filter")
                        self.kalman.reset()
                        self.consecutive_no_detection = 0
                        self.prev_cluster_center = None
                    
                    self.ObstacleDetected = False
                    self.obstacle_enemy_pub.publish(Bool(data=False))
            else:
                # No valid points detected
                self.consecutive_no_detection += 1
                
                if self.kalman.initialized:
                    self.kalman.predict()
                    filtered_pos = self.kalman.get_position()
                    
                    msg.x = filtered_pos[0] * 1000
                    msg.y = filtered_pos[1] * 1000
                    msg.z = 0.0
                    self.enemy_position_pub.publish(msg)
                
                if self.consecutive_no_detection > self.max_no_detection_before_reset:
                    self.get_logger().warn("No points detected for too long, resetting")
                    self.kalman.reset()
                    self.consecutive_no_detection = 0
                
                self.ObstacleDetected = False
                self.obstacle_enemy_pub.publish(Bool(data=False))


def main(args=None):
    rclpy.init(args=args)
    node = LidarReaderHybrid()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
