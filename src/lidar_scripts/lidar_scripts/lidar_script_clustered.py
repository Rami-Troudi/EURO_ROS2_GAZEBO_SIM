import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from geometry_msgs.msg import Point
from rclpy.qos import QoSProfile, ReliabilityPolicy
from ros_custom_messages.msg import NavigatorNavigationMessage
import math
import numpy as np
from collections import deque

jack_state = False


class ClusterTracker:
    """
    Tracks a cluster of points representing the enemy robot.
    Uses exponential moving average and temporal consistency.
    """
    def __init__(self, alpha=0.4, history_size=5):
        self.alpha = alpha  # EMA smoothing factor
        self.filtered_x = 0.0
        self.filtered_y = 0.0
        self.initialized = False
        
        # History buffer for temporal consistency
        self.history = deque(maxlen=history_size)
        self.history_size = history_size
        
    def update(self, x, y, confidence=1.0):
        """Update the tracked position with new measurement"""
        if not self.initialized:
            self.filtered_x = x
            self.filtered_y = y
            self.initialized = True
        else:
            # Adaptive alpha based on confidence
            adaptive_alpha = self.alpha * confidence
            self.filtered_x = adaptive_alpha * x + (1 - adaptive_alpha) * self.filtered_x
            self.filtered_y = adaptive_alpha * y + (1 - adaptive_alpha) * self.filtered_y
        
        # Add to history
        self.history.append((x, y))
    
    def get_position(self):
        """Get current filtered position"""
        return self.filtered_x, self.filtered_y
    
    def get_confidence(self):
        """Calculate confidence based on temporal consistency"""
        if len(self.history) < 3:
            return 0.5
        
        # Calculate variance in recent history
        positions = np.array(list(self.history))
        variance = np.var(positions, axis=0)
        avg_variance = np.mean(variance)
        
        # Low variance = high confidence
        confidence = 1.0 / (1.0 + avg_variance * 10)
        return confidence
    
    def is_consistent(self, x, y, max_distance=0.3):
        """Check if new measurement is consistent with recent history"""
        if not self.initialized:
            return True
        
        distance = math.sqrt((x - self.filtered_x)**2 + (y - self.filtered_y)**2)
        return distance < max_distance


class LidarReaderClustered(Node):
    def __init__(self):
        super().__init__('Lidar_Reader_Clustered')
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
        self.nav_current_x = 0.3
        self.nav_current_y = 1
        self.nav_current_angle = 0.0  # In radians
        self.robot_current_state = 0
        self.ObstacleDetected = False
        
        # Cluster tracking
        self.tracker = ClusterTracker(alpha=0.4, history_size=5)
        
        # Clustering parameters
        self.cluster_distance_threshold = 0.15  # meters - max distance between points in a cluster
        self.min_cluster_size = 2  # minimum points to form a valid cluster
        self.max_cluster_size = 40  # maximum points in a cluster (increased for real-world detection)
        
        # Enemy robot expected size (approximate)
        self.expected_robot_radius = 0.20  # meters (relaxed tolerance)
        
        self.get_logger().info(f'LiDAR Reader with Clustering initialized')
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

    def find_best_cluster(self, clusters):
        """
        Find the cluster most likely to be the enemy robot.
        Criteria:
        1. Size within expected range
        2. Proximity to previously tracked position
        3. Geometric shape consistency
        """
        if len(clusters) == 0:
            return None
        
        best_cluster = None
        best_score = -1
        
        for cluster in clusters:
            # Filter by size
            if len(cluster) < self.min_cluster_size or len(cluster) > self.max_cluster_size:
                self.get_logger().debug(f"Cluster rejected: size={len(cluster)} (limits: {self.min_cluster_size}-{self.max_cluster_size})")
                continue
            
            # Calculate cluster center
            center_x = sum(p[0] for p in cluster) / len(cluster)
            center_y = sum(p[1] for p in cluster) / len(cluster)
            
            # Calculate cluster radius (average distance from center)
            distances = [math.sqrt((p[0]-center_x)**2 + (p[1]-center_y)**2) for p in cluster]
            avg_radius = sum(distances) / len(distances)
            
            self.get_logger().info(f"Evaluating cluster: size={len(cluster)}, center=({center_x:.3f}, {center_y:.3f}), radius={avg_radius:.3f}m")
            
            # Score based on multiple factors
            score = 0
            
            # Factor 1: Size preference (prefer beacon support size)
            size_score = 1.0 - abs(len(cluster) - 28) / 40.0  # Prefer ~28 points (typical beacon)
            score += size_score * 0.3
            
            # Factor 2: Expected beacon support radius (70-100mm diameter)
            if abs(avg_radius - self.expected_robot_radius) < 0.05:  # Tighter tolerance for beacon
                score += 0.3
            
            # Factor 3: Temporal consistency (if tracker is initialized)
            if self.tracker.initialized:
                prev_x, prev_y = self.tracker.get_position()
                distance_from_prev = math.sqrt((center_x - prev_x)**2 + (center_y - prev_y)**2)
                
                # Prefer clusters close to previous position
                if distance_from_prev < 0.5:
                    consistency_score = 1.0 - (distance_from_prev / 0.5)
                    score += consistency_score * 0.4
            else:
                score += 0.2  # Neutral score if not initialized
            
            self.get_logger().info(f"Cluster score: {score:.3f}")
            
            if score > best_score:
                best_score = score
                best_cluster = cluster
        
        if best_cluster:
            self.get_logger().info(f"Best cluster selected with score: {best_score:.3f}")
        
        return best_cluster

    def scan_callback(self, scan_data):
        global jack_state
        if True:  # Bypassed jack_state for testing
            # Extract all valid points in world coordinates
            valid_points = self.extract_valid_points(scan_data)
            
            msg = Point()
            
            if len(valid_points) > 0:
                # Cluster the points
                clusters = self.cluster_points(valid_points)
                
                self.get_logger().info(f"Found {len(clusters)} clusters from {len(valid_points)} points")
                
                # Find the best cluster (likely the enemy robot)
                best_cluster = self.find_best_cluster(clusters)
                
                if best_cluster is not None:
                    # Calculate cluster center
                    center_x = sum(p[0] for p in best_cluster) / len(best_cluster)
                    center_y = sum(p[1] for p in best_cluster) / len(best_cluster)
                    
                    # Calculate cluster statistics
                    distances = [math.sqrt((p[0]-center_x)**2 + (p[1]-center_y)**2) for p in best_cluster]
                    avg_radius = sum(distances) / len(distances)
                    
                    # Check temporal consistency
                    confidence = 1.0
                    if not self.tracker.is_consistent(center_x, center_y):
                        confidence = 0.5
                        self.get_logger().warn("Cluster position jumped significantly")
                    
                    # Update tracker with cluster center
                    self.tracker.update(center_x, center_y, confidence)
                    
                    # Get filtered position
                    filtered_x, filtered_y = self.tracker.get_position()
                    tracking_confidence = self.tracker.get_confidence()
                    
                    # Find closest point in cluster for distance measurement
                    cluster_distances = [
                        math.sqrt((p[0]-self.nav_current_x)**2 + (p[1]-self.nav_current_y)**2) 
                        for p in best_cluster
                    ]
                    min_distance = min(cluster_distances)
                    
                    # Publish filtered coordinates (in mm)
                    msg.x = filtered_x * 1000
                    msg.y = filtered_y * 1000
                    msg.z = 0.0
                    self.enemy_position_pub.publish(msg)
                    
                    # Logging
                    self.get_logger().info(f"Robot: ({self.nav_current_x:.3f}, {self.nav_current_y:.3f}, {math.degrees(self.nav_current_angle):.1f}°)")
                    self.get_logger().info(f"Best cluster: {len(best_cluster)} points, radius={avg_radius:.3f}m")
                    self.get_logger().info(f"Cluster center (raw): X={center_x:.3f}, Y={center_y:.3f}")
                    self.get_logger().info(f"Cluster center (filtered): X={filtered_x:.3f}, Y={filtered_y:.3f}")
                    self.get_logger().info(f"Tracking confidence: {tracking_confidence:.2f}")
                    
                    # Detection logic (world coordinate bounds only)
                    if (0 < filtered_x < 3) and (0 < filtered_y < 2):
                        self.ObstacleDetected = True
                        self.get_logger().info('Enemy Robot Detected!')
                        self.obstacle_enemy_pub.publish(Bool(data=True))
                    else:
                        self.ObstacleDetected = False
                        self.get_logger().info('No Enemy Detected')
                        self.obstacle_enemy_pub.publish(Bool(data=False))
                else:
                    self.get_logger().info("No valid cluster found")
                    self.ObstacleDetected = False
                    self.obstacle_enemy_pub.publish(Bool(data=False))
            else:
                self.get_logger().info("No valid points detected")
                self.ObstacleDetected = False
                self.obstacle_enemy_pub.publish(Bool(data=False))

    def extract_valid_points(self, scan_data):
        """
        Extract all valid LiDAR points within map bounds and detection range.
        Returns list of (x, y) tuples in world coordinates.
        """
        valid_points = []
        
        cos_yaw = math.cos(self.nav_current_angle)
        sin_yaw = math.sin(self.nav_current_angle)
        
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
            x_world = cos_yaw * x_lidar - sin_yaw * y_lidar + self.nav_current_x
            y_world = sin_yaw * x_lidar + cos_yaw * y_lidar + self.nav_current_y
            
            # Check if point is within map bounds
            if (0 < x_world < 3) and (0 < y_world < 2):
                valid_points.append((x_world, y_world))
        
        return valid_points


def main(args=None):
    rclpy.init(args=args)
    node = LidarReaderClustered()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
