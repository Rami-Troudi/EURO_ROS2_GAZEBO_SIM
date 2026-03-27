import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from geometry_msgs.msg import Point
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from ros_custom_messages.msg import NavigatorNavigationMessage
import math
import numpy as np
from sklearn.cluster import DBSCAN

jack_state = False


class KalmanFilter:
    """
    2D Kalman Filter for tracking enemy robot position with velocity estimation.
    State vector: [x, y, vx, vy]
    """
    def __init__(self, dt=0.1, process_noise=0.1):
        self.x = np.zeros((4, 1))  # [x, y, vx, vy]
        self.dt = dt
        self.process_noise = process_noise
        
        self.F = np.array([
            [1, 0, dt, 0],
            [0, 1, 0, dt],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])
        
        self.H = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0]
        ])
        
        self.update_process_noise(process_noise)
        
        # Measurement noise covariance - set high to match reality of sparse LiDAR clusters
        # Typical measurement noise is 150-200mm due to sparse point geometry
        self.R = np.array([
            [0.15, 0],
            [0, 0.15]
        ])
        
        self.P = np.eye(4) * 1000
        self.initialized = False

    def update_process_noise(self, q):
        """Update process noise covariance (use higher values for moving targets)"""
        self.process_noise = q
        dt = self.dt
        self.Q = np.array([
            [q*dt**4/4, 0, q*dt**3/2, 0],
            [0, q*dt**4/4, 0, q*dt**3/2],
            [q*dt**3/2, 0, q*dt**2, 0],
            [0, q*dt**3/2, 0, q*dt**2]
        ])

    def predict(self):
        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, measurement):
        z = measurement.reshape(2, 1)
        if not self.initialized:
            self.x[0:2] = z
            self.x[2:4] = 0
            self.initialized = True
            return
        y = z - self.H @ self.x
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        I = np.eye(4)
        self.P = (I - K @ self.H) @ self.P

    def get_state(self):
        return self.x.flatten()

    def get_position(self):
        return self.x[0:2].flatten()
    
    def get_velocity(self):
        return self.x[2:4].flatten()

    def reset(self):
        self.x = np.zeros((4, 1))
        self.P = np.eye(4) * 1000
        self.initialized = False


class LidarReaderDBSCAN(Node):
    """
    Advanced LiDAR enemy detection using:
    - DBSCAN clustering for robust noise rejection
    - Kalman filtering for precise tracking and velocity estimation
    - World coordinate bounds filtering (3m x 2m Eurobot arena)
    """
    def __init__(self):
        super().__init__('Lidar_Reader_DBSCAN')
        
        # QoS profile matching ydlidar_ros2_driver
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )

        # Publishers
        self.obstacle_enemy_pub = self.create_publisher(
            Bool, 'Obstacle_Enemy_Detected', qos_profile
        )
        self.enemy_position_pub = self.create_publisher(
            Point, 'Enemy_Robot_Position', qos_profile
        )

        # Subscribers
        self.jack_state_sub = self.create_subscription(
            Bool, 'jack_signal', self.jack_signal_callback, 10
        )
        self.nav_sub = self.create_subscription(
            NavigatorNavigationMessage,
            'ros_can_interface/navigator_nav',
            self.nav_callback,
            10
        )
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile
        )

        # Robot state (in mm from STM32)
        self.nav_current_x = 300
        self.nav_current_y = 1000
        self.nav_current_angle = 0.0  # radians
        self.robot_current_state = 0
        self.ObstacleDetected = False

        # Kalman filter for tracking
        self.kalman = KalmanFilter(dt=0.1, process_noise=0.01)  # Very low noise: heavily trust predictions
        
        # Detection mode: 'stationary' or 'moving'
        self.detection_mode = 'stationary'  # Change to 'moving' for moving enemy robots
        
        # Additional smoothing for stationary targets
        self.use_heavy_smoothing = True
        self.smoothing_buffer = []
        self.smoothing_buffer_size = 7  # Balanced: enough smoothing without excessive lag
        
        # Tracking state
        self.prev_cluster_center = None
        self.max_no_detection = 10
        self.consecutive_no_detection = 0
        self.velocity_samples = []  # Track velocity magnitude to auto-detect motion

        # DBSCAN baseline parameters - range-dependent system
        self.db_eps_min = 0.1
        self.db_eps_max = 0.25
        self.db_eps_scale = 0.1
        
        # Range-dependent min_robot_radius
        self.min_robot_radius_base = 0.02
        self.max_robot_radius = 0.15
        
        # Jump detection for outlier rejection (mode-dependent)
        self.max_cluster_jump = 0.3  # meters - will be updated based on mode
        
        # Logging control to reduce console flooding
        self.scan_count = 0
        self.log_interval = 20  # Log detailed info every N scans
        
        # Apply mode-specific parameters
        self.set_detection_mode(self.detection_mode)

        self.get_logger().info('LiDAR Reader with Range-Dependent DBSCAN initialized')

    def set_detection_mode(self, mode):
        """Configure parameters for stationary or moving enemy detection"""
        self.detection_mode = mode
        
        if mode == 'stationary':
            # Stationary mode: tight tracking, heavy smoothing
            self.max_cluster_jump = 0.3  # Small jumps expected
            self.smoothing_buffer_size = 7  # Balanced smoothing
            self.use_heavy_smoothing = True
            self.kalman.update_process_noise(0.01)  # Very low process noise - heavily trust prediction
            self.get_logger().info('Mode: STATIONARY - tight tracking, heavy smoothing')
        
        elif mode == 'moving':
            # Moving mode: allow larger jumps, faster response
            self.max_cluster_jump = 0.8  # Enemy can move ~1 m/s
            self.smoothing_buffer_size = 3  # Less smoothing for faster response
            self.use_heavy_smoothing = False  # Disable heavy smoothing
            self.kalman.update_process_noise(0.5)  # Higher process noise for motion
            self.get_logger().info('Mode: MOVING - wider tracking, faster response')
        
        else:
            self.get_logger().warn(f'Unknown mode: {mode}, using stationary')
            self.set_detection_mode('stationary')

    def auto_detect_motion(self):
        """Automatically switch modes based on detected velocity"""
        if len(self.velocity_samples) >= 10:
            avg_velocity = np.mean(self.velocity_samples)
            
            # Switch to moving mode if average velocity > 0.1 m/s
            if avg_velocity > 0.1 and self.detection_mode == 'stationary':
                self.get_logger().info(f'Auto-switching to MOVING mode (vel={avg_velocity:.3f} m/s)')
                self.set_detection_mode('moving')
            
            # Switch to stationary mode if average velocity < 0.05 m/s
            elif avg_velocity < 0.05 and self.detection_mode == 'moving':
                self.get_logger().info(f'Auto-switching to STATIONARY mode (vel={avg_velocity:.3f} m/s)')
                self.set_detection_mode('stationary')
            
            # Keep only recent samples
            self.velocity_samples = self.velocity_samples[-10:]

    def jack_signal_callback(self, msg):
        global jack_state
        jack_state = msg.data

    def nav_callback(self, msg):
        """Callback for navigator_nav topic - STM32 sends in mm and degrees"""
        try:
            self.robot_current_state = msg.nav_current_state
            if self.robot_current_state != 0:
                self.nav_current_x = msg.nav_current_x
                self.nav_current_y = msg.nav_current_y
                self.nav_current_angle = math.radians(msg.nav_current_angle)
            else:
                self.nav_current_x = 300
                self.nav_current_y = 1000
                self.nav_current_angle = 0.0
        except Exception as e:
            self.get_logger().error(f"Error in nav_callback: {e}")

    def extract_points(self, scan):
        """
        Extract all valid LiDAR points within arena bounds (0-3m x 0-2m).
        Returns numpy array of [x, y] points in world coordinates (meters).
        """
        valid_points = []
        
        cos_yaw = math.cos(self.nav_current_angle)
        sin_yaw = math.sin(self.nav_current_angle)
        
        # Convert robot position from mm to meters
        robot_x_m = self.nav_current_x / 1000.0
        robot_y_m = self.nav_current_y / 1000.0
        
        for i, r in enumerate(scan.ranges):
            # Skip invalid readings
            if r < 0.10 or r > 12.0:
                continue
            
            # Compute angle
            theta = scan.angle_min + i * scan.angle_increment
            
            # LiDAR frame coordinates
            x_lidar = r * math.cos(theta)
            y_lidar = r * math.sin(theta)
            
            # Transform to world frame
            x_world = cos_yaw * x_lidar - sin_yaw * y_lidar + robot_x_m
            y_world = sin_yaw * x_lidar + cos_yaw * y_lidar + robot_y_m
            
            # Filter by arena bounds
            if 0 < x_world < 3 and 0 < y_world < 2:
                valid_points.append([x_world, y_world])
        
        return np.array(valid_points)

    def find_enemy_cluster(self, clusters):
        """
        Find the cluster most likely to be the enemy beacon support.
        Uses temporal consistency with Kalman filter prediction.
        """
        best_cluster = None
        best_score = -1
        
        for cluster in clusters:
            # Calculate cluster center and radius
            center = cluster.mean(axis=0)
            radius = np.mean(np.linalg.norm(cluster - center, axis=1))
            
            # Filter by expected beacon size
            if radius < self.min_robot_radius or radius > self.max_robot_radius:
                self.get_logger().info(f"Cluster rejected: radius={radius:.4f}m (limits: {self.min_robot_radius}-{self.max_robot_radius}m), {len(cluster)} points")
                continue
            
            # Reject large jumps from Kalman prediction (outlier rejection)
            if self.kalman.initialized:
                predicted_pos = self.kalman.get_position()
                jump_distance = np.linalg.norm(center - predicted_pos)
                if jump_distance > self.max_cluster_jump:
                    self.get_logger().debug(f"Cluster rejected: jump={jump_distance:.3f}m > {self.max_cluster_jump}m")
                    continue
            
            score = 0
            
            # Factor 1: Temporal consistency with previous cluster
            if self.prev_cluster_center is not None:
                dist_prev = np.linalg.norm(center - self.prev_cluster_center)
                if dist_prev < 0.3:
                    consistency_score = 1.0 - (dist_prev / 0.3)
                    score += consistency_score * 0.25
            
            # Factor 2: Consistency with Kalman prediction (HIGHEST weight - 75%)
            if self.kalman.initialized:
                predicted_pos = self.kalman.get_position()
                dist_kalman = np.linalg.norm(center - predicted_pos)
                if dist_kalman < self.max_cluster_jump:
                    kalman_score = 1.0 - (dist_kalman / self.max_cluster_jump)
                    score += kalman_score * 0.75  # Heavily favor Kalman prediction
                else:
                    score = -1  # Reject if too far from prediction
            else:
                # If not initialized, prefer closest cluster to robot
                robot_x_m = self.nav_current_x / 1000.0
                robot_y_m = self.nav_current_y / 1000.0
                dist_robot = np.linalg.norm(center - np.array([robot_x_m, robot_y_m]))
                score += 0.5
            
            if score > best_score:
                best_score = score
                best_cluster = cluster
        
        return best_cluster

    def scan_callback(self, scan):
        """Main processing pipeline: Extract → DBSCAN → Select → Kalman → Publish"""
        global jack_state
        if True:  # Bypassed jack_state for testing
            # Stage 1: Extract valid points
            points = self.extract_points(scan)
            msg = Point()

            if len(points) == 0:
                self.handle_no_detection(msg)
                return

            # Stage 1.5: Compute adaptive eps based on median distance to robot
            robot_x_m = self.nav_current_x / 1000.0
            robot_y_m = self.nav_current_y / 1000.0
            robot_pos = np.array([robot_x_m, robot_y_m])
            
            distances = np.linalg.norm(points - robot_pos, axis=1)
            r_med = np.median(distances)
            
            # Range-dependent DBSCAN parameters
            eps_adaptive = np.clip(self.db_eps_scale * r_med, self.db_eps_min, self.db_eps_max)
            
            # Smooth min_samples formula: avoids abrupt jumps in cluster formation
            # Decreases from 4 at close range to 2 at far range
            min_samples_adaptive = int(np.clip(4 - r_med, 2, 4))

            # Range-dependent min_robot_radius
            # At far distances, sparse LiDAR points create smaller apparent radius
            # Use fixed lower bound for test object (cluster radius ~0.03-0.04m observed)
            self.min_robot_radius = self.min_robot_radius_base  # Keep at 0.02m

            # Stage 2: DBSCAN clustering with range-dependent parameters
            clustering = DBSCAN(eps=eps_adaptive, min_samples=min_samples_adaptive).fit(points)
            labels = clustering.labels_
            unique_labels = set(labels)
            
            # Separate clusters (ignore noise labeled as -1)
            clusters = [points[labels == l] for l in unique_labels if l != -1]
            
            num_noise = np.sum(labels == -1)
            
            # Periodic logging to reduce console flooding
            self.scan_count += 1
            if self.scan_count % self.log_interval == 0:
                self.get_logger().info(
                    f"DBSCAN: {len(points)} points → {len(clusters)} clusters, {num_noise} noise | "
                    f"r_med={r_med:.3f}m, eps={eps_adaptive:.3f}m, min_samples={min_samples_adaptive}"
                )

            # Stage 3: Find enemy cluster
            best_cluster = self.find_enemy_cluster(clusters)

            if best_cluster is not None:
                # Calculate cluster statistics
                center = best_cluster.mean(axis=0)
                radius = np.mean(np.linalg.norm(best_cluster - center, axis=1))
                
                # Stage 4a: Additional smoothing for stationary targets
                if self.use_heavy_smoothing:
                    self.smoothing_buffer.append(center)
                    if len(self.smoothing_buffer) > self.smoothing_buffer_size:
                        self.smoothing_buffer.pop(0)
                    
                    # Use median of buffer to reject outliers
                    if len(self.smoothing_buffer) >= 3:
                        buffer_array = np.array(self.smoothing_buffer)
                        smoothed_center = np.median(buffer_array, axis=0)
                    else:
                        smoothed_center = center
                else:
                    smoothed_center = center
                
                # Stage 4b: Kalman filter update with smoothed measurement
                if self.kalman.initialized:
                    self.kalman.predict()
                
                self.kalman.update(smoothed_center)
                filtered_pos = self.kalman.get_position()
                velocity = self.kalman.get_velocity()
                
                # Track velocity for auto mode detection
                velocity_mag = np.linalg.norm(velocity)
                self.velocity_samples.append(velocity_mag)
                self.auto_detect_motion()
                
                # Publish position (in mm)
                msg.x = filtered_pos[0] * 1000
                msg.y = filtered_pos[1] * 1000
                msg.z = 0.0
                self.enemy_position_pub.publish(msg)
                
                # Update tracking state
                self.prev_cluster_center = center
                self.consecutive_no_detection = 0
                
                # Calculate distance to robot
                robot_x_m = self.nav_current_x / 1000.0
                robot_y_m = self.nav_current_y / 1000.0
                distance_to_robot = np.linalg.norm(filtered_pos - np.array([robot_x_m, robot_y_m]))
                
                # Logging
                self.get_logger().info(f"Mode: {self.detection_mode} | Robot: ({self.nav_current_x}mm, {self.nav_current_y}mm, {math.degrees(self.nav_current_angle):.1f}°)")
                self.get_logger().info(f"Enemy cluster: {len(best_cluster)} points, radius={radius:.4f}m (expected: ~0.0785m)")
                self.get_logger().info(f"Raw center: ({center[0]:.3f}, {center[1]:.3f})m")
                if self.use_heavy_smoothing and len(self.smoothing_buffer) >= 3:
                    self.get_logger().info(f"Smoothed (median): ({smoothed_center[0]:.3f}, {smoothed_center[1]:.3f})m")
                self.get_logger().info(f"Kalman filtered: ({filtered_pos[0]:.3f}, {filtered_pos[1]:.3f})m")
                self.get_logger().info(f"Velocity: ({velocity[0]:.3f}, {velocity[1]:.3f})m/s, mag={velocity_mag:.3f}m/s")
                self.get_logger().info(f"Distance: {distance_to_robot:.3f}m")
                
                # Detection flag (within arena bounds)
                if (0 < filtered_pos[0] < 3) and (0 < filtered_pos[1] < 2):
                    self.ObstacleDetected = True
                    self.get_logger().info('Enemy Robot Detected!')
                    self.obstacle_enemy_pub.publish(Bool(data=True))
                else:
                    self.ObstacleDetected = False
                    self.obstacle_enemy_pub.publish(Bool(data=False))
            else:
                self.get_logger().info("No valid enemy cluster found")
                self.handle_no_detection(msg)

    def handle_no_detection(self, msg):
        """Handle case when no enemy detected - use Kalman prediction"""
        self.consecutive_no_detection += 1
        
        # Use Kalman prediction if initialized
        if self.kalman.initialized:
            self.kalman.predict()
            filtered_pos = self.kalman.get_position()
            msg.x = filtered_pos[0] * 1000
            msg.y = filtered_pos[1] * 1000
            msg.z = 0.0
            self.enemy_position_pub.publish(msg)
            self.get_logger().info(f"No detection, using prediction: ({filtered_pos[0]:.3f}, {filtered_pos[1]:.3f})")
        
        # Reset if no detection for too long
        if self.consecutive_no_detection > self.max_no_detection:
            self.get_logger().warn("No detection for too long, resetting Kalman filter")
            self.kalman.reset()
            self.prev_cluster_center = None
            self.consecutive_no_detection = 0
        
        self.ObstacleDetected = False
        self.obstacle_enemy_pub.publish(Bool(data=False))


def main(args=None):
    rclpy.init(args=args)
    node = LidarReaderDBSCAN()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
