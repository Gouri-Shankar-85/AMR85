#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import Twist
import math
import numpy as np

class RobustPurePursuitController(Node):
    """
    Robust Pure Pursuit Controller - prevents oscillation and backwards tracking
    """
    def __init__(self):
        super().__init__('trajectory_controller')
        
        # AMR85 Robot Physical Parameters
        self.declare_parameter('wheelbase', 0.27)
        self.declare_parameter('track_width', 0.265)
        
        # Pure Pursuit Parameters - CRITICAL: Smaller lookahead for better tracking
        self.declare_parameter('lookahead_distance', 0.25)  # Fixed lookahead (not dynamic)
        
        # Velocity Limits - Slower for better control
        self.declare_parameter('target_speed', 0.12)  # Reduced speed
        self.declare_parameter('max_linear_velocity', 0.15)
        self.declare_parameter('min_linear_velocity', 0.04)
        self.declare_parameter('max_angular_velocity', 0.8)  # Reduced rotation
        
        # Control Parameters
        self.declare_parameter('goal_tolerance', 0.08)
        self.declare_parameter('path_completion_threshold', 0.9)  # 90% of path
        
        # Get parameters
        self.wheelbase = self.get_parameter('wheelbase').value
        self.track_width = self.get_parameter('track_width').value
        self.lookahead = self.get_parameter('lookahead_distance').value
        self.target_speed = self.get_parameter('target_speed').value
        self.max_linear_vel = self.get_parameter('max_linear_velocity').value
        self.min_linear_vel = self.get_parameter('min_linear_velocity').value
        self.max_angular_vel = self.get_parameter('max_angular_velocity').value
        self.goal_tolerance = self.get_parameter('goal_tolerance').value
        self.path_threshold = self.get_parameter('path_completion_threshold').value
        
        # State variables
        self.current_pose = None
        self.trajectory = []
        self.goal_reached = False
        self.trajectory_received = False
        self.current_velocity = 0.0
        
        # Path tracking - STRICT forward-only tracking
        self.current_waypoint_index = 0
        self.last_progress_time = None
        
        # Subscribers
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        
        qos_profile = rclpy.qos.QoSProfile(
            depth=10,
            durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.trajectory_sub = self.create_subscription(
            Path, 'time_parameterized_trajectory',
            self.trajectory_callback, qos_profile
        )
        
        # Publisher
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # Control loop (50 Hz)
        self.dt = 0.02
        self.control_timer = self.create_timer(self.dt, self.control_loop)
        
        self.get_logger().info('=' * 60)
        self.get_logger().info('Robust Pure Pursuit Controller Initialized')
        self.get_logger().info(f'Lookahead: {self.lookahead}m | Speed: {self.target_speed} m/s')
        self.get_logger().info('=' * 60)
    
    def odom_callback(self, msg):
        """Store current robot pose"""
        self.current_pose = {
            'x': msg.pose.pose.position.x,
            'y': msg.pose.pose.position.y,
            'theta': self.quaternion_to_yaw(msg.pose.pose.orientation),
            'v': math.sqrt(msg.twist.twist.linear.x**2 + msg.twist.twist.linear.y**2)
        }
    
    def trajectory_callback(self, msg):
        """Store trajectory - only first time"""
        if self.trajectory_received:
            return
            
        self.trajectory = []
        for pose in msg.poses:
            self.trajectory.append({
                'x': pose.pose.position.x,
                'y': pose.pose.position.y
            })
        
        self.goal_reached = False
        self.trajectory_received = True
        self.current_waypoint_index = 0
        self.last_progress_time = self.get_clock().now()
        
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'✓ Trajectory: {len(self.trajectory)} waypoints')
        
        if len(self.trajectory) >= 2:
            start = self.trajectory[0]
            end = self.trajectory[-1]
            self.get_logger().info(f'  Start: ({start["x"]:.2f}, {start["y"]:.2f})')
            self.get_logger().info(f'  Goal:  ({end["x"]:.2f}, {end["y"]:.2f})')
        
        self.get_logger().info('=' * 60)
    
    def quaternion_to_yaw(self, q):
        """Convert quaternion to yaw"""
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)
    
    def distance(self, x1, y1, x2, y2):
        """Euclidean distance"""
        return math.sqrt((x2 - x1)**2 + (y2 - y1)**2)
    
    def normalize_angle(self, angle):
        """Normalize to [-pi, pi]"""
        return math.atan2(math.sin(angle), math.cos(angle))
    
    def find_lookahead_point(self):
        """
        ROBUST VERSION: Find lookahead point using STRICT forward-only search
        Never goes backwards - always moves forward along path
        """
        if not self.trajectory or not self.current_pose:
            return None, None
        
        current_x = self.current_pose['x']
        current_y = self.current_pose['y']
        
        # Start from current waypoint index (never go backwards)
        search_start = self.current_waypoint_index
        
        # First, update current waypoint to closest point AHEAD
        min_dist = float('inf')
        closest_idx = search_start
        
        # Search within a small forward window only
        search_window = min(10, len(self.trajectory) - search_start)
        
        for i in range(search_start, min(search_start + search_window, len(self.trajectory))):
            wp = self.trajectory[i]
            dist = self.distance(current_x, current_y, wp['x'], wp['y'])
            
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
        
        # Update current waypoint only if we found something ahead
        if closest_idx >= self.current_waypoint_index:
            self.current_waypoint_index = closest_idx
        
        # Now find lookahead point from current waypoint
        cumulative_dist = 0.0
        lookahead_idx = self.current_waypoint_index
        
        # Accumulate distance until we reach lookahead distance
        for i in range(self.current_waypoint_index, len(self.trajectory) - 1):
            p1 = self.trajectory[i]
            p2 = self.trajectory[i + 1]
            
            segment_dist = self.distance(p1['x'], p1['y'], p2['x'], p2['y'])
            
            if cumulative_dist + segment_dist >= self.lookahead:
                # Interpolate point at exact lookahead distance
                remaining = self.lookahead - cumulative_dist
                ratio = remaining / segment_dist if segment_dist > 0 else 0
                
                lookahead_point = {
                    'x': p1['x'] + ratio * (p2['x'] - p1['x']),
                    'y': p1['y'] + ratio * (p2['y'] - p1['y'])
                }
                lookahead_idx = i
                return lookahead_point, lookahead_idx
            
            cumulative_dist += segment_dist
        
        # If we're near the end, use the last point
        return self.trajectory[-1], len(self.trajectory) - 1
    
    def compute_steering_angle(self, target_point):
        """
        Compute steering angle to target point using pure pursuit geometry
        """
        if not self.current_pose or not target_point:
            return 0.0
        
        # Vector from robot to target
        dx = target_point['x'] - self.current_pose['x']
        dy = target_point['y'] - self.current_pose['y']
        
        # Angle to target in global frame
        target_angle = math.atan2(dy, dx)
        
        # Heading error (angle difference)
        alpha = self.normalize_angle(target_angle - self.current_pose['theta'])
        
        return alpha
    
    def compute_velocities(self, alpha, distance_to_goal):
        """
        Compute linear and angular velocities
        """
        # Base linear velocity with distance-based slowdown
        if distance_to_goal < 0.4:
            linear_vel = self.target_speed * (distance_to_goal / 0.4)
            linear_vel = max(linear_vel, self.min_linear_vel)
        else:
            linear_vel = self.target_speed
        
        # Reduce speed when turning sharply
        if abs(alpha) > math.radians(20):
            linear_vel *= 0.7
        if abs(alpha) > math.radians(40):
            linear_vel *= 0.5
        
        # Angular velocity proportional to heading error
        # Simple proportional control: ω = k * alpha
        k_angular = 2.0  # Proportional gain
        angular_vel = k_angular * alpha
        
        # Limit velocities
        linear_vel = np.clip(linear_vel, self.min_linear_vel, self.max_linear_vel)
        angular_vel = np.clip(angular_vel, -self.max_angular_vel, self.max_angular_vel)
        
        return linear_vel, angular_vel
    
    def control_loop(self):
        """Main control loop"""
        if self.goal_reached or not self.trajectory or not self.current_pose:
            return
        
        # Check if goal reached
        goal = self.trajectory[-1]
        distance_to_goal = self.distance(
            self.current_pose['x'], self.current_pose['y'],
            goal['x'], goal['y']
        )
        
        # Also check if we've completed most of the path
        progress_ratio = self.current_waypoint_index / len(self.trajectory)
        
        if distance_to_goal < self.goal_tolerance or progress_ratio > self.path_threshold:
            self.goal_reached = True
            self.publish_velocity(0.0, 0.0)
            self.get_logger().info('=' * 60)
            self.get_logger().info('🎯 GOAL REACHED!')
            self.get_logger().info(f'   Final error: {distance_to_goal*100:.1f} cm')
            self.get_logger().info(f'   Path completion: {progress_ratio*100:.1f}%')
            self.get_logger().info('=' * 60)
            return
        
        # Find lookahead point
        lookahead_point, lookahead_idx = self.find_lookahead_point()
        
        if lookahead_point is None:
            self.get_logger().warning('No lookahead point found')
            return
        
        # Compute steering angle
        alpha = self.compute_steering_angle(lookahead_point)
        
        # Compute velocities
        linear_vel, angular_vel = self.compute_velocities(alpha, distance_to_goal)
        
        # Publish commands
        self.publish_velocity(linear_vel, angular_vel)
        
        # Calculate cross-track error for monitoring
        # Distance from robot to closest point on path
        closest_wp = self.trajectory[self.current_waypoint_index]
        cross_track_error = self.distance(
            self.current_pose['x'], self.current_pose['y'],
            closest_wp['x'], closest_wp['y']
        )
        
        # Log
        progress = (self.current_waypoint_index / len(self.trajectory)) * 100
        
        self.get_logger().info(
            f'[{progress:5.1f}%] WP:{self.current_waypoint_index:3d}/{len(self.trajectory)} | '
            f'Goal:{distance_to_goal:.2f}m | '
            f'CTE:{cross_track_error*100:5.1f}cm | '
            f'α:{math.degrees(alpha):+5.1f}° | '
            f'v={linear_vel:.2f} ω={angular_vel:.2f}',
            throttle_duration_sec=0.5
        )
    
    def publish_velocity(self, linear, angular):
        """Publish velocity command"""
        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.cmd_vel_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = RobustPurePursuitController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Stopped by user')
    finally:
        node.publish_velocity(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()