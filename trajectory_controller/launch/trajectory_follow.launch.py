#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    
    # Get absolute path to waypoints
    trajectory_pkg = get_package_share_directory('trajectory_controller')
    waypoint_file = os.path.join(trajectory_pkg, 'config', 'waypoints.yaml')
    
    # Path Smoother Node - Publishes ONCE with latching (TRANSIENT_LOCAL QoS)
    path_smoother = Node(
        package='trajectory_controller',
        executable='path_smoother.py',
        name='path_smoother',
        output='screen',
        parameters=[{
            'waypoint_file': waypoint_file,
        }]
    )
    
    # Smoothed Path Visualizer Node - Continuously publishes for RViz
    path_visualizer = Node(
        package='trajectory_controller',
        executable='smoothed_path_visualizer.py',
        name='smoothed_path_visualizer',
        output='screen',
        parameters=[{
            'frame_id': 'odom',
        }]
    )
    
    # Trajectory Generation Node - Publishes ONCE with latching
    trajectory_gen = Node(
        package='trajectory_controller',
        executable='trajectory_generation.py',
        name='trajectory_generation',
        output='screen',
    )
    
    # Pure Pursuit Controller Node - ROBUST VERSION
    pure_pursuit_controller = Node(
        package='trajectory_controller',
        executable='trajectory_controller.py',
        name='trajectory_controller',
        output='screen',
        parameters=[{
            # AMR85 Physical Parameters
            'wheelbase': 0.27,
            'track_width': 0.265,
            
            # Pure Pursuit Parameters - FIXED LOOKAHEAD
            'lookahead_distance': 0.25,    # Fixed 25cm lookahead for tight tracking
            
            # Velocity Control - SLOWER for better accuracy
            'target_speed': 0.12,          # Reduced to 0.12 m/s
            'max_linear_velocity': 0.15,   # Max 0.15 m/s
            'min_linear_velocity': 0.04,   # Min speed
            'max_angular_velocity': 0.8,   # Reduced angular velocity
            
            # Control Parameters
            'goal_tolerance': 0.08,
            'path_completion_threshold': 0.9,  # Stop at 90% to avoid oscillation at end
        }]
    )
    
    # Optional: RViz for visualization
    # Uncomment to launch RViz automatically
    # rviz_config = os.path.join(trajectory_pkg, 'config', 'path_following.rviz')
    # rviz_node = Node(
    #     package='rviz2',
    #     executable='rviz2',
    #     name='rviz2',
    #     arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
    #     output='screen'
    # )
    
    return LaunchDescription([
        path_smoother,
        path_visualizer,
        trajectory_gen,
        pure_pursuit_controller,
        # rviz_node,  # Uncomment to auto-launch RViz
    ])