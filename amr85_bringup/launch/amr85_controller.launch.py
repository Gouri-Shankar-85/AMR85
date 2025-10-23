#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    
    # Robot controllers configuration
    robot_controllers = PathJoinSubstitution([
        FindPackageShare('amr85_bringup'),
        'config',
        'amr85_controllers.yaml',
    ])

    # Controller manager parameters
    controller_manager_params = {'use_sim_time': True}

    # Joint State Broadcaster
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        parameters=[controller_manager_params],
    )

    # Diff Drive Controller
    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["amr85_diff_drive_controller", "-c", "/controller_manager"],
        parameters=[controller_manager_params],
    )

    # Delay start of controllers after joint_state_broadcaster
    delay_diff_drive_after_joint_state = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_controller_spawner],
        )
    )

    nodes = [
        joint_state_broadcaster_spawner,
        delay_diff_drive_after_joint_state,
    ]

    return LaunchDescription(nodes)