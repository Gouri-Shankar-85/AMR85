from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    
    # Define paths
    urdf_path = PathJoinSubstitution([
        FindPackageShare('amr85_description'),
        'urdf',
        'amr85.urdf.xacro'
    ])
    
    gazebo_config_path = PathJoinSubstitution([
        FindPackageShare('amr85_gazebo'),
        'config',
        'gz_to_ros_bridge.yaml'
    ])
    
    use_sim_time = True
    
    # # Include Controller Launch File
    # gz_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         PathJoinSubstitution([
    #             FindPackageShare('amr85_gazebo'),
    #             'launch',
    #             'amr85_gz.launch.py'
    #         ])
    #     ])
    # )
    
    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': Command(['xacro ', urdf_path]),
            'use_sim_time': use_sim_time
        }]
    )
    
    # Gazebo Spawn Entity
    gazebo_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-z', '0.05'],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )
    
    # ROS-Gazebo Bridge
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': gazebo_config_path,
            'use_sim_time': use_sim_time
        }],
        output='screen'
    )
    
    # # Include Controller Launch File
    # controller_launch = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource([
    #         PathJoinSubstitution([
    #             FindPackageShare('amr85_bringup'),
    #             'launch',
    #             'amr85_controller.launch.py'
    #         ])
    #     ])
    # )
    
    joint_state_pubisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )
 
    return LaunchDescription([
        # gz_launch,
        robot_state_publisher,
        gazebo_spawn_entity,
        ros_gz_bridge,
        joint_state_pubisher_node,
        # controller_launch,
    ])