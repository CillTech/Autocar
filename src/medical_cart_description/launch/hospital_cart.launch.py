#!/usr/bin/env python3
# Mở Gazebo với bản đồ bệnh viện, spawn xe đẩy y tế và bật node chuyển LiDAR 3D (/points -> /scan_3d)
import os

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cart_pkg = get_package_share_directory('medical_cart_description')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')

    try:
        hospital_pkg = get_package_share_directory('aws_robomaker_hospital_world')
        default_world = os.path.join(hospital_pkg, 'worlds', 'hospital.world')
        model_paths = [
            os.path.join(hospital_pkg, 'models'),
            os.path.join(hospital_pkg, 'fuel_models'),
        ]
    except PackageNotFoundError:
        default_world = ''
        model_paths = []

    world = LaunchConfiguration('world')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw = LaunchConfiguration('yaw')
    use_sim_time = LaunchConfiguration('use_sim_time')
    cart_cmd_vel_topic = LaunchConfiguration('cart_cmd_vel_topic')

    prev_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    all_paths = [p for p in model_paths if os.path.isdir(p)]
    if prev_model_path:
        all_paths.append(prev_model_path)
    gazebo_model_path = ':'.join(all_paths)

    xacro_file = os.path.join(cart_pkg, 'urdf', 'medical_cart.urdf.xacro')
    robot_description = {'robot_description': Command(['xacro ', xacro_file, ' cart_cmd_vel_topic:=', cart_cmd_vel_topic])}

    actions = [
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('x_pose', default_value='0.0'),
        DeclareLaunchArgument('y_pose', default_value='12.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('cart_cmd_vel_topic', default_value='cmd_vel'),
    ]

    if gazebo_model_path:
        actions.append(SetEnvironmentVariable('GAZEBO_MODEL_PATH', gazebo_model_path))

    actions.extend([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_dir, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': world}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_dir, 'launch', 'gzclient.launch.py'))),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[robot_description, {'use_sim_time': use_sim_time}],
            output='screen'),
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-topic', 'robot_description',
                '-entity', 'medical_cart',
                '-x', x_pose,
                '-y', y_pose,
                '-z', '0.02',
                '-Y', yaw,
                '-timeout', '90',
            ],
            output='screen'),
        # Node ép đám mây điểm 3D (/points) thành lát cắt 2D (/scan_3d) trong dải cao 0.35 - 1.25 m
        # để Nav2 costmap phát hiện vật cản lửng/cao (giường, bàn, tay đẩy) mà bỏ qua mặt sàn & trần
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            remappings=[
                ('cloud_in', '/points'),
                ('scan', '/scan_3d'),
            ],
            parameters=[{
                'use_sim_time': use_sim_time,
                'target_frame': 'base_footprint',
                'transform_tolerance': 0.05,
                'min_height': 0.35,
                'max_height': 1.25,
                'angle_min': -3.14159,
                'angle_max': 3.14159,
                'angle_increment': 0.0349,
                'scan_time': 0.125,
                'range_min': 0.45,
                'range_max': 6.0,
                'use_inf': True,
            }],
            output='screen'),
    ])

    return LaunchDescription(actions)

