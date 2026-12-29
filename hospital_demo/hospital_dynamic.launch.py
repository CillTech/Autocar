#!/usr/bin/env python3
# Launch tổng cho môi trường bệnh viện: gọi Gazebo + xe đẩy y tế + 4 người đi tuần (walker_1..4)
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource

HERE = os.path.dirname(os.path.realpath(__file__))
PATROL_SCRIPT = os.path.join(HERE, 'walker_patrol.py')

# Cấu hình 4 người đi tuần: (tên model, trục đi, quãng đường m, tốc độ m/s, thời gian nghỉ đầu làn s)
WALKERS = [
    ('walker_1', 'x',   7.0, 0.35, 1.0),   # Sảnh trước trạm điều dưỡng
    ('walker_2', 'y', -16.0, 0.40, 1.0),   # Hành lang chính bên phải
    ('walker_3', 'y', -14.0, 0.38, 1.0),   # Hành lang chính bên trái
    ('walker_4', 'x',   7.0, 0.32, 1.2),   # Hành lang phía nam
]


def generate_launch_description():
    # cart_cmd_vel_topic: 'cmd_vel' (Nav2 lái thẳng) hoặc '/cmd_vel_cart' (qua mode_manager)
    # follow_demo: 'true' sẽ hạ tốc độ người xuống 0.25 m/s và nghỉ 4.5s để dễ test Follow-Me
    cart_cmd_vel_topic = LaunchConfiguration('cart_cmd_vel_topic')
    follow_demo = LaunchConfiguration('follow_demo')
    cart_pkg = get_package_share_directory('medical_cart_description')

    # Mở Gazebo + spawn xe đẩy y tế từ gói medical_cart_description
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(cart_pkg, 'launch', 'hospital_cart.launch.py')),
        launch_arguments={
            'world': os.path.join(HERE, 'hospital_dynamic.world'),
            'cart_cmd_vel_topic': cart_cmd_vel_topic,
        }.items())

    # Tạo 4 tiến trình walker_patrol.py điều khiển 4 người đi lại
    patrols = [
        ExecuteProcess(
            cmd=[
                'python3', PATROL_SCRIPT,
                '--name', name,
                '--axis', axis,
                '--distance', str(dist),
                '--speed', str(speed),
                '--pause', str(pause),
            ] + ['--follow-demo', follow_demo],
            output='screen')
        for name, axis, dist, speed, pause in WALKERS
    ]

    # Trễ 10s để Gazebo nạp xong bản đồ và spawn xe sạch sẽ rồi mới cho 4 người bắt đầu đi
    return LaunchDescription([
        DeclareLaunchArgument('cart_cmd_vel_topic', default_value='cmd_vel'),
        DeclareLaunchArgument('follow_demo', default_value='false'),
        gazebo,
        TimerAction(period=10.0, actions=patrols),
    ])

