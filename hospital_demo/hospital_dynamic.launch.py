#!/usr/bin/env python3
"""Hospital world with 4 dynamic pedestrians + autonomous medical supply cart.

Reuses medical_cart_description/launch/hospital_cart.launch.py and
hospital_demo/walker_patrol.py.

Run:
    ros2 launch ~/ros2_ws/hospital_demo/hospital_dynamic.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource

HERE = os.path.dirname(os.path.realpath(__file__))
PATROL_SCRIPT = os.path.join(HERE, 'walker_patrol.py')

# (name, axis, distance_m, speed_m_s, pause_s) — matched to hospital_dynamic.world poses
WALKERS = [
    ('walker_1', 'x',   7.0, 0.35, 1.0),   # Lobby across front of nurses station
    ('walker_2', 'y', -16.0, 0.40, 1.0),   # Right main corridor
    ('walker_3', 'y', -14.0, 0.38, 1.0),   # Left main corridor
    ('walker_4', 'x',   7.0, 0.32, 1.2),   # South corridor
]


def generate_launch_description():
    cart_cmd_vel_topic = LaunchConfiguration('cart_cmd_vel_topic')
    follow_demo = LaunchConfiguration('follow_demo')
    cart_pkg = get_package_share_directory('medical_cart_description')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(cart_pkg, 'launch', 'hospital_cart.launch.py')),
        launch_arguments={
            'world': os.path.join(HERE, 'hospital_dynamic.world'),
            'cart_cmd_vel_topic': cart_cmd_vel_topic,
        }.items())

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

    # Wait 10s so Gazebo finishes loading and spawns medical_cart cleanly first
    return LaunchDescription([DeclareLaunchArgument('cart_cmd_vel_topic', default_value='cmd_vel'),
                              DeclareLaunchArgument(
                                  'follow_demo',
                                  default_value='false'
                              ),
                              gazebo, TimerAction(period=10.0, actions=patrols)])

