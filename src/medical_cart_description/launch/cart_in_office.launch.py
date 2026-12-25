#!/usr/bin/env python3
"""Quick test: spawn the medical supply cart in the existing office_demo/office.world.

Run:
    ros2 launch medical_cart_description cart_in_office.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    cart_pkg = get_package_share_directory('medical_cart_description')
    office_world = os.path.expanduser('~/ros2_ws/office_demo/office.world')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(cart_pkg, 'launch', 'hospital_cart.launch.py')),
            launch_arguments={
                'world': office_world,
                'x_pose': '-5.0',
                'y_pose': '-0.3',
                'yaw': '0.0',
            }.items()),
    ])

