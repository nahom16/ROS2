#!/usr/bin/env python3
"""
driver_and_server.launch.py — Launches UR3e driver + order web server.

Usage:
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    ros2 launch roboChef driver_and_server.launch.py

After launching:
    1. Press Play on the teach pendant
    2. Open http://10.3.13.215:5000 in a browser
    3. In another terminal, run the second launch file
"""

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ld = LaunchDescription()

    # UR3e driver
    ur_control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("ur_robot_driver"),
                "launch",
                "ur_control.launch.py",
            ])
        ),
        launch_arguments={
            "ur_type": "ur3e",
            "robot_ip": "10.3.4.12",
            "kinematics_params": os.path.expanduser("~/my_robot_calibration.yaml"),
            "launch_rviz": "false",
        }.items(),
    )
    ld.add_action(ur_control)

    # Order web server
    order_server = Node(
        package="robo_chef",
        executable="order_server",
        name="order_server",
        output="screen",
    )
    ld.add_action(order_server)

    return ld
