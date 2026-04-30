#!/usr/bin/env python3
"""
robo_chef_bringup.launch.py — Launches UR3e driver + MoveIt2 + grab_part node.

Usage:
    ros2 launch robo_chef_bringup.launch.py robot_ip:=<ROBOT_IP>

Before running:
    1. export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    2. Make sure the External Control program is ready on the pendant
    3. After this launch starts, press Play on the pendant
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # ====================================================================
    #  Step 1: UR robot driver
    # ====================================================================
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

    # ====================================================================
    #  Step 2: MoveIt2 (delayed 5 seconds to let driver start first)
    # ====================================================================
    ur_moveit = TimerAction(
        period=15.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare("ur_moveit_config"),
                        "launch",
                        "ur_moveit.launch.py",
                    ])
                ),
                launch_arguments={
                    "ur_type": "ur3e",
                    "robot_ip": "10.3.4.12",
                    "warehouse_sqlite_path": os.path.expanduser("~/.ros/warehouse_ros.sqlite"), 
                    "launch_rviz": "true",
                }.items(),
            ),
        ],
    )

    # ====================================================================
    #  Step 3: grab_part node (delayed 10 seconds to let MoveIt2 start)
    # ====================================================================
    grab_part_node = TimerAction(
        period=30.0,
        actions=[
            Node(
                package="roboChef",
                executable="grab_part",
                name="grab_part",
                output="screen",
            ),
        ],
    )

    # ====================================================================
    #  Step 4: state machine node (delayed 12 seconds)
    # ====================================================================
    state_machine_node = TimerAction(
        period=35.0,
        actions=[
            Node(
                package="roboChef",
                executable="state_machine",
                name="state_machine",
                output="screen",
            ),
        ],
    )

    ld = LaunchDescription()
    ld.add_action(ur_control)
    ld.add_action(ur_moveit)
    #ld.add_action(grab_part_node)
    #ld.add_action(state_machine_node)
    return ld


