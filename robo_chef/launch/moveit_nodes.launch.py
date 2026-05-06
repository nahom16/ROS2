#!/usr/bin/env python3
"""
moveit_and_nodes.launch.py — Launches MoveIt2 + grab_part + state_machine.

Run AFTER driver_and_server.launch.py is running and pendant is playing.

Usage:
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    ros2 launch roboChef moveit_and_nodes.launch.py
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ld = LaunchDescription()

    # MoveIt2
    ur_moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("ur_moveit_config"),
                "launch",
                "ur_moveit.launch.py",
            ])
        ),
        launch_arguments={
            "ur_type": "ur3e",
            "launch_rviz": "true",
        }.items(),
    )
    ld.add_action(ur_moveit)

    # grab_part (delayed 10 seconds for MoveIt2 to start)
    grab_part_node = TimerAction(
        period=10.0,
        actions=[
            Node(
                package="robo_chef",
                executable="grab_part",
                name="grab_part",
                output="screen",
            ),
        ],
    )
    ld.add_action(grab_part_node)

    # state_machine (delayed 15 seconds)
    state_machine_node = TimerAction(
        period=15.0,
        actions=[
            Node(
                package="robo_chef",
                executable="state_machine",
                name="state_machine",
                output="screen",
            ),
        ],
    )
    ld.add_action(state_machine_node)

    return ld
