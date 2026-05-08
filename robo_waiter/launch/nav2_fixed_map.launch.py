from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    # --- Tab 2: turtle_bridge.py (rosbridge client) ---
    turtle_bridge = Node(
        package='robo_waiter',
        executable='turtle_bridge',
        name='turtle_birge',
        output='screen'
    )

    # --- Tab 4: RViz2 ---
    rviz2 = ExecuteProcess(
        cmd=['rviz2'],
        output='screen'
    )

    # --- Tab 5: Nav2 ---
    pkg_share = get_package_share_directory('robo_waiter')
    map = os.path.join(pkg_share, 'maps', 'hallway.yaml')
    nav2_dir = get_package_share_directory('nav2_bringup')
    nav2_params = os.path.join(pkg_share, 'resource', 'nav2_params.yaml')
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'false',
            'params_file': nav2_params,
            'map': map,
        }.items()
    )

    return LaunchDescription([
        turtle_bridge,
        rviz2,
        nav2_launch
    ])

