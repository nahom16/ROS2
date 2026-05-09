from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import PushRosNamespace
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    aruco_share = get_package_share_directory('aruco_detector')
    robo_chef_share = get_package_share_directory('robo_chef')
    robo_waiter_share = get_package_share_directory('robo_waiter')

    aruco_navigator_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(aruco_share, 'launch', 'aruco_navigator.launch.py')
        )
    )

    move_it = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(robo_chef_share, 'launch', 'moveit_nodes.launch.py')
        )
    )

    driver_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(robo_chef_share, 'launch', 'driver_server.launch.py')
        )
    )

    nav2_fixed_map_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(robo_waiter_share, 'launch', 'nav2_fixed_map.launch.py')
        ),
    )

    return LaunchDescription([
        aruco_navigator_launch,
        nav2_fixed_map_launch,
        driver_server,
        move_it,
    ])
