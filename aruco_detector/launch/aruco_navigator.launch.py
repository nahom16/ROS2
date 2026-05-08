from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='aruco_detector',
            executable='aruco_navigator_node',
            name='aruco_navigator',
            output='screen',
            parameters=[{
                'map_frame':         'map',
                'robot_frame':       'base_footprint',
                'camera_frame':      'openni_rgb_optical_frame',
                'nav_standoff_dist': 0.2,    # metres in front of tag
                'pose_avg_window':   5,       # rolling average over N readings
                'marker_lifetime':   0.0,     # 0 = keep RViz markers forever
            }],
        ),
    ])
