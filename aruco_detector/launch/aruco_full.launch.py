"""
aruco_full.launch.py  —  starts both the detector and the navigator together.
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([

        # ── ArUco detector ────────────────────────────────────────────────────
        Node(
            package='aruco_detector',
            executable='aruco_detector_node',
            name='aruco_detector',
            output='screen',
            parameters=[{
                'marker_size':       0.10,
                'dictionary_id':     0,
                'publish_debug_img': True,
                'camera_frame':      'camera_rgb_optical_frame',
            }],
            remappings=[
                ('/camera/image_raw',   '/camera/image_raw'),
                ('/camera/camera_info', '/camera/camera_info'),
            ],
        ),

        # ── ArUco map + navigator ─────────────────────────────────────────────
        Node(
            package='aruco_detector',
            executable='aruco_navigator_node',
            name='aruco_navigator',
            output='screen',
            parameters=[{
                'map_frame':         'map',
                'robot_frame':       'base_link',
                'camera_frame':      'camera_rgb_optical_frame',
                'nav_standoff_dist': 0.1,
                'pose_avg_window':   5,
                'marker_lifetime':   0.0,
            }],
        ),

    ])
