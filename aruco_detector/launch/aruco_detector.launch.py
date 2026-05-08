from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='aruco_detector',
            executable='aruco_detector_node',
            name='aruco_detector',
            output='screen',
            parameters=[{
                'marker_size':       0.05,    # metres – measure your printed marker
                'dictionary_id':     0,       # 0 = DICT_4X4_50
                'publish_debug_img': True,
                'camera_frame':      'camera_optical_frame',
            }],
            remappings=[
                ('/camera/image_raw',   '/camera/image_raw'),
                ('/camera/camera_info', '/camera/camera_info'),
            ]
        ),
    ])
