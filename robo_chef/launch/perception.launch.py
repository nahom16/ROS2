from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # 1. Camera
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='usb_cam',
            parameters=[{
                'video_device': '/dev/video0',
                'pixel_format': 'mjpeg2rgb',
                'image_width': 640,
                'image_height': 480,
                'camera_info_url': 'file:///home/roboticslab/.ros/camera_info/usb_cam.yaml',
        }],
        ),

        # 2. Static transform: base_link → camera_link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='arm_to_camera_tf',
            arguments=[
                '--x', '0.528',
                '--y', '0.081',
                '--z', '0.885',
                '--roll', '0.0',
                '--pitch', '1.5708',
                '--yaw', '0.0',
                '--frame-id', 'base_link',
                '--child-frame-id', 'camera_link',
            ],
        ),

        # 3. Static transform: camera_link → camera_optical_frame
        # ↓↓↓ THIS IS THE ONE THAT'S MISSING ↓↓↓
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_link_to_optical_tf',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--roll', '-1.5708',
                '--pitch', '0',
                '--yaw', '-1.5708',
                '--frame-id', 'camera_link',
                '--child-frame-id', 'camera_optical_frame',
            ],
        ),

        # 4. QR detector
        Node(
            package='robo_chef',
            executable='qr_detector',
            name='qr_detector',
            parameters=[{
                'qr_size': 0.16,
            }],
        ),
    ])
