#!/usr/bin/env python3
"""
ROS 2 node that detects ArUco markers and publishes their estimated 6-DOF pose.
Compatible with OpenCV 4.6 (uses the legacy aruco API).

Subscribes to:
  /camera/image_raw        (sensor_msgs/Image)
  /camera/camera_info      (sensor_msgs/CameraInfo)

Publishes to:
  /aruco/poses             (geometry_msgs/PoseArray)      - all marker poses
  /aruco/image_debug       (sensor_msgs/Image)            - annotated image (optional)

Parameters:
  marker_size        (float, default 0.05)    physical side length of marker in metres
  dictionary_id      (int,   default 0)       ArUco dictionary (0 = DICT_4X4_50)
  publish_debug_img  (bool,  default True)    draw detections on a debug image
  camera_frame       (str,   default "camera_optical_frame")
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import cv2
import numpy as np
from cv2 import aruco

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseArray, Pose
from std_msgs.msg import Header, Int32MultiArray
from cv_bridge import CvBridge

# Map integer parameter → cv2.aruco dictionary constant
ARUCO_DICT_MAP = {
    0:  aruco.DICT_4X4_50,
    1:  aruco.DICT_4X4_100,
    2:  aruco.DICT_4X4_250,
    3:  aruco.DICT_4X4_1000,
    4:  aruco.DICT_5X5_50,
    5:  aruco.DICT_5X5_100,
    6:  aruco.DICT_5X5_250,
    7:  aruco.DICT_5X5_1000,
    8:  aruco.DICT_6X6_50,
    9:  aruco.DICT_6X6_100,
    10: aruco.DICT_6X6_250,
    11: aruco.DICT_6X6_1000,
    12: aruco.DICT_7X7_50,
    13: aruco.DICT_7X7_100,
    14: aruco.DICT_7X7_250,
    15: aruco.DICT_7X7_1000,
    16: aruco.DICT_ARUCO_ORIGINAL,
}


def rvec_tvec_to_pose(rvec: np.ndarray, tvec: np.ndarray) -> Pose:
    """Convert OpenCV rotation/translation vectors to a geometry_msgs/Pose."""
    pose = Pose()

    # Translation
    pose.position.x = float(tvec[0])
    pose.position.y = float(tvec[1])
    pose.position.z = float(tvec[2])

    # Rotation vector → rotation matrix → quaternion
    rot_mat, _ = cv2.Rodrigues(rvec)
    # Build 4x4 homogeneous matrix
    hom = np.eye(4)
    hom[:3, :3] = rot_mat

    # Quaternion from rotation matrix (Shepperd method)
    m = hom
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > 0:
        s = 0.5 / np.sqrt(t + 1.0)
        w = 0.25 / s
        x = (m[2, 1] - m[1, 2]) * s
        y = (m[0, 2] - m[2, 0]) * s
        z = (m[1, 0] - m[0, 1]) * s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s

    pose.orientation.x = x
    pose.orientation.y = y
    pose.orientation.z = z
    pose.orientation.w = w
    return pose


class ArucoDetectorNode(Node):

    def __init__(self):
        super().__init__('aruco_detector')

        # ── Parameters ────────────────────────────────────────────────────────
        self.declare_parameter('marker_size',       0.05)
        self.declare_parameter('dictionary_id',     0)
        self.declare_parameter('publish_debug_img', True)
        self.declare_parameter('camera_frame',      'camera_optical_frame')

        self.marker_size       = self.get_parameter('marker_size').value
        dict_id                = self.get_parameter('dictionary_id').value
        self.publish_debug_img = self.get_parameter('publish_debug_img').value
        self.camera_frame      = self.get_parameter('camera_frame').value

        # ── ArUco setup (OpenCV 4.6 legacy API) ──────────────────────────────
        aruco_dict_const  = ARUCO_DICT_MAP.get(dict_id, aruco.DICT_4X4_50)
        self.aruco_dict   = aruco.Dictionary_get(aruco_dict_const)
        self.aruco_params = aruco.DetectorParameters_create()

        # ── Camera intrinsics (filled when CameraInfo arrives) ────────────────
        self.camera_matrix   = None
        self.dist_coeffs     = None
        self.camera_info_rcv = False

        # ── CV Bridge ────────────────────────────────────────────────────────
        self.bridge = CvBridge()

        # ── QoS ──────────────────────────────────────────────────────────────
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # ── Subscribers ───────────────────────────────────────────────────────
        self.create_subscription(
            CameraInfo, '/camera/camera_info',
            self.camera_info_cb, sensor_qos)

        self.create_subscription(
            Image, '/camera/image_raw',
            self.image_cb, sensor_qos)

        # ── Publishers ────────────────────────────────────────────────────────
        self.poses_pub = self.create_publisher(
            PoseArray, '/aruco/poses', 10)

        # Parallel topic: marker IDs in the same order as /aruco/poses
        self.ids_pub = self.create_publisher(
            Int32MultiArray, '/aruco/ids', 10)

        if self.publish_debug_img:
            self.debug_pub = self.create_publisher(
                Image, '/aruco/image_debug', sensor_qos)

        self.get_logger().info(
            f'ArUco detector ready | dict_id={dict_id} '
            f'marker_size={self.marker_size} m'
        )

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def camera_info_cb(self, msg: CameraInfo):
        if self.camera_info_rcv:
            return  # only need it once
        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs   = np.array(msg.d, dtype=np.float64)
        self.camera_info_rcv = True
        self.get_logger().info('Camera intrinsics received.')

    def image_cb(self, msg: Image):
        if not self.camera_info_rcv:
            self.get_logger().warn(
                'Waiting for camera_info ...', throttle_duration_sec=5.0)
            return

        # Convert ROS image → OpenCV BGR
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Detect markers (OpenCV 4.6 legacy API)
        corners, ids, rejected = aruco.detectMarkers(
            gray, self.aruco_dict, parameters=self.aruco_params)

        header = Header()
        header.stamp  = msg.header.stamp
        header.frame_id = self.camera_frame

        pose_array = PoseArray()
        pose_array.header = header

        if ids is not None and len(ids) > 0:
            detected_ids = []
            for i, marker_id in enumerate(ids.flatten()):
                # Estimate pose for each marker
                rvec, tvec, _ = aruco.estimatePoseSingleMarkers(
                    corners[i:i+1],
                    self.marker_size,
                    self.camera_matrix,
                    self.dist_coeffs
                )
                rvec = rvec[0][0]
                tvec = tvec[0][0]

                pose = rvec_tvec_to_pose(rvec, tvec)
                pose_array.poses.append(pose)
                detected_ids.append(int(marker_id))

                self.get_logger().info(
                    f'  ID {marker_id:3d} | '
                    f'x={tvec[0]:+.3f} y={tvec[1]:+.3f} z={tvec[2]:+.3f} m',
                    throttle_duration_sec=0.5
                )

            ids_msg = Int32MultiArray()
            ids_msg.data = detected_ids
            self.ids_pub.publish(ids_msg)

            if self.publish_debug_img:
                aruco.drawDetectedMarkers(frame, corners, ids)
                for i in range(len(ids)):
                    rvec, tvec, _ = aruco.estimatePoseSingleMarkers(
                        corners[i:i+1],
                        self.marker_size,
                        self.camera_matrix,
                        self.dist_coeffs
                    )
                    cv2.drawFrameAxes(
                        frame, self.camera_matrix, self.dist_coeffs,
                        rvec[0], tvec[0], self.marker_size * 0.5
                    )
        else:
            self.get_logger().debug(
                'No markers detected.', throttle_duration_sec=2.0)

        self.poses_pub.publish(pose_array)

        if self.publish_debug_img:
            debug_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            debug_msg.header = header
            self.debug_pub.publish(debug_msg)


# ── Entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
