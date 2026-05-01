import math
import threading

import cv2
import numpy as np
import rclpy
import tf2_geometry_msgs
import tf2_ros
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from nav2_interface import Nav2Interface
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

QR_REAL_SIZE_M = 0.34
GOAL_STANDOFF_M = 0.4
DETECTION_THRESHOLD = 3


class FindTable(Node):
    def __init__(self):
        super().__init__("find_table")

        self._nav2 = Nav2Interface(self)
        self._bridge = CvBridge()
        self._qr_detector = cv2.QRCodeDetector()

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._k_mat = None
        self._dist_coeffs = None

        self._qr_locations = {}
        self._qr_detection_counts = {}

        self._search_active = False
        self._spin_timer = None

        self._image_sub = None
        self.create_subscription(
            CameraInfo, "/camera/camera_info", self._camera_info_callback, 10
        )

        self.get_logger().info("FindTable initialized. Ready for search.")

    def start_search(self):
        """Start spinning + detecting ONLY (no navigation)."""
        self.get_logger().info("Starting QR search and spin.")
        self._search_active = True

        if self._image_sub is None:
            self._image_sub = self.create_subscription(
                Image, "/camera/image_raw", self._image_callback, 10
            )

        if self._spin_timer is None:
            self._spin_timer = self.create_timer(0.5, self._spin_callback)

    def go_to_target(self, target_qr_data: str):
        """Navigate to a stored QR and stop all search behaviors."""
        self._search_active = False

        if self._spin_timer is not None:
            self._spin_timer.cancel()
            self._spin_timer = None

        target_qr_data = target_qr_data.strip()

        if target_qr_data not in self._qr_locations:
            found = list(self._qr_locations.keys())
            self.get_logger().warn(
                f"Target '{target_qr_data}' not found. Known QRs: {found}"
            )
            return

        pose = self._qr_locations[target_qr_data]
        yaw = 2 * math.atan2(pose.orientation.z, pose.orientation.w)

        self.get_logger().info(f"Navigating to {target_qr_data}")
        self._nav2.send_goal_pose(
            x=pose.position.x, y=pose.position.y, yaw=yaw, frame_id="map"
        )

    def _camera_info_callback(self, msg: CameraInfo):
        if self._k_mat is None:
            self._k_mat = np.array(msg.k).reshape(3, 3)
            self._dist_coeffs = np.array(msg.d)

    def _spin_callback(self):
        # Double check flag to ensure spin stops immediately on state change
        if self._search_active:
            self._nav2.spin_in_place()

    def _image_callback(self, msg: Image):
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return

        data, bbox, _ = self._qr_detector.detectAndDecode(frame)

        # Draw on the frame for visualization
        if bbox is not None:
            corners = bbox.reshape(4, 2).astype(int)
            cv2.polylines(frame, [corners], True, (0, 255, 0), 2)

            if data:
                data = data.strip()
                cv2.putText(
                    frame,
                    data,
                    (corners[0][0], corners[0][1] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0),
                    2,
                )

                # Logic to store QR if threshold met
                self._qr_detection_counts[data] = (
                    self._qr_detection_counts.get(data, 0) + 1
                )
                if self._qr_detection_counts[data] >= DETECTION_THRESHOLD:
                    if data not in self._qr_locations:
                        self._store_qr_global(corners.astype(float), data)

        # Show image directly in callback for real-time feedback
        cv2.imshow("Robot View - QR Detection", frame)
        cv2.waitKey(1)  # Necessary to refresh the OpenCV window

    def __estimate_qr_pose_camera(self, bbox):
        if self._k_mat is None:
            return None
        half = QR_REAL_SIZE_M / 2.0
        obj_pts = np.array(
            [[-half, -half, 0], [half, -half, 0], [half, half, 0], [-half, half, 0]],
            dtype=np.float32,
        )

        success, _, tvec = cv2.solvePnP(
            obj_pts, bbox.astype(np.float32), self._k_mat, self._dist_coeffs
        )
        if not success:
            return None

        x, y = float(tvec[2]), -float(tvec[0])
        yaw = math.atan2(y, x)
        if x > GOAL_STANDOFF_M:
            x -= GOAL_STANDOFF_M
        return x, y, yaw

    def _store_qr_global(self, bbox, qr_data):
        result = self.__estimate_qr_pose_camera(bbox)
        if result is None:
            return

        x, y, yaw = result
        pose = PoseStamped()
        pose.header.frame_id = "camera_link"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(
            yaw / 2
        )

        try:
            transform = self._tf_buffer.lookup_transform(
                "map", "camera_link", rclpy.time.Time()
            )
            map_pose = tf2_geometry_msgs.do_transform_pose(pose.pose, transform)

            if qr_data not in self._qr_locations:
                self._qr_locations[qr_data] = map_pose
                self.get_logger().info(f"Saved location for QR: {qr_data}")
        except Exception as e:
            self.get_logger().error(f"Transform Error: {e}")
