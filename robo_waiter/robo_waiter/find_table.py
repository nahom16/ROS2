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


def _display_thread_fn(node: "FindTable"):
    while not node._display_stop.is_set():
        with node._display_lock:
            frame = node._display_frame

        if frame is not None:
            cv2.imshow("QR Finder", frame)

        if cv2.waitKey(30) == ord("q"):
            break

    cv2.destroyAllWindows()


class FindTable(Node):
    # Removed target_qr_data from init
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

        self._detection_count = 0
        self._search_active = False

        # Display thread
        self._display_frame = None
        self._display_lock = threading.Lock()
        self._display_stop = threading.Event()
        self._display_thread = threading.Thread(
            target=_display_thread_fn, args=(self,), daemon=True
        )
        self._display_thread.start()

        self._image_sub = None
        self.create_subscription(
            CameraInfo, "/camera/camera_info", self._camera_info_callback, 10
        )

    # -----------------------------
    # PUBLIC CONTROL METHODS
    # -----------------------------

    def start_search(self):
        """Start spinning + detecting ONLY (no navigation)."""
        self.get_logger().info("Starting QR search (mapping mode)")

        self._search_active = True

        if self._image_sub is None:
            self._image_sub = self.create_subscription(
                Image, "/camera/image_raw", self._image_callback, 10
            )

        self.create_timer(0.5, self._spin_callback)

    def go_to_target(self, target_qr_data: str):
        """Navigate to a specifically requested stored QR."""
        self._search_active = False  # Stop spinning when going to target

        if target_qr_data not in self._qr_locations:
            self.get_logger().warn(f"Target QR '{target_qr_data}' not found yet!")
            return

        pose = self._qr_locations[target_qr_data]
        yaw = 2 * math.atan2(pose.orientation.z, pose.orientation.w)

        self.get_logger().info(f"Navigating to stored QR: {target_qr_data}")

        self._nav2.send_goal_pose(
            x=pose.position.x, y=pose.position.y, yaw=yaw, frame_id="map"
        )

    # -----------------------------
    # CAMERA
    # -----------------------------

    def _camera_info_callback(self, msg: CameraInfo):
        if self._k_mat is None:
            self._k_mat = np.array(msg.k).reshape(3, 3)
            self._dist_coeffs = np.array(msg.d)
            self.get_logger().info("Camera intrinsics received")

    # -----------------------------
    # SPIN
    # -----------------------------

    def _spin_callback(self):
        if self._search_active:
            self._nav2.spin_in_place()

    # -----------------------------
    # IMAGE PROCESSING
    # -----------------------------

    def _image_callback(self, msg: Image):
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return

        data, bbox, _ = self._qr_detector.detectAndDecode(frame)
        display = frame.copy()

        if bbox is not None:
            corners = bbox.reshape(4, 2).astype(int)

            cv2.polylines(display, [corners], True, (0, 255, 0), 2)

            if data:
                self._detection_count += 1

                if self._detection_count >= DETECTION_THRESHOLD:
                    self._store_qr_global(corners.astype(float), data)
                    self._detection_count = 0
        else:
            self._detection_count = 0

        with self._display_lock:
            self._display_frame = display

    # -----------------------------
    # POSE ESTIMATION
    # -----------------------------

    def __estimate_qr_pose_camera(self, bbox):
        if self._k_mat is None:
            return None

        half = QR_REAL_SIZE_M / 2.0

        obj_pts = np.array(
            [
                [-half, -half, 0],
                [half, -half, 0],
                [half, half, 0],
                [-half, half, 0],
            ],
            dtype=np.float32,
        )

        img_pts = bbox.astype(np.float32)

        success, _, tvec = cv2.solvePnP(
            obj_pts, img_pts, self._k_mat, self._dist_coeffs
        )

        if not success:
            return None

        x = float(tvec[2])
        y = -float(tvec[0])
        yaw = math.atan2(y, x)

        if x > GOAL_STANDOFF_M:
            x -= GOAL_STANDOFF_M

        return x, y, yaw

    # -----------------------------
    # STORE GLOBAL POSE
    # -----------------------------

    def _store_qr_global(self, bbox, qr_data):
        result = self.__estimate_qr_pose_camera(bbox)
        if result is None:
            return

        x, y, yaw = result

        pose = PoseStamped()
        pose.header.frame_id = "camera_link"
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)

        try:
            transform = self._tf_buffer.lookup_transform(
                "map", "camera_link", rclpy.time.Time()
            )

            map_pose = tf2_geometry_msgs.do_transform_pose(pose.pose, transform)
            if not map_pose:
                self.get_logger().error(f"TF failed: map return none")
                return

            # Check properly if the key exists before adding to dictionary
            if qr_data not in self._qr_locations:
                self._qr_locations[qr_data] = map_pose
                self.get_logger().info(f"QR '{qr_data}' stored!")

        except Exception as e:
            self.get_logger().error(f"TF failed: {e}")
