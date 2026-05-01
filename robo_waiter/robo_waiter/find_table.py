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
SEARCH_ANGULAR_VEL = 0.3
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
    def __init__(self, target_qr_data: str):
        super().__init__("find_table")

        self._target_qr_data = target_qr_data
        self._nav2 = Nav2Interface(self)
        self._bridge = CvBridge()
        self._qr_detector = cv2.QRCodeDetector()

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # State
        self._k_mat = None
        self._dist_coeffs = None

        self._qr_locations = {}  # map of QR → PoseStamped
        self._current_target_pose = None

        self._detection_count = 0

        self._search_active = True

        # Display thread
        self._display_frame = None
        self._display_lock = threading.Lock()
        self._display_stop = threading.Event()
        self._display_thread = threading.Thread(
            target=_display_thread_fn, args=(self,), daemon=True
        )
        self._display_thread.start()

        # Subscribers
        self._image_sub = None
        self._camera_info_sub = self.create_subscription(
            CameraInfo, "/camera/camera_info", self._camera_info_callback, 10
        )

        self.get_logger().info(f'Looking for QR: "{self._target_qr_data}"')

    def destroy_node(self):
        self._display_stop.set()
        self._display_thread.join(timeout=1.0)
        super().destroy_node()

    def find_QR(self):
        self._start_image_subscriber()

        # Spin + state machine timers
        self.create_timer(0.5, self._spin_callback)
        self.create_timer(1.0, self._state_machine_loop)

    def _start_image_subscriber(self):
        self._image_sub = self.create_subscription(
            Image, "/camera/image_raw", self._image_callback, 10
        )

    def _camera_info_callback(self, msg: CameraInfo):
        if self._k_mat is None:
            self._k_mat = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self._dist_coeffs = np.array(msg.d, dtype=np.float64)

            self.get_logger().info("Camera intrinsics received")

    def _spin_callback(self):
        if self._search_active:
            self._nav2.spin_in_place()

    def _state_machine_loop(self):
        if self._current_target_pose is not None:
            self.get_logger().info("Target QR found → navigating")

            pose = self._current_target_pose.pose
            yaw = 2 * math.atan2(pose.orientation.z, pose.orientation.w)

            self._nav2.send_goal_pose(
                x=pose.position.x, y=pose.position.y, yaw=yaw, frame_id="map"
            )

            self._search_active = False

    def _image_callback(self, msg: Image):
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().error(f"cv_bridge failed: {e}")
            return

        data, bbox, _ = self._qr_detector.detectAndDecode(frame)
        display = frame.copy()

        if bbox is not None:
            corners = bbox.reshape(4, 2).astype(int)

            color = (0, 255, 0) if data == self._target_qr_data else (0, 165, 255)
            label = data if data else "QR"

            cv2.polylines(display, [corners], True, color, 2)
            cv2.putText(
                display,
                label,
                (corners[0][0], corners[0][1] - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                color,
                2,
            )

            if data:
                self._detection_count += 1

                if self._detection_count >= DETECTION_THRESHOLD:
                    self._store_qr_global(corners.astype(float), data)
                    self._detection_count = 0

        else:
            self._detection_count = 0

        with self._display_lock:
            self._display_frame = display

    def order_points(self, pts):
        rect = np.zeros((4, 2), dtype="float32")

        s = pts.sum(axis=1)
        diff = np.diff(pts, axis=1)

        rect[0] = pts[np.argmin(s)]
        rect[2] = pts[np.argmax(s)]
        rect[1] = pts[np.argmin(diff)]
        rect[3] = pts[np.argmax(diff)]

        return rect

    def __estimate_qr_pose_camera(self, bbox):
        if self._k_mat is None:
            self.get_logger().warn("Waiting for camera intrinsics...")
            return None

        half_size = QR_REAL_SIZE_M / 2.0

        object_points = np.array(
            [
                [-half_size, -half_size, 0.0],
                [half_size, -half_size, 0.0],
                [half_size, half_size, 0.0],
                [-half_size, half_size, 0.0],
            ],
            dtype=np.float32,
        )

        image_points = self.order_points(bbox.astype(np.float32))
        dist_coeffs = self._dist_coeffs.reshape(-1, 1)

        success, rvec, tvec = cv2.solvePnP(
            object_points, image_points, self._k_mat, dist_coeffs
        )

        if not success:
            return None

        x_cam = float(tvec[2])
        y_cam = -float(tvec[0])
        yaw_cam = math.atan2(y_cam, x_cam)

        if x_cam > GOAL_STANDOFF_M:
            x_cam -= GOAL_STANDOFF_M

        return x_cam, y_cam, yaw_cam

    def _store_qr_global(self, bbox, qr_data: str):
        result = self.__estimate_qr_pose_camera(bbox)
        if result is None:
            return

        x_cam, y_cam, yaw_cam = result

        pose = PoseStamped()
        pose.header.frame_id = "camera_link"
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = x_cam
        pose.pose.position.y = y_cam
        pose.pose.orientation.z = math.sin(yaw_cam / 2.0)
        pose.pose.orientation.w = math.cos(yaw_cam / 2.0)

        try:
            transform = self._tf_buffer.lookup_transform(
                "map", "camera_link", rclpy.time.Time()
            )

            map_pose = tf2_geometry_msgs.do_transform_pose(pose, transform)
            self._qr_locations[qr_data] = map_pose

            self.get_logger().info(f"Stored QR '{qr_data}'")

            if qr_data == self._target_qr_data:
                self._current_target_pose = map_pose

        except Exception as e:
            self.get_logger().error(f"TF failed: {e}")

    def _go_to_QR(self, bbox: np.ndarray):
        result = self.__estimate_qr_pose_camera(bbox)
        if result is None:
            return

        x_cam, y_cam, yaw_cam = result

        self._nav2.send_goal_pose(x=x_cam, y=y_cam, yaw=yaw_cam, frame_id="camera_link")
