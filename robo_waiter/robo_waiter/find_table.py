import math
import threading

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
import tf2_ros
import tf2_geometry_msgs
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from nav2_interface import Nav2Interface


# ---------------------------------------------------------------------------
# Display thread: owns the OpenCV window so imshow/waitKey always run on
# the same thread, avoiding the crash caused by calling them from ROS callbacks
# ---------------------------------------------------------------------------

def _display_thread_fn(node: 'FindTable'):
    """Reads frames written by the ROS callback and renders them safely."""
    while not node._display_stop.is_set():
        with node._display_lock:
            frame = node._display_frame

        if frame is not None:
            cv2.imshow('QR Finder', frame)

        # waitKey drives the GUI event loop — must be called regularly
        key = cv2.waitKey(30)
        if key == ord('q'):
            break

    cv2.destroyAllWindows()


# ---------------------------------------------------------------------------
# Tuneable constants
# ---------------------------------------------------------------------------

# Real-world side length of the QR code target (metres)
QR_REAL_SIZE_M = 0.34

# Angular velocity used when searching (rad/s)
SEARCH_ANGULAR_VEL = 0.3

# Stop this far in front of the QR code (metres)
GOAL_STANDOFF_M = 0.4

# How many consecutive detections before we consider the QR "found"
DETECTION_THRESHOLD = 3


class FindTable(Node):
    """
    ROS2 node that:
      1. Spins the TurtleBot in place while scanning camera frames for a QR code.
      2. Once the target QR is found, estimates its pose from the bounding-box and publishes a /goal_pose for Nav2.
    """

    def __init__(self, target_qr_data: str):
        super().__init__(
            'find_table',
            parameter_overrides=[
                rclpy.parameter.Parameter(
                    'use_sim_time',
                    rclpy.parameter.Parameter.Type.BOOL,
                    True
                )
            ]
        )

        self._target_qr_data = target_qr_data
        self._nav2 = Nav2Interface(self)
        self._bridge = CvBridge()
        self._qr_detector = cv2.QRCodeDetector()

        # TF — used to transform goal from base_link 2192 map before publishing
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # State
        self._qr_found = False
        self._qr_bbox = None
        self._detection_count = 0
        self._search_active = False
        self._k_mat = None
        self._dist_coeffs = None

        # Thread event: set when the target QR is confirmed
        self._found_event = threading.Event()

        # Display thread state, callback writes here, display thread reads
        self._display_frame = None
        self._display_lock = threading.Lock()
        self._display_stop = threading.Event()
        self._display_thread = threading.Thread(
            target=_display_thread_fn, args=(self,), daemon=True
        )
        self._display_thread.start()

        # Subscriptions
        self._image_sub = None        # created lazily in find_QR()
        self._camera_info_sub = self.create_subscription(
            CameraInfo,
            '/camera/camera_info',
            self._camera_info_callback,
            10
        )

        self.get_logger().info(
            f'FindTable ready — looking for QR data: "{self._target_qr_data}"'
        )

    def destroy_node(self):
        self._display_stop.set()
        self._display_thread.join(timeout=1.0)
        super().destroy_node()

    # Public entry point
    def find_QR(self):
        """
        Main orchestration method:
          1. Start the image subscriber.
          2. Spin the robot while scanning frames.
          3. When the QR is found, stop and navigate to it.
        """
        self.get_logger().info('find_QR: starting image subscriber')
        self._start_image_subscriber()

        self.get_logger().info('find_QR: beginning search rotation')
        self._search_for_QR()

        # _search_for_QR() blocks until _found_event is set by the image callback
        self.get_logger().info('find_QR: QR found — stopping and navigating')
        self._nav2.stop()
        self._go_to_QR(self._qr_bbox)

    # image subscriber

    def _start_image_subscriber(self):
        """Create the camera image subscription."""
        self._image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self._image_callback,
            10
        )
        self.get_logger().info('Image subscriber started on /camera/image_raw')

    def _camera_info_callback(self, msg: CameraInfo):
        """Cache camera intrinsics + distortion for PnP."""

        if self._k_mat is None:
            # Intrinsics
            self._k_mat = np.array(msg.k, dtype=np.float64).reshape(3, 3)

            # Distortion coefficients
            self._dist_coeffs = np.array(msg.d, dtype=np.float64)

            self.get_logger().info(
                f"Camera fx = {self._k_mat[0]} px | "
                f"Distortion = {self._dist_coeffs}"
            )

    # search by spinning
    def _search_for_QR(self):
        """
        Publish cmd_vel to spin the robot in place until the target QR code
        is detected by the image callback. Blocks until _found_event is set.
        """
        self._search_active = True
        spin_timer = self.create_timer(5.0, self._spin_callback)

        self.get_logger().info('Searching — spinning in place...')
        self._found_event.wait()   # block until image callback sets this

        self._search_active = False
        spin_timer.cancel()
        self.get_logger().info('Search complete — QR target confirmed')

    def _spin_callback(self):
        """Timer callback: keep publishing spin velocity while searching."""
        if self._search_active:
            self._nav2.send_goal_pose(
                x=0.0,
                y=0.0,
                yaw=3.14,
                frame_id='camera_link'
            )

    # Image callback — QR detection
    def _image_callback(self, msg: Image):
        """
        Convert ROS image to OpenCV, detect QR codes, check for target.
        Draws a bounding box overlay and shows it in a live window.
        Sets _found_event when DETECTION_THRESHOLD consecutive detections occur.
        """
        if self._qr_found:
            return

        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge conversion failed: {e}')
            return

        data, bbox, _ = self._qr_detector.detectAndDecode(frame)

        # Work on a copy so the original frame is untouched
        display = frame.copy()

        if bbox is not None:
            corners = bbox.reshape(4, 2).astype(int)

            if data == self._target_qr_data:
                # Target QR — green box + label
                self._detection_count += 1
                color = (0, 255, 0)
                label = f'TARGET ({self._detection_count}/{DETECTION_THRESHOLD}): {data}'
            else:
                # Wrong QR code labeled with orange box
                color = (0, 165, 255)
                label = f'QR (not target): {data}' if data else 'QR (unreadable)'

            # Draw the four edges of the bounding box
            cv2.polylines(display, [corners], isClosed=True,
                          color=color, thickness=2)

            # Label above the top-left corner
            text_origin = (corners[0][0], corners[0][1] - 10)
            cv2.putText(display, label, text_origin,
                        fontFace=cv2.FONT_HERSHEY_SIMPLEX,
                        fontScale=0.6, color=color, thickness=2)

            if data == self._target_qr_data and self._detection_count >= DETECTION_THRESHOLD:
                self._qr_found = True
                self._qr_bbox = corners.astype(float)
                self._found_event.set()
        else:
            # Reset streak on miss
            self._detection_count = 0

        # Hand the annotated frame to the display thread
        with self._display_lock:
            self._display_frame = display

    # Order the points of q cube so that each vertex remains consistent
    def order_points(self, pts):
        # pts: (4,2)
        rect = np.zeros((4, 2), dtype="float32")

        s = pts.sum(axis=1)
        diff = np.diff(pts, axis=1)

        rect[0] = pts[np.argmin(s)]     # top-left
        rect[2] = pts[np.argmax(s)]     # bottom-right
        rect[1] = pts[np.argmin(diff)]  # top-right
        rect[3] = pts[np.argmax(diff)]  # bottom-left

        return rect

    def _go_to_QR(self, bbox: np.ndarray):
        """
        Estimate QR pose using solvePnP instead of pinhole approximation.
        """

        if self._k_mat is None:
            self.get_logger().warn("Waiting for camera intrinsics...")

            while self._k_mat is None:
                rclpy.spin_once(self, timeout_sec=0.1)

            self.get_logger().info("Camera intrinsics received")

        # Define 3D points of QR
        half_size = QR_REAL_SIZE_M / 2.0

        object_points = np.array([
            [-half_size, -half_size, 0.0],  # top-left
            [ half_size, -half_size, 0.0],  # top-right
            [ half_size,  half_size, 0.0],  # bottom-right
            [-half_size,  half_size, 0.0],  # bottom-left
        ], dtype=np.float32)

        # Image points (from detector)
        image_points = self.order_points(bbox.astype(np.float32))

        dist_coeffs = self._dist_coeffs.reshape(-1, 1)

        # Solve PnP to find position of qr code
        success, rvec, tvec = cv2.solvePnP(
            object_points,
            image_points,
            self._k_mat,
            dist_coeffs,
            flags=cv2.SOLVEPNP_ITERATIVE
        )

        if not success:
            self.get_logger().error("solvePnP failed")
            return


        # tvec is QR position in camera frame
        self.get_logger().info(
            f"PnP pose (camera frame) → x={tvec[0]}, y={tvec[1]}, z={tvec[2]}"
        )

        # tvec uses different conventions than ROS
        x_cam = float(tvec[2])
        y_cam = -1 * float(tvec[0])
        yaw_cam = math.atan2(y_cam, x_cam)

        if x_cam > GOAL_STANDOFF_M:
            x_cam = x_cam - GOAL_STANDOFF_M         # forward


        self._nav2.send_goal_pose(
            x=x_cam,
            y=y_cam,
            yaw=yaw_cam,
            frame_id='camera_link'
        )

