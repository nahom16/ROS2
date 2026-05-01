"""
find_table.py — QR detection and navigation helper node
========================================================
Changes from original:
  • Constructor accepts an optional `on_qr_found_callback(data, bbox)` so the
    lifecycle node can react to every confirmed detection (not just the target).
  • ALL confirmed QR codes are stored in `_qr_registry` {data: bbox} so the
    lifecycle node can inspect any of them at any time.
  • `start_scanning()` / `stop_scanning()` replace the monolithic `find_QR()`
    so the lifecycle node can control when scanning is active.
  • `go_to_qr(bbox)` is now public so the lifecycle node can call it directly.
  • `get_qr_bbox(data)` exposes a single registry lookup.
  • Internal `_spin_callback` uses `spin_in_place` (velocity command) instead
    of `send_goal_pose`, which is more appropriate for in-place rotation.
"""

import math
import threading
from typing import Callable, Optional

import cv2
import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401  (registers transforms)
import tf2_ros
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from nav2_interface import Nav2Interface

# ---------------------------------------------------------------------------
# Display thread
# ---------------------------------------------------------------------------

def _display_thread_fn(node: 'FindTable'):
    """Renders annotated frames safely on a dedicated thread."""
    while not node._display_stop.is_set():
        with node._display_lock:
            frame = node._display_frame

        if frame is not None:
            cv2.imshow('QR Finder', frame)

        key = cv2.waitKey(30)
        if key == ord('q'):
            break

    cv2.destroyAllWindows()


# ---------------------------------------------------------------------------
# Tuneable constants
# ---------------------------------------------------------------------------

QR_REAL_SIZE_M      = 0.34   # real-world QR side length (metres)
SEARCH_ANGULAR_VEL  = 0.3    # rad/s for in-place spin
GOAL_STANDOFF_M     = 0.4    # stop this far in front of the QR (metres)
DETECTION_THRESHOLD = 3      # consecutive detections to confirm a QR


class FindTable(Node):
    """
    ROS2 node responsible for:
      1. Spinning the robot while scanning for QR codes.
      2. Saving every confirmed QR into a registry keyed by its data string.
      3. Navigating to a requested QR code via solvePnP pose estimation.
    """

    def __init__(
        self,
        target_qr_data: str,
        on_qr_found_callback: Optional[Callable[[str, np.ndarray], None]] = None,
    ):
        super().__init__(
            'find_table',
            parameter_overrides=[
                rclpy.parameter.Parameter(
                    'use_sim_time',
                    rclpy.parameter.Parameter.Type.BOOL,
                    True,
                )
            ],
        )

        self._target_qr_data = target_qr_data
        self._on_qr_found_callback = on_qr_found_callback

        self.nav2 = Nav2Interface(self)
        self._bridge = CvBridge()
        self._qr_detector = cv2.QRCodeDetector()

        # TF buffer (used if frame transforms are needed later)
        self._tf_buffer   = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # Camera intrinsics — populated by camera_info callback
        self._k_mat       = None
        self._dist_coeffs = None

        # Per-QR detection streak counter {data: int}
        self._detection_counts: dict[str, int] = {}

        # Registry: confirmed QR codes and their last known bounding box
        # {qr_data: np.ndarray (4,2)}
        self._qr_registry: dict[str, np.ndarray] = {}
        self._registry_lock = threading.Lock()

        # Scanning control
        self._scanning_active = False
        self._spin_timer      = None

        # Display thread
        self._display_frame  = None
        self._display_lock   = threading.Lock()
        self._display_stop   = threading.Event()
        self._display_thread = threading.Thread(
            target=_display_thread_fn, args=(self,), daemon=True
        )
        self._display_thread.start()

        # Subscriptions
        self._image_sub = None
        self._camera_info_sub = self.create_subscription(
            CameraInfo, '/camera/camera_info', self._camera_info_callback, 10
        )

        self.get_logger().info(
            f'FindTable ready — target: "{self._target_qr_data}"'
        )

    # ------------------------------------------------------------------
    # Node cleanup
    # ------------------------------------------------------------------

    def destroy_node(self):
        self.stop_scanning()
        self._display_stop.set()
        self._display_thread.join(timeout=1.0)
        super().destroy_node()

    # ------------------------------------------------------------------
    # Public scanning API (called by the lifecycle node)
    # ------------------------------------------------------------------

    def start_scanning(self):
        """
        Start the image subscriber and the spin timer.
        Safe to call from any thread; the subscription and timer are
        created on the node's own executor via the ROS2 thread-safe API.
        """
        if self._scanning_active:
            return

        self._scanning_active = True
        self._image_sub = self.create_subscription(
            Image, '/camera/image_raw', self._image_callback, 10
        )
        # Publish a spin command every 0.1 s while scanning
        self._spin_timer = self.create_timer(0.1, self._spin_callback)
        self.get_logger().info('Scanning started — spinning in place')

    def stop_scanning(self):
        """Stop spinning and image processing."""
        self._scanning_active = False
        if self._spin_timer:
            self._spin_timer.cancel()
            self._spin_timer = None
        self.nav2.stop()
        self.get_logger().info('Scanning stopped')

    # ------------------------------------------------------------------
    # Public registry API
    # ------------------------------------------------------------------

    def get_qr_bbox(self, qr_data: str) -> Optional[np.ndarray]:
        """Return the latest bounding box for the given QR data, or None."""
        with self._registry_lock:
            return self._qr_registry.get(qr_data)

    def get_registry_snapshot(self) -> dict[str, np.ndarray]:
        """Return a shallow copy of the full QR registry."""
        with self._registry_lock:
            return dict(self._qr_registry)

    # ------------------------------------------------------------------
    # Navigation (public so lifecycle node can call it directly)
    # ------------------------------------------------------------------

    def go_to_qr(self, bbox: np.ndarray):
        """
        Estimate the QR pose via solvePnP and send a Nav2 goal.
        Blocks briefly only if camera intrinsics haven't arrived yet.
        """
        if self._k_mat is None:
            self.get_logger().warn('Waiting for camera intrinsics…')
            while self._k_mat is None:
                rclpy.spin_once(self, timeout_sec=0.1)
            self.get_logger().info('Camera intrinsics received')

        half = QR_REAL_SIZE_M / 2.0
        object_points = np.array([
            [-half, -half, 0.0],
            [ half, -half, 0.0],
            [ half,  half, 0.0],
            [-half,  half, 0.0],
        ], dtype=np.float32)

        image_points = self._order_points(bbox.astype(np.float32))
        dist_coeffs  = self._dist_coeffs.reshape(-1, 1)

        success, rvec, tvec = cv2.solvePnP(
            object_points, image_points,
            self._k_mat, dist_coeffs,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )

        if not success:
            self.get_logger().error('solvePnP failed — cannot navigate')
            return

        self.get_logger().info(
            f'PnP (camera frame) → x={tvec[0]:.3f}, y={tvec[1]:.3f}, z={tvec[2]:.3f}'
        )

        # Camera-frame → ROS convention (z forward, x right, y down)
        x_cam = float(tvec[2])
        y_cam = -float(tvec[0])
        yaw   = math.atan2(y_cam, x_cam)

        if x_cam > GOAL_STANDOFF_M:
            x_cam -= GOAL_STANDOFF_M

        self.nav2.send_goal_pose(
            x=x_cam, y=y_cam, yaw=yaw, frame_id='camera_link'
        )

    # ------------------------------------------------------------------
    # ROS callbacks
    # ------------------------------------------------------------------

    def _camera_info_callback(self, msg: CameraInfo):
        if self._k_mat is None:
            self._k_mat       = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self._dist_coeffs = np.array(msg.d, dtype=np.float64)
            self.get_logger().info(
                f'Camera fx={self._k_mat[0,0]:.1f} px | '
                f'distortion={self._dist_coeffs}'
            )

    def _spin_callback(self):
        """Publish spin velocity while scanning is active."""
        if self._scanning_active:
            self.nav2.spin_in_place(SEARCH_ANGULAR_VEL)

    def _image_callback(self, msg: Image):
        """
        Detect QR codes in each frame.
        • Tracks a per-QR detection streak.
        • Adds a QR to the registry once DETECTION_THRESHOLD is reached.
        • Fires on_qr_found_callback for every newly confirmed QR.
        """
        if not self._scanning_active:
            return

        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return

        data, bbox, _ = self._qr_detector.detectAndDecode(frame)
        display = frame.copy()

        if bbox is not None:
            corners = bbox.reshape(4, 2).astype(int)
            is_target = (data == self._target_qr_data)
            color = (0, 255, 0) if is_target else (0, 165, 255)

            # Update streak
            streak = self._detection_counts.get(data, 0) + 1
            self._detection_counts[data] = streak

            already_registered = data in self._qr_registry
            label_prefix = 'TARGET' if is_target else 'QR'
            label = f'{label_prefix} ({streak}/{DETECTION_THRESHOLD}): {data}' \
                    if not already_registered else f'{label_prefix} [saved]: {data}'

            cv2.polylines(display, [corners], isClosed=True, color=color, thickness=2)
            cv2.putText(display, label,
                        (corners[0][0], corners[0][1] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

            # Register once threshold is crossed (only fires the callback once)
            if streak >= DETECTION_THRESHOLD and not already_registered:
                registered_bbox = corners.astype(float)
                with self._registry_lock:
                    self._qr_registry[data] = registered_bbox

                self.get_logger().info(
                    f'QR confirmed and registered: "{data}" '
                    f'(registry size: {len(self._qr_registry)})'
                )

                if self._on_qr_found_callback:
                    try:
                        self._on_qr_found_callback(data, registered_bbox)
                    except Exception as cb_exc:
                        self.get_logger().error(
                            f'on_qr_found_callback raised: {cb_exc}'
                        )

            # Reset streak if this was a miss (different QR / empty)
        else:
            # No QR in frame — only reset streak for codes not yet registered
            for key in list(self._detection_counts.keys()):
                if key not in self._qr_registry:
                    self._detection_counts[key] = 0

        with self._display_lock:
            self._display_frame = display

    # ------------------------------------------------------------------
    # Geometry helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _order_points(pts: np.ndarray) -> np.ndarray:
        """
        Order four corner points consistently:
          [0] top-left, [1] top-right, [2] bottom-right, [3] bottom-left
        """
        rect = np.zeros((4, 2), dtype='float32')
        s    = pts.sum(axis=1)
        diff = np.diff(pts, axis=1)
        rect[0] = pts[np.argmin(s)]
        rect[2] = pts[np.argmax(s)]
        rect[1] = pts[np.argmin(diff)]
        rect[3] = pts[np.argmax(diff)]
        return rect
