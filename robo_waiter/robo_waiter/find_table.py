import math
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
import rclpy
import tf2_geometry_msgs
import tf2_ros
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from nav2_interface import Nav2Interface


# ---------------------------------------------------------------------------
# Display thread: owns the OpenCV window — imshow/waitKey must always run on
# the same thread to avoid crashes from ROS callbacks.
# ---------------------------------------------------------------------------

def _display_thread_fn(node: "FindTable"):
    """Reads frames written by the ROS callback and renders them safely."""
    while not node._display_stop.is_set():
        with node._display_lock:
            frame = node._display_frame

        if frame is not None:
            cv2.imshow("QR Finder", frame)

        key = cv2.waitKey(30)
        if key == ord("q"):
            break

    cv2.destroyAllWindows()


# ---------------------------------------------------------------------------
# Tuneable constants
# ---------------------------------------------------------------------------

# Real-world side length of the QR code (metres)
QR_REAL_SIZE_M = 0.34

# Stop this far in front of the QR code (metres)
GOAL_STANDOFF_M = 0.4

# Consecutive detections required to consider a QR "confirmed"
DETECTION_THRESHOLD = 3

# How far apart two QR sightings must be (map frame) to count as the same code (m)
QR_DEDUP_RADIUS_M = 0.5

# Exploration waypoint grid step (metres) — robot walks a lawnmower pattern
EXPLORE_STEP_M = 1.5

# How long to wait (s) for a navigation goal to be accepted before moving on
NAV_TIMEOUT_S = 15.0

# How long to spin in place at each waypoint before moving on (s)
SPIN_DURATION_S = 6.0

# Angular velocity for in-place scanning spin (rad/s)
SEARCH_ANGULAR_VEL = 0.4


# ---------------------------------------------------------------------------
# Data types
# ---------------------------------------------------------------------------

@dataclass
class QRSighting:
    """A QR code whose map-frame position has been resolved."""
    data: str
    map_x: float
    map_y: float
    bbox: np.ndarray          # (4,2) pixel corners at first confirmed detection
    confirmed: bool = False   # True once DETECTION_THRESHOLD is reached


# ---------------------------------------------------------------------------
# FindTable node
# ---------------------------------------------------------------------------

class FindTable(Node):
    """
    ROS 2 node responsible for:

    Explore phase (runs continuously until target is found):
      - Drive the robot through a grid of waypoints covering the environment.
      - At each waypoint, spin in place so the camera sweeps 360°.
      - Detect *all* QR codes seen; resolve each to a map-frame pose and store
        it in ``qr_map`` (keyed by QR data string).

    Navigate phase (triggered by the lifecycle node on_activate):
      - If the target QR was seen during exploration, navigate directly to it.
      - Otherwise keep exploring until it is found, then navigate.

    Public interface used by the lifecycle node
    ──────────────────────────────────────────
    ``start_exploration()``   – begin background explore + scan loop
    ``stop_exploration()``    – pause/stop the loop cleanly
    ``navigate_to_target()``  – go to the target QR (blocks until arrived or
                                 returns False if target not yet found)
    ``qr_map``                – dict[str, QRSighting] of every QR seen so far
    ``target_found``          – True once the target QR is confirmed
    """

    def __init__(self, target_qr_data: str):
        super().__init__(
            "find_table",
            parameter_overrides=[
                rclpy.parameter.Parameter(
                    "use_sim_time",
                    rclpy.parameter.Parameter.Type.BOOL,
                    True,
                )
            ],
        )

        self._target_qr_data = target_qr_data
        self._nav2 = Nav2Interface(self)
        self._bridge = CvBridge()
        self._qr_detector = cv2.QRCodeDetector()

        # TF — transforms camera-frame poses to map frame for storage
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # ── camera intrinsics ──────────────────────────────────────────────
        self._k_mat: Optional[np.ndarray] = None
        self._dist_coeffs: Optional[np.ndarray] = None
        self._intrinsics_ready = threading.Event()

        # ── QR tracking ───────────────────────────────────────────────────
        # Detection streak counter, keyed by QR data string
        self._detection_streak: Dict[str, int] = {}
        # All confirmed QR sightings, keyed by QR data string
        self.qr_map: Dict[str, QRSighting] = {}
        self._qr_map_lock = threading.Lock()

        # Set when the *target* QR is confirmed
        self._target_found_event = threading.Event()

        # ── exploration state ──────────────────────────────────────────────
        self._explore_active = False
        self._explore_stop = threading.Event()
        self._explore_thread: Optional[threading.Thread] = None

        # Current robot pose in map frame (updated by amcl subscription)
        self._robot_x = 0.0
        self._robot_y = 0.0
        self._pose_lock = threading.Lock()

        # ── display thread ─────────────────────────────────────────────────
        self._display_frame: Optional[np.ndarray] = None
        self._display_lock = threading.Lock()
        self._display_stop = threading.Event()
        self._display_thread = threading.Thread(
            target=_display_thread_fn, args=(self,), daemon=True
        )
        self._display_thread.start()

        # ── subscriptions ──────────────────────────────────────────────────
        self._image_sub = None  # created lazily in start_exploration()

        self.create_subscription(
            CameraInfo,
            "/camera/camera_info",
            self._camera_info_callback,
            10,
        )

        self.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            self._amcl_pose_callback,
            10,
        )

        self.get_logger().info(
            f'FindTable ready — target QR: "{self._target_qr_data}"'
        )

    # ── properties ────────────────────────────────────────────────────────

    @property
    def target_found(self) -> bool:
        return self._target_found_event.is_set()

    # ── lifecycle-facing public API ────────────────────────────────────────

    def start_exploration(self):
        """
        Begin the background explore-and-scan loop.
        Safe to call multiple times — ignored if already running.
        """
        if self._explore_active:
            return

        self._explore_stop.clear()
        self._explore_active = True

        if self._image_sub is None:
            self._image_sub = self.create_subscription(
                Image,
                "/camera/image_raw",
                self._image_callback,
                10,
            )
            self.get_logger().info("Image subscriber started on /camera/image_raw")

        self._explore_thread = threading.Thread(
            target=self._exploration_loop, daemon=True
        )
        self._explore_thread.start()
        self.get_logger().info("Exploration loop started")

    def stop_exploration(self):
        """Pause the exploration loop and stop the robot."""
        self._explore_stop.set()
        self._explore_active = False
        self._nav2.stop()
        if self._explore_thread:
            self._explore_thread.join(timeout=2.0)
        self.get_logger().info("Exploration loop stopped")

    def navigate_to_target(self) -> bool:
        """
        Navigate to the target QR code.

        If the target has already been confirmed, sends the goal immediately
        and returns True.  If it has not been seen yet, returns False — the
        caller should keep the explore loop running and try again later.
        """
        with self._qr_map_lock:
            sighting = self.qr_map.get(self._target_qr_data)

        if sighting is None:
            self.get_logger().warn("navigate_to_target: target QR not yet seen")
            return False

        self.get_logger().info(
            f"Navigating to target QR at map ({sighting.map_x:.2f}, {sighting.map_y:.2f})"
        )
        self._nav2.send_goal_pose(
            x=sighting.map_x,
            y=sighting.map_y,
            yaw=0.0,
            frame_id="map",
        )
        return True

    # ── teardown ──────────────────────────────────────────────────────────

    def destroy_node(self):
        self.stop_exploration()
        self._display_stop.set()
        self._display_thread.join(timeout=1.0)
        super().destroy_node()

    # ── AMCL pose ─────────────────────────────────────────────────────────

    def _amcl_pose_callback(self, msg: PoseWithCovarianceStamped):
        with self._pose_lock:
            self._robot_x = msg.pose.pose.position.x
            self._robot_y = msg.pose.pose.position.y

    # ── camera intrinsics ─────────────────────────────────────────────────

    def _camera_info_callback(self, msg: CameraInfo):
        if self._k_mat is None:
            self._k_mat = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self._dist_coeffs = np.array(msg.d, dtype=np.float64)
            self._intrinsics_ready.set()
            self.get_logger().info(
                f"Camera intrinsics cached — fx={self._k_mat[0,0]:.1f} px"
            )

    # ── exploration loop ──────────────────────────────────────────────────

    def _exploration_loop(self):
        """
        Lawnmower-pattern exploration: drive a grid of waypoints, spin at each
        one to let the camera sweep the scene, then move on.

        The loop exits when:
          • _explore_stop is set (deactivate / shutdown), or
          • the target QR is confirmed AND navigate_to_target() succeeds.
        """
        waypoints = self._build_waypoint_grid()
        self.get_logger().info(
            f"Exploration: {len(waypoints)} waypoints generated"
        )

        for idx, (wx, wy) in enumerate(waypoints):
            if self._explore_stop.is_set():
                break

            self.get_logger().info(
                f"Exploration waypoint {idx + 1}/{len(waypoints)}: "
                f"({wx:.2f}, {wy:.2f})"
            )

            # Send the Nav2 goal and wait up to NAV_TIMEOUT_S
            self._nav2.send_goal_pose(x=wx, y=wy, yaw=0.0, frame_id="map")
            self._wait_for_arrival(wx, wy, timeout=NAV_TIMEOUT_S)

            if self._explore_stop.is_set():
                break

            # Spin in place to scan the surroundings
            self._spin_and_scan(duration=SPIN_DURATION_S)

            # If we found the target during the spin, stop exploring
            if self.target_found:
                self.get_logger().info(
                    "Target QR confirmed during exploration — exiting explore loop"
                )
                break

        if not self._explore_stop.is_set():
            self.get_logger().info(
                "Exploration waypoints exhausted — target not found in this pass"
            )

    def _build_waypoint_grid(self) -> List[Tuple[float, float]]:
        """
        Generate a simple lawnmower grid centred on the robot's current pose.
        Extend / replace with frontier-based exploration if you have a map topic.
        """
        with self._pose_lock:
            cx, cy = self._robot_x, self._robot_y

        cols = 4   # number of columns in the grid
        rows = 3   # number of rows
        step = EXPLORE_STEP_M

        # Offset so the grid is centred around the start
        x0 = cx - (cols / 2) * step
        y0 = cy - (rows / 2) * step

        waypoints: List[Tuple[float, float]] = []
        for row in range(rows):
            col_range = range(cols) if row % 2 == 0 else range(cols - 1, -1, -1)
            for col in col_range:
                waypoints.append((x0 + col * step, y0 + row * step))

        return waypoints

    def _wait_for_arrival(self, tx: float, ty: float, timeout: float):
        """
        Poll the robot pose until it is within 0.3 m of the target or timeout.
        """
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self._explore_stop.is_set():
                return
            with self._pose_lock:
                dx = self._robot_x - tx
                dy = self._robot_y - ty
            if math.hypot(dx, dy) < 0.3:
                return
            time.sleep(0.2)

    def _spin_and_scan(self, duration: float):
        """
        Publish continuous spin velocity for `duration` seconds, letting the
        camera sweep the environment while the image callback detects QR codes.
        """
        end_time = time.time() + duration
        while time.time() < end_time:
            if self._explore_stop.is_set():
                break
            self._nav2.spin_in_place(angular_z=SEARCH_ANGULAR_VEL)
            time.sleep(0.1)
        self._nav2.stop()

    # ── image callback (QR detection + pose resolution) ───────────────────

    def _image_callback(self, msg: Image):
        """
        Detect *all* QR codes in the frame:
          • Draw coloured bounding boxes (green = target, orange = other).
          • On DETECTION_THRESHOLD consecutive frames for any code, resolve its
            camera-frame pose to map frame via TF and add it to ``qr_map``.
          • Set _target_found_event when the target code is confirmed.
        """
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().error(f"cv_bridge error: {exc}")
            return

        display = frame.copy()

        # detectAndDecodeMulti finds *all* QR codes in one call
        ok, decoded_list, bboxes, _ = self._qr_detector.detectAndDecodeMulti(frame)

        seen_this_frame: set = set()

        if ok and bboxes is not None:
            for data, bbox in zip(decoded_list, bboxes):
                if not data:
                    continue  # unreadable QR — skip

                corners = bbox.reshape(4, 2).astype(int)
                seen_this_frame.add(data)
                is_target = data == self._target_qr_data

                # Increment streak
                self._detection_streak[data] = (
                    self._detection_streak.get(data, 0) + 1
                )
                streak = self._detection_streak[data]

                # Colour coding
                if is_target:
                    color = (0, 255, 0)
                    label = (
                        f"TARGET ({streak}/{DETECTION_THRESHOLD}): {data}"
                    )
                else:
                    color = (0, 165, 255)
                    label = f"QR: {data} ({streak}/{DETECTION_THRESHOLD})"

                cv2.polylines(
                    display, [corners], isClosed=True, color=color, thickness=2
                )
                cv2.putText(
                    display,
                    label,
                    (corners[0][0], corners[0][1] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    color,
                    2,
                )

                # Confirm once streak threshold is reached
                if streak >= DETECTION_THRESHOLD:
                    with self._qr_map_lock:
                        already_logged = data in self.qr_map

                    if not already_logged:
                        map_pose = self._resolve_to_map(
                            corners.astype(np.float32), msg.header.stamp
                        )
                        if map_pose is not None:
                            mx, my = map_pose
                            sighting = QRSighting(
                                data=data,
                                map_x=mx,
                                map_y=my,
                                bbox=corners.astype(float),
                                confirmed=True,
                            )
                            with self._qr_map_lock:
                                self.qr_map[data] = sighting

                            self.get_logger().info(
                                f'QR confirmed: "{data}" → map ({mx:.3f}, {my:.3f})'
                            )

                            if is_target:
                                self._target_found_event.set()
                                self.get_logger().info(
                                    "*** TARGET QR FOUND — notifying lifecycle node ***"
                                )

        # Reset streaks for codes not seen this frame
        for key in list(self._detection_streak.keys()):
            if key not in seen_this_frame:
                self._detection_streak[key] = 0

        # Overlay QR map summary in top-left corner
        with self._qr_map_lock:
            summary = list(self.qr_map.keys())
        for i, label in enumerate(summary):
            colour = (0, 255, 0) if label == self._target_qr_data else (0, 165, 255)
            cv2.putText(
                display,
                f"[saved] {label}",
                (10, 25 + i * 22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                colour,
                2,
            )

        with self._display_lock:
            self._display_frame = display

    # ── pose resolution via TF + solvePnP ────────────────────────────────

    def _resolve_to_map(
        self, corners: np.ndarray, stamp
    ) -> Optional[Tuple[float, float]]:
        """
        Given the pixel bounding-box corners of a QR code, use solvePnP to
        estimate its pose in the camera frame, then transform to map frame via TF.

        Returns (map_x, map_y) or None on failure.
        """
        # Wait for intrinsics (should already be available, but be safe)
        if not self._intrinsics_ready.wait(timeout=2.0):
            self.get_logger().warn("Intrinsics not yet available — skipping pose resolve")
            return None

        half = QR_REAL_SIZE_M / 2.0
        object_points = np.array(
            [
                [-half, -half, 0.0],
                [half, -half, 0.0],
                [half, half, 0.0],
                [-half, half, 0.0],
            ],
            dtype=np.float32,
        )

        image_points = self._order_points(corners)
        dist = self._dist_coeffs.reshape(-1, 1)

        ok, rvec, tvec = cv2.solvePnP(
            object_points,
            image_points,
            self._k_mat,
            dist,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not ok:
            self.get_logger().warn("solvePnP failed — QR pose not resolved")
            return None

        # Camera-frame convention → ROS convention
        x_cam = float(tvec[2]) - GOAL_STANDOFF_M          # depth (forward)
        y_cam = -float(tvec[0]) - GOAL_STANDOFF_M         # left/right

        # Build a PoseStamped in camera_link frame
        ps = PoseStamped()
        ps.header.stamp = stamp
        ps.header.frame_id = "camera_link"
        ps.pose.position.x = x_cam
        ps.pose.position.y = y_cam
        ps.pose.position.z = 0.0
        ps.pose.orientation.w = 1.0

        try:
            ps_map = self._tf_buffer.transform(ps, "map", timeout=rclpy.duration.Duration(seconds=1.0))
            return ps_map.pose.position.x, ps_map.pose.position.y
        except Exception as exc:
            self.get_logger().warn(f"TF transform camera_link→map failed: {exc}")
            return None

    @staticmethod
    def _order_points(pts: np.ndarray) -> np.ndarray:
        """Return corners as (top-left, top-right, bottom-right, bottom-left)."""
        rect = np.zeros((4, 2), dtype="float32")
        s = pts.sum(axis=1)
        diff = np.diff(pts, axis=1)
        rect[0] = pts[np.argmin(s)]
        rect[2] = pts[np.argmax(s)]
        rect[1] = pts[np.argmin(diff)]
        rect[3] = pts[np.argmax(diff)]
        return rect
