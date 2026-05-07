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

# ---------------------------------------------------------------------------
# Display thread: owns the OpenCV window so imshow/waitKey always run on
# the same thread, avoiding the crash caused by calling them from ROS callbacks
# ---------------------------------------------------------------------------


def _display_thread_fn(node: "FindTable"):
    """Reads frames written by the ROS callback and renders them safely."""
    while not node._display_stop.is_set():
        with node._display_lock:
            frame = node._display_frame

        if frame is not None:
            cv2.imshow("ArUco Finder", frame)

        # waitKey drives the GUI event loop — must be called regularly
        key = cv2.waitKey(30)
        if key == ord("q"):
            break

    cv2.destroyAllWindows()


# ---------------------------------------------------------------------------
# Tuneable constants
# ---------------------------------------------------------------------------

# ArUco dictionary to use — must match the physical markers
ARUCO_DICT = cv2.aruco.DICT_4X4_50

# Real-world side length of the ArUco marker (metres)
MARKER_REAL_SIZE_M = 0.10

# Angular velocity used when searching (rad/s)
SEARCH_ANGULAR_VEL = 1.0

# Stop this far in front of the marker (metres)
GOAL_STANDOFF_M = 0.4

# How many consecutive detections before we consider the marker "found"
DETECTION_THRESHOLD = 1


class FindTable(Node):
    """
    ROS2 node that:
      1. Spins the TurtleBot in place while scanning camera frames for an ArUco marker.
      2. Once the target marker is found, estimates its pose from the bounding-box and
         publishes a /goal_pose for Nav2.
    """

    def __init__(self, target_marker_id: int):
        super().__init__(
            "find_table",
            parameter_overrides=[
                rclpy.parameter.Parameter(
                    "use_sim_time", rclpy.parameter.Parameter.Type.BOOL, True
                )
            ],
        )

        self._target_marker_id = target_marker_id
        self._nav2 = Nav2Interface(self)
        self._bridge = CvBridge()

        # ArUco detector setup (legacy API for OpenCV < 4.7)
        self._aruco_dict = cv2.aruco.Dictionary_get(ARUCO_DICT)
        self._aruco_params = cv2.aruco.DetectorParameters_create()
        self._aruco_params.adaptiveThreshWinSizeMin = 3
        self._aruco_params.adaptiveThreshWinSizeMax = 53
        self._aruco_params.adaptiveThreshWinSizeStep = 4
        self._aruco_params.minMarkerPerimeterRate = 0.01  # detect smaller markers
        self._aruco_params.errorCorrectionRate = 1.0       # max error tolerance

        # TF — used to transform goal from camera_link → map before publishing
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # State
        self._marker_found = False
        self._marker_bbox = None
        self._detection_count = 0
        self._search_active = False
        self._k_mat = None
        self._dist_coeffs = None

        # Thread event: set when the target marker is confirmed
        self._found_event = threading.Event()

        # Display thread state — callback writes here, display thread reads
        self._display_frame = None
        self._display_lock = threading.Lock()
        self._display_stop = threading.Event()
        self._display_thread = threading.Thread(
            target=_display_thread_fn, args=(self,), daemon=True
        )
        self._display_thread.start()

        # Subscriptions
        self._image_sub = None  # created lazily in find_marker()
        self._camera_info_sub = self.create_subscription(
            CameraInfo, "/camera/rgb/camera_info", self._camera_info_callback, 10
        )

        self.get_logger().info(
            f"FindTable ready — looking for ArUco marker ID: {self._target_marker_id}"
        )

    def destroy_node(self):
        self._display_stop.set()
        self._display_thread.join(timeout=1.0)
        super().destroy_node()

    # Public entry point
    def find_marker(self):
        """
        Main orchestration method:
          1. Start the image subscriber.
          2. Spin the robot while scanning frames.
          3. When the marker is found, stop and navigate to it.
        """
        self.get_logger().info("find_marker: starting image subscriber")
        self._start_image_subscriber()

        self.get_logger().info("find_marker: beginning search rotation")
        self._search_for_marker()

        # _search_for_marker() blocks until _found_event is set by the image callback
        self.get_logger().info("find_marker: marker found — stopping and navigating")
        self._nav2.stop()
        self._go_to_marker(self._marker_bbox)

    # Image subscriber

    def _start_image_subscriber(self):
        """Create the camera image subscription."""
        self._image_sub = self.create_subscription(
            Image, "/camera/rgb/image_raw", self._image_callback, 10
        )
        self.get_logger().info("Image subscriber started on /camera/image_raw")

    def _camera_info_callback(self, msg: CameraInfo):
        """Cache camera intrinsics + distortion for PnP."""
        if self._k_mat is None:
            self._k_mat = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self._dist_coeffs = np.array(msg.d, dtype=np.float64)

            self.get_logger().info(
                f"Camera fx = {self._k_mat[0]} px | "
                f"Distortion = {self._dist_coeffs}"
            )

    # Search by spinning

    def _search_for_marker(self):
        """
        Publish cmd_vel to spin the robot in place until the target ArUco marker
        is detected by the image callback. Blocks until _found_event is set.
        """
        self._search_active = True
        spin_timer = self.create_timer(5.0, self._spin_callback)

        self.get_logger().info("Searching — spinning in place...")
        self._found_event.wait()  # block until image callback sets this

        self._search_active = False
        spin_timer.cancel()
        self.get_logger().info("Search complete — ArUco target confirmed")

    def _spin_callback(self):
        """Timer callback: keep publishing spin velocity while searching."""
        if self._search_active:
            self._nav2.spin_in_place(SEARCH_ANGULAR_VEL)

    # Image callback — ArUco detection

    def _image_callback(self, msg: Image):
        """
        Convert ROS image to OpenCV, detect ArUco markers, check for target.
        Draws bounding box overlays and shows them in a live window.
        Sets _found_event when DETECTION_THRESHOLD consecutive detections occur.

        ArUco corners are returned in a consistent clockwise order starting from
        the top-left: [top-left, top-right, bottom-right, bottom-left]. No
        reordering is required before passing them to solvePnP.
        """
        if self._marker_found:
            return

        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().error(f"cv_bridge conversion failed: {e}")
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # corners: list of (1,4,2) arrays; ids: (N,1) array or None
        corners, ids, _ = cv2.aruco.detectMarkers(
            gray, self._aruco_dict, parameters=self._aruco_params
        )

        display = frame.copy()

        if ids is not None:
            for marker_corners, marker_id in zip(corners, ids.flatten()):
                # corners[i] has shape (1, 4, 2); squeeze to (4, 2)
                pts = marker_corners.reshape(4, 2).astype(int)

                if marker_id == self._target_marker_id:
                    self._detection_count += 1
                    color = (0, 255, 0)  # green
                    label = (
                        f"TARGET ({self._detection_count}/{DETECTION_THRESHOLD})"
                        f" ID={marker_id}"
                    )
                else:
                    # Wrong marker — orange box
                    color = (0, 165, 255)
                    label = f"ArUco ID={marker_id} (not target)"

                cv2.polylines(display, [pts], isClosed=True, color=color, thickness=2)

                text_origin = (pts[0][0], pts[0][1] - 10)
                cv2.putText(
                    display,
                    label,
                    text_origin,
                    fontFace=cv2.FONT_HERSHEY_SIMPLEX,
                    fontScale=0.6,
                    color=color,
                    thickness=2,
                )

                if (
                    marker_id == self._target_marker_id
                    and self._detection_count >= DETECTION_THRESHOLD
                ):
                    self._marker_found = True
                    # Keep (1, 4, 2) shape — estimatePoseSingleMarkers requires it
                    self._marker_bbox = marker_corners.astype(np.float32)
                    self._found_event.set()
        else:
            # Reset streak on miss
            self._detection_count = 0

        with self._display_lock:
            self._display_frame = display

    def _go_to_marker(self, bbox: np.ndarray):
        """
        Estimate ArUco marker pose using estimatePoseSingleMarkers and navigate to it.

        bbox is the raw (1, 4, 2) corners array straight from detectMarkers —
        estimatePoseSingleMarkers expects that shape, so no reshaping is needed.
        """
        if self._k_mat is None:
            self.get_logger().warn("Waiting for camera intrinsics...")
            while self._k_mat is None:
                rclpy.spin_once(self, timeout_sec=0.1)
            self.get_logger().info("Camera intrinsics received")

        # estimatePoseSingleMarkers expects the corners in (1, 4, 2) form,
        # which is exactly what detectMarkers returns for a single marker.
        rvec, tvec, _ = cv2.aruco.estimatePoseSingleMarkers(
            bbox,               # (1, 4, 2) corners
            MARKER_REAL_SIZE_M, # real-world side length in metres
            self._k_mat,
            self._dist_coeffs,
        )

        # rvec/tvec each have shape (1, 1, 3); squeeze to plain 1-D vectors
        rvec = rvec[0][0]
        tvec = tvec[0][0]

        self.get_logger().info(
            f"Marker pose (camera frame) → "
            f"x={tvec[0]:.3f}, y={tvec[1]:.3f}, z={tvec[2]:.3f}"
        )

        # OpenCV camera frame: Z forward, X right, Y down
        # Map to ROS goal: forward = tvec[2], lateral = -tvec[0]
        x_cam = float(tvec[2])
        y_cam = -1.0 * float(tvec[0])
        yaw_cam = math.atan2(y_cam, x_cam)

        if x_cam > GOAL_STANDOFF_M:
            x_cam -= GOAL_STANDOFF_M

        self._nav2.send_goal_action(
            x=x_cam, y=y_cam, yaw=yaw_cam, frame_id="base_footprint"
        )

