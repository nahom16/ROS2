#!/usr/bin/env python3
"""
ArUco Navigator Node
====================
Builds a persistent map of ArUco marker poses in the /map frame by
listening to the detector's output, then accepts navigation requests
by marker ID and drives the robot to that marker using Nav2.

Subscribes:
  /aruco/poses          (geometry_msgs/PoseArray)   — camera-frame poses
  /aruco/ids            (std_msgs/Int32MultiArray)   — parallel marker IDs
  /aruco/navigate_to_id (std_msgs/Int32)             — request: go to this ID

Publishes / Actions:
  /aruco/known_markers  (visualization_msgs/MarkerArray) — RViz markers
  navigate_to_pose      (nav2_msgs/action/NavigateToPose) — Nav2 action client

Parameters:
  map_frame          (str,   default "map")
  robot_frame        (str,   default "base_link")
  camera_frame       (str,   default "camera_optical_frame")
  nav_standoff_dist  (float, default 0.5)   stop this many metres in front of tag
  pose_avg_window    (int,   default 5)     rolling average over N observations
  marker_lifetime    (float, default 0.0)   RViz marker lifetime (0 = forever)
"""

import math
import threading
from collections import defaultdict, deque

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import numpy as np

from geometry_msgs.msg import PoseArray, PoseStamped, Pose, Point, Quaternion
from std_msgs.msg import Int32MultiArray, Int32, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from nav2_msgs.action import NavigateToPose

import tf2_ros
import tf2_geometry_msgs  # noqa: F401 – registers PoseStamped transform support


# ── helpers ───────────────────────────────────────────────────────────────────

def _quat_multiply(q1: Quaternion, q2: Quaternion) -> Quaternion:
    """Hamilton product of two quaternions."""
    x = q1.w*q2.x + q1.x*q2.w + q1.y*q2.z - q1.z*q2.y
    y = q1.w*q2.y - q1.x*q2.z + q1.y*q2.w + q1.z*q2.x
    z = q1.w*q2.z + q1.x*q2.y - q1.y*q2.x + q1.z*q2.w
    w = q1.w*q2.w - q1.x*q2.x - q1.y*q2.y - q1.z*q2.z
    q = Quaternion()
    q.x, q.y, q.z, q.w = x, y, z, w
    return q


def _yaw_from_quat(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _quat_from_yaw(yaw: float) -> Quaternion:
    q = Quaternion()
    q.w = math.cos(yaw / 2.0)
    q.z = math.sin(yaw / 2.0)
    return q


def _average_poses(poses: list[Pose]) -> Pose:
    """Average a list of Poses (position mean, quaternion SLERP approximation)."""
    avg = Pose()
    avg.position.x = float(np.mean([p.position.x for p in poses]))
    avg.position.y = float(np.mean([p.position.y for p in poses]))
    avg.position.z = float(np.mean([p.position.z for p in poses]))

    # Simple quaternion mean via normalised sum (good enough for small variance)
    qs = np.array([[p.orientation.x, p.orientation.y,
                    p.orientation.z, p.orientation.w] for p in poses])
    # Flip any quaternion that points away from the mean to keep them consistent
    ref = qs[0]
    for i in range(1, len(qs)):
        if np.dot(qs[i], ref) < 0:
            qs[i] = -qs[i]
    mean_q = qs.mean(axis=0)
    mean_q /= np.linalg.norm(mean_q)
    avg.orientation.x = float(mean_q[0])
    avg.orientation.y = float(mean_q[1])
    avg.orientation.z = float(mean_q[2])
    avg.orientation.w = float(mean_q[3])
    return avg


# ── node ─────────────────────────────────────────────────────────────────────

class ArucoNavigatorNode(Node):

    def __init__(self):
        super().__init__('aruco_navigator')

        # ── parameters ───────────────────────────────────────────────────────
        self.declare_parameter('map_frame',         'map')
        self.declare_parameter('robot_frame',       'base_link')
        self.declare_parameter('camera_frame',      'camera_optical_frame')
        self.declare_parameter('nav_standoff_dist', 0.5)
        self.declare_parameter('pose_avg_window',   5)
        self.declare_parameter('marker_lifetime',   0.0)

        self.map_frame        = self.get_parameter('map_frame').value
        self.robot_frame      = self.get_parameter('robot_frame').value
        self.camera_frame     = self.get_parameter('camera_frame').value
        self.standoff         = self.get_parameter('nav_standoff_dist').value
        self.avg_window       = self.get_parameter('pose_avg_window').value
        self.marker_lifetime  = self.get_parameter('marker_lifetime').value

        # ── state: {marker_id: deque[Pose in map frame]} ─────────────────────
        self._observations: dict[int, deque] = defaultdict(
            lambda: deque(maxlen=self.avg_window))
        self._known_map: dict[int, Pose] = {}   # averaged map-frame pose
        self._lock = threading.Lock()

        # ── TF ───────────────────────────────────────────────────────────────
        self.tf_buffer   = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ── Nav2 action client ────────────────────────────────────────────────
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._nav_goal_handle = None
        self._nav_lock = threading.Lock()

        # ── QoS ──────────────────────────────────────────────────────────────
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # ── subscribers ──────────────────────────────────────────────────────
        self.create_subscription(
            PoseArray, '/aruco/poses', self._poses_cb, sensor_qos)
        self.create_subscription(
            Int32MultiArray, '/aruco/ids', self._ids_cb, sensor_qos)
        self.create_subscription(
            Int32, '/aruco/navigate_to_id', self._nav_request_cb, 10)

        # ── publishers ───────────────────────────────────────────────────────
        self._marker_pub = self.create_publisher(
            MarkerArray, '/aruco/known_markers', 10)

        # ── periodic RViz publish ─────────────────────────────────────────────
        self.create_timer(1.0, self._publish_rviz_markers)

        # Cache latest poses/ids until both halves of a pair arrive
        self._latest_poses: PoseArray | None = None
        self._latest_ids:   list[int] | None = None
        self._latest_poses_stamp = None
        self._latest_ids_stamp   = None

        self.get_logger().info(
            f'ArUco navigator ready | map_frame={self.map_frame} '
            f'standoff={self.standoff} m  avg_window={self.avg_window}')

    # ── detection callbacks ───────────────────────────────────────────────────

    def _poses_cb(self, msg: PoseArray):
        self._latest_poses = msg
        self._latest_poses_stamp = self.get_clock().now()
        self._try_fuse()

    def _ids_cb(self, msg: Int32MultiArray):
        self._latest_ids = list(msg.data)
        self._latest_ids_stamp = self.get_clock().now()
        self._try_fuse()

    def _try_fuse(self):
        """When we have a matching poses+ids pair (within 0.1 s), process them."""
        if self._latest_poses is None or self._latest_ids is None:
            return
        if len(self._latest_poses.poses) != len(self._latest_ids):
            return  # mismatched — wait for next cycle

        # Accept if timestamps are within 100 ms of each other
        dt = abs((self._latest_poses_stamp - self._latest_ids_stamp).nanoseconds) * 1e-9
        if dt > 0.1:
            return

        poses = self._latest_poses
        ids   = self._latest_ids
        self._latest_poses = None
        self._latest_ids   = None

        source_frame = poses.header.frame_id or self.camera_frame

        for marker_id, cam_pose in zip(ids, poses.poses):
            map_pose = self._transform_pose_to_map(cam_pose, source_frame,
                                                   poses.header.stamp)
            if map_pose is None:
                continue

            with self._lock:
                self._observations[marker_id].append(map_pose)
                self._known_map[marker_id] = _average_poses(
                    list(self._observations[marker_id]))

            self.get_logger().debug(
                f'Updated marker {marker_id} in map frame | '
                f'x={map_pose.position.x:.3f} y={map_pose.position.y:.3f}')

    def _transform_pose_to_map(self, pose: Pose, source_frame: str,
                                stamp) -> Pose | None:
        """Transform a Pose from source_frame into map_frame via TF."""
        ps = PoseStamped()
        ps.header.frame_id = source_frame
        ps.header.stamp    = stamp
        ps.pose            = pose
        try:
            transformed = self.tf_buffer.transform(
                ps, self.map_frame, timeout=rclpy.duration.Duration(seconds=0.1))
            return transformed.pose
        except Exception as e:
            self.get_logger().warn(
                f'TF transform {source_frame}→{self.map_frame} failed: {e}',
                throttle_duration_sec=5.0)
            return None

    # ── navigation ────────────────────────────────────────────────────────────

    def _nav_request_cb(self, msg: Int32):
        marker_id = msg.data
        with self._lock:
            pose = self._known_map.get(marker_id)

        if pose is None:
            self.get_logger().warn(
                f'Marker ID {marker_id} not in map yet — '
                f'known IDs: {list(self._known_map.keys())}')
            return

        goal_pose = self._standoff_pose(pose)
        self.get_logger().info(
            f'Navigating to marker {marker_id} | '
            f'goal x={goal_pose.pose.position.x:.3f} '
            f'y={goal_pose.pose.position.y:.3f}')

        self._send_nav_goal(goal_pose)

    def _standoff_pose(self, marker_map_pose: Pose) -> PoseStamped:
        """
        Compute a goal PoseStamped that is `standoff` metres in front of the
        marker (i.e. along the marker's -Z axis in map frame) and facing it.
        """
        # Marker yaw in map frame
        marker_yaw = _yaw_from_quat(marker_map_pose.orientation)

        # Step back along the marker's facing direction
        goal_x = marker_map_pose.position.x - self.standoff * math.cos(marker_yaw)
        goal_y = marker_map_pose.position.y - self.standoff * math.sin(marker_yaw)

        # Robot should face the marker (opposite direction)
        robot_yaw = marker_yaw + math.pi

        goal = PoseStamped()
        goal.header.frame_id = self.map_frame
        goal.header.stamp    = self.get_clock().now().to_msg()
        goal.pose.position.x = goal_x
        goal.pose.position.y = goal_y
        goal.pose.position.z = 0.0
        goal.pose.orientation = _quat_from_yaw(robot_yaw)
        return goal

    def _send_nav_goal(self, goal_pose: PoseStamped):
        if not self._nav_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error('navigate_to_pose action server not available!')
            return

        # Cancel any in-flight goal first
        with self._nav_lock:
            if self._nav_goal_handle is not None:
                self._nav_goal_handle.cancel_goal_async()
                self._nav_goal_handle = None

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = goal_pose

        send_future = self._nav_client.send_goal_async(
            goal_msg, feedback_callback=self._nav_feedback_cb)
        send_future.add_done_callback(self._nav_goal_accepted_cb)

    def _nav_goal_accepted_cb(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('Nav2 goal was rejected.')
            return
        self.get_logger().info('Nav2 goal accepted.')
        with self._nav_lock:
            self._nav_goal_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(self._nav_result_cb)

    def _nav_feedback_cb(self, feedback_msg):
        fb = feedback_msg.feedback
        dist = fb.distance_remaining
        self.get_logger().info(
            f'  Nav2 feedback: {dist:.2f} m remaining',
            throttle_duration_sec=2.0)

    def _nav_result_cb(self, future):
        result = future.result()
        status = result.status
        with self._nav_lock:
            self._nav_goal_handle = None
        if status == 4:   # SUCCEEDED
            self.get_logger().info('Navigation succeeded!')
        elif status == 5:  # CANCELED
            self.get_logger().info('Navigation cancelled.')
        else:
            self.get_logger().warn(f'Navigation finished with status={status}')

    # ── RViz visualisation ────────────────────────────────────────────────────

    def _publish_rviz_markers(self):
        with self._lock:
            snapshot = dict(self._known_map)

        if not snapshot:
            return

        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        lifetime_msg = rclpy.duration.Duration(
            seconds=self.marker_lifetime).to_msg()

        for marker_id, pose in snapshot.items():
            # Axis arrow
            axis = Marker()
            axis.header.frame_id = self.map_frame
            axis.header.stamp    = now
            axis.ns              = 'aruco_axes'
            axis.id              = marker_id
            axis.type            = Marker.ARROW
            axis.action          = Marker.ADD
            axis.pose            = pose
            axis.scale.x = 0.15   # shaft length
            axis.scale.y = 0.02   # shaft diameter
            axis.scale.z = 0.02
            axis.color           = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
            axis.lifetime        = lifetime_msg
            arr.markers.append(axis)

            # Text label
            label = Marker()
            label.header.frame_id = self.map_frame
            label.header.stamp    = now
            label.ns              = 'aruco_labels'
            label.id              = marker_id
            label.type            = Marker.TEXT_VIEW_FACING
            label.action          = Marker.ADD
            label.pose            = pose
            label.pose.position.z += 0.15
            label.scale.z         = 0.12
            label.text            = f'ID {marker_id}'
            label.color           = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            label.lifetime        = lifetime_msg
            arr.markers.append(label)

        self._marker_pub.publish(arr)


# ── entry point ───────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = ArucoNavigatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
