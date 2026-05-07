import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient


class Nav2Interface:
    """
    Abstracts all Nav2 / motion-related ROS2 topic and action interfaces.
    Accepts a rclpy Node so it shares the same executor and clock.
    """

    def __init__(self, node):
        self._node = node

        # Publisher: in-place rotation via velocity commands
        self._cmd_vel_pub = node.create_publisher(
            TwistStamped,
            '/cmd_vel_nav',
            10
        )

        # Publisher: send a navigation goal directly on the topic
        # (Nav2 also listens here via its goal_pose topic bridge)
        self._goal_pose_pub = node.create_publisher(
            PoseStamped,
            '/goal_pose',
            10
        )

        # Action client: more robust alternative to the topic above
        # Gives us feedback and result callbacks
        self._nav_action_client = ActionClient(
            node,
            NavigateToPose,
            'navigate_to_pose'
        )

        self._node.get_logger().info('Nav2Interface initialised')

    # ------------------------------------------------------------------
    # Velocity helpers
    # ------------------------------------------------------------------

    def spin_in_place(self, angular_z: float = 3.14, frame_id = "map"):
        """Publish a single Twist to rotate the robot on the spot."""
        msg = TwistStamped()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.twist.angular.z = angular_z
        self._cmd_vel_pub.publish(msg)

    def stop(self):
        """Halt all motion."""
        self._cmd_vel_pub.publish(TwistStamped())

    # ------------------------------------------------------------------
    # Goal helpers
    # ------------------------------------------------------------------

    def send_goal_pose(self, x: float, y: float, yaw: float = 0.0,
                       frame_id: str = 'map'):
        """
        Publish a PoseStamped to /goal_pose.
        Nav2 picks this up through its SimpleCommanderAPI / goal_pose topic.

        Args:
            x, y    : position in the given frame
            yaw     : heading in radians (converted to quaternion internally)
            frame_id: coordinate frame, default 'map'
        """
        import math
        from geometry_msgs.msg import Quaternion

        pose = PoseStamped()
        pose.header.frame_id = frame_id

        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0

        # Convert yaw → quaternion (rotation around Z)
        q = Quaternion()
        q.w = math.cos(yaw / 2.0)
        q.z = math.sin(yaw / 2.0)
        pose.pose.orientation = q
        pose.header.stamp = self._node.get_clock().now().to_msg()

        self._goal_pose_pub.publish(pose)
        self._node.get_logger().info(
            f'Goal pose sent → x={x:.3f}, y={y:.3f}, yaw={math.degrees(yaw):.1f}°'
        )

    def send_goal_action(self, x: float, y: float, yaw: float = 0.0,
                         frame_id: str = 'map',
                         result_callback=None):
        """
        Send a NavigateToPose action goal — provides feedback and a result.
        result_callback(future) is called when navigation finishes.
        """
        import math
        from geometry_msgs.msg import Quaternion

        if not self._nav_action_client.wait_for_server(timeout_sec=5.0):
            self._node.get_logger().error('NavigateToPose action server not available')
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.stamp = self._node.get_clock().now().to_msg()
        goal_msg.pose.header.frame_id = frame_id
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y

        q = Quaternion()
        q.w = math.cos(yaw / 2.0)
        q.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation = q

        send_future = self._nav_action_client.send_goal_async(
            goal_msg,
            feedback_callback=self._feedback_callback
        )

        if result_callback:
            send_future.add_done_callback(result_callback)

    def _feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self._node.get_logger().debug(
            f'Nav2 feedback: distance remaining = '
            f'{feedback.distance_remaining:.2f} m'
        )

    def send_goal_action_blocking(self, x: float, y: float, yaw: float = 0.0,
                               frame_id: str = 'map'):
        """
        Send a NavigateToPose action goal and block until it completes or fails.
        Safe to call from the main thread while rclpy.spin() runs on another.
        """
        import math
        from geometry_msgs.msg import Quaternion
        import threading

        if not self._nav_action_client.wait_for_server(timeout_sec=5.0):
            self._node.get_logger().error('NavigateToPose action server not available')
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.stamp = self._node.get_clock().now().to_msg()
        goal_msg.pose.header.frame_id = frame_id
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y

        q = Quaternion()
        q.w = math.cos(yaw / 2.0)
        q.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation = q

        done_event = threading.Event()

        def goal_response_cb(future):
            goal_handle = future.result()
            if not goal_handle.accepted:
                self._node.get_logger().error('Goal rejected by Nav2')
                done_event.set()
                return
            self._node.get_logger().info('Goal accepted — navigating...')
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(result_cb)

        def result_cb(future):
            status = future.result().status
            self._node.get_logger().info(f'Navigation complete — status: {status}')
            done_event.set()

        send_future = self._nav_action_client.send_goal_async(
            goal_msg,
            feedback_callback=self._feedback_callback
        )
        send_future.add_done_callback(goal_response_cb)

        # Block the main thread until Nav2 reports completion
        done_event.wait()
        self._node.get_logger().info('Goal finished — returning control')



