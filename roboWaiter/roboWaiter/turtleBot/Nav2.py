import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Quaternion


class Nav2Client(Node):
    def __init__(self):
        super().__init__("nav2_client")
        self.action_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._goal_handle = None

    def send_goal(self, x, y, yaw=0.0):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0

        # Convert yaw to quaternion
        import math
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.get_logger().info(f"Waiting for Nav2 action server...")
        self.action_client.wait_for_server()

        self.get_logger().info(f"Sending goal: x={x}, y={y}")
        send_goal_future = self.action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        self._goal_handle = future.result()
        if not self._goal_handle.accepted:
            self.get_logger().error("Goal rejected by Nav2")
            return
        self.get_logger().info("Goal accepted by Nav2")
        result_future = self._goal_handle.get_result_async()
        result_future.add_done_callback(self.goal_result_callback)

    def goal_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f"Navigation result: {result}")

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        pos = feedback.current_pose.pose.position
        self.get_logger().info(f"Current position: x={pos.x:.2f}, y={pos.y:.2f}")

    def cancel_goal(self):
        if self._goal_handle:
            self.get_logger().info("Cancelling navigation goal")
            self._goal_handle.cancel_goal_async()
