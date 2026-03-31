import rclpy
from nav2_msgs.actions import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class FindTable(Node):
    def __init__(self):
        self.camera = 1
        self.navigation = 1
        self.goalServer = ActionClient(self, NavigateToPose, "navigate_to_pose")

    # Once the QR code is found then we must move to that position
    def moveToQRCode(self):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.stamp = self.now()
        goal_msg.pose.header.frame_id = "map"

        goal_msg.pose.pose.position.x = 2
        goal_msg.pose.pose.position.y = 0
        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.w = 1.0
        goal_msg.pose.pose.orientation.z = 0.0

        self._action_client.wait_for_server()
        return self._action_client.send_goal_async(goal_msg)
