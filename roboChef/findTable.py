import rclpy
from nav2_msgs.actions import NavigateToPose
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from turtleBot.Nav2 import Nav2Client


class FindTable(Node):
    def __init__(self):
        self.camera = 1
        self.navigation = Nav2Client()

    # Once the QR code is found then we must move to that position
    def moveToQRCode(self):
        # TODO: use TF2 to shift the depth and angle of the QR code into an x and y to send to Nav2
        self.navigation.send_goal(1.0, 2.0)
