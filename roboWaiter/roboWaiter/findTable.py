import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
import math


class FindTable(Nav2Client):  # Inherit directly — one node only
    def __init__(self):
        super().__init__()  # Initialises Nav2Client as the node
        
        # Camera subscriber
        self.camera_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.camera_callback,
            10
        )
        self.get_logger().info("FindTable node started")

    def camera_callback(self, msg):
        # TODO: process image, detect QR code, extract pose
        # When QR detected call self.moveToQRCode(x, y)
        pass

    def moveToQRCode(self, x=1.0, y=2.0, yaw=0.0):
        # TODO: use TF2 to convert QR code depth/angle into map x and y
        self.get_logger().info(f"Moving to table at x={x}, y={y}")
        self.send_goal(x, y, yaw)


def main(args=None):
    rclpy.init(args=args)
    node = FindTable()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
