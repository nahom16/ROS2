#!/usr/bin/env python3
import threading

import rclpy
from find_table import FindTable
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import Node, State, TransitionCallbackReturn

# The QR code string the robot should navigate to.
TARGET_QR = "Table2"


class robo_waiter(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("robo_waiter", **kwargs)
        self.node = None

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        # FindTable no longer takes the target QR here
        self.node = FindTable()
        executor = MultiThreadedExecutor()
        executor.add_node(self.node)
        self.get_logger().info(
            f"Node '{self.get_name()}' is in state '{state.label}'. Transitioning to 'configure'"
        )
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        if self.node:
            # Trigger spinning and storing QR codes
            self.node.start_search()

        self.get_logger().info(
            f"Node '{self.get_name()}' is in state '{state.label}'. Transitioning to 'activate'"
        )
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        if self.node:
            # Switch to navigating to the stored QR code
            self.node.go_to_target(TARGET_QR)

        self.get_logger().info(
            f"Node '{self.get_name()}' is in state '{state.label}'. Transitioning to 'deactivate'"
        )
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info(
            f"Node '{self.get_name()}' is in state '{state.label}'. Transitioning to 'shutdown'"
        )
        return TransitionCallbackReturn.SUCCESS


def main(args=None) -> None:
    rclpy.init(args=args)
    lifecycle_node = robo_waiter()
    rclpy.spin(lifecycle_node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
