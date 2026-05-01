#!/usr/bin/env python3
import threading

import rclpy
from find_table import FindTable
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import Node, State, TransitionCallbackReturn

# The QR code string the robot should navigate to
TARGET_QR = "Table2"


class RoboWaiter(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("robo_waiter", **kwargs)
        self._worker_node = None
        self._executor = None
        self._executor_thread = None

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info("Configuring...")

        self._worker_node = FindTable(target_qr_data=TARGET_QR)

        # Run FindTable in its own executor thread
        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self._worker_node)

        self._executor_thread = threading.Thread(
            target=self._executor.spin, daemon=True
        )
        self._executor_thread.start()

        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info("Activating...")

        if self._worker_node:
            # Start behavior (non-blocking now)
            self._worker_node.find_QR()

        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info("Deactivating...")
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self.get_logger().info("Shutting down...")

        if self._executor:
            self._executor.shutdown()

        if self._worker_node:
            self._worker_node.destroy_node()

        return TransitionCallbackReturn.SUCCESS


def main(args=None) -> None:
    rclpy.init(args=args)

    node = RoboWaiter()
    rclpy.spin(node)

    rclpy.shutdown()


if __name__ == "__main__":
    main()
