#!/usr/bin/env python3
import rclpy
from rclpy.executors import MultiThreadedExecutor

from find_table import FindTable

# The QR code data string the robot should navigate to.
# Change this to match whatever your physical/simulated QR encodes.
TARGET_QR = 'Table2'


def main():
    rclpy.init()

    node = FindTable(target_qr_data=TARGET_QR)

    # MultiThreadedExecutor lets the image callback and the spin timer
    # run concurrently without blocking each other.
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    # Run find_QR in a background thread so the executor can keep
    # processing ROS callbacks while the search is in progress.
    import threading
    mission = threading.Thread(target=node.find_QR, daemon=True)
    mission.start()

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info('Shutting down FindTable')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
