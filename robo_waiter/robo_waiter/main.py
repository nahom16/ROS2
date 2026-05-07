import threading

import rclpy
from find_table import FindTable
from std_msgs.msg import Int32


def main(args=None):
    rclpy.init(args=args)

    # 1. Create a temporary node to listen for the target ArUco marker ID
    trigger_node = rclpy.create_node("aruco_main_trigger")
    trigger_node.get_logger().info(
        "Waiting for target ArUco marker ID on topic: /target_marker_id"
    )

    target_data = {"value": None}

    def trigger_callback(msg):
        target_data["value"] = msg.data
        trigger_node.get_logger().info(
            f"Target Received: ID={msg.data}. Starting FindTable..."
        )

    trigger_node.create_subscription(Int32, "/target_marker_id", trigger_callback, 10)

    # 2. Spin until a message is received
    while rclpy.ok() and target_data["value"] is None:
        rclpy.spin_once(trigger_node, timeout_sec=0.1)

    # 3. Clean up the trigger node and start the FindTable logic
    if target_data["value"] is not None:
        trigger_node.destroy_node()

        finder_node = FindTable(target_marker_id=target_data["value"])

        # Create a thread to spin the node so callbacks (image/camera_info)
        # can run in the background while find_marker() executes its blocking logic.
        executor_thread = threading.Thread(
            target=rclpy.spin, args=(finder_node,), daemon=True
        )
        executor_thread.start()

        try:
            # Entry point to the search and navigation logic
            finder_node.find_marker()
        except KeyboardInterrupt:
            pass
        finally:
            finder_node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()

