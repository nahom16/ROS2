import threading

import rclpy
from find_table import FindTable  # Assuming your source is in find_table.py
from std_msgs.msg import String


def main(args=None):
    rclpy.init(args=args)

    # 1. Create a temporary node to listen for the target QR data message
    trigger_node = rclpy.create_node("qr_main_trigger")
    trigger_node.get_logger().info("Waiting for target QR data on topic: /target_qr")

    target_data = {"value": None}

    def trigger_callback(msg):
        target_data["value"] = msg.data
        trigger_node.get_logger().info(
            f"Target Received: '{msg.data}'. Starting FindTable..."
        )

    trigger_node.create_subscription(String, "/target_qr", trigger_callback, 10)

    # 2. Spin until a message is received
    while rclpy.ok() and target_data["value"] is None:
        rclpy.spin_once(trigger_node, timeout_sec=0.1)

    # 3. Clean up the trigger node and start the FindTable logic
    if target_data["value"] is not None:
        # Instantiate the class from your source
        finder_node = FindTable(target_qr_data=target_data["value"])

        # Create a thread to spin the node so callbacks (image/camera_info)
        # can run in the background while find_QR() executes its blocking logic.
        executor_thread = threading.Thread(
            target=rclpy.spin, args=(finder_node,), daemon=True
        )
        executor_thread.start()

        try:
            # Entry point to the search and navigation logic
            finder_node.find_QR()
        except KeyboardInterrupt:
            pass
        finally:
            finder_node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
