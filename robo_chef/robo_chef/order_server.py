#!/usr/bin/env python3
"""
order_server.py — Web server that bridges the UI to the ROS 2 state machine.

Runs a Flask server on port 5000.
- POST /order  — receives {"items": [1, 3], "table": 2} and publishes "1, 3, table 2" to /new_order
- GET  /status — returns the current robot state from /robot_state

Run with: python3 order_server.py
Requires: pip install flask
"""

import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


from flask import Flask, request, jsonify, send_file
app = Flask(__name__)

# Global reference to the ROS node (set in main)
ros_node = None


class OrderServer(Node):
    def __init__(self):
        super().__init__("order_server")
        self.get_logger().info("[DEBUG] OrderServer node starting...")

        # Publisher to send orders to state machine
        self.order_pub = self.create_publisher(String, "/new_order", 10)
        self.get_logger().info("[DEBUG] Publisher created for /new_order")

        # Subscribe to robot state for the status endpoint
        self.current_state = "IDLE"
        self.state_sub = self.create_subscription(
            String, "/robot_state", self.state_callback, 10
        )
        self.get_logger().info("[DEBUG] Subscribed to /robot_state")

        self.get_logger().info("[DEBUG] OrderServer node ready.")

    def state_callback(self, msg):
        self.current_state = msg.data

    def publish_order(self, items, table):
        """
        Converts items=[1, 3] and table=2 into "1, 3, table 2"
        and publishes to /new_order.
        """
        parts_str = ", ".join(str(i) for i in items)
        order_str = f"{parts_str}, table {table}"

        msg = String()
        msg.data = order_str
        self.order_pub.publish(msg)

        self.get_logger().info(f"[DEBUG] Published to /new_order: '{order_str}'")
        return order_str


# ====================================================================
#  Flask routes
# ====================================================================

@app.route("/order", methods=["POST"])
def place_order():
    data = request.get_json()

    if not data or "items" not in data or "table" not in data:
        return jsonify({"error": "Missing 'items' or 'table' in request"}), 400

    items = data["items"]
    table = data["table"]

    if not items:
        return jsonify({"error": "No items selected"}), 400

    order_str = ros_node.publish_order(items, table)
    return jsonify({"status": "ok", "order": order_str})

@app.route("/")
def serve_ui():
    import os
    html_path = os.path.join(os.path.dirname(__file__), "order_ui.html")
    return send_file(html_path)


@app.route("/status", methods=["GET"])
def get_status():
    return jsonify({"state": ros_node.current_state})


# ====================================================================
#  Main — runs ROS 2 spin in a background thread, Flask in the main thread
# ====================================================================

def main():
    global ros_node

    rclpy.init()
    ros_node = OrderServer()

    # Spin ROS 2 in a background thread
    spin_thread = threading.Thread(target=rclpy.spin, args=(ros_node,), daemon=True)
    spin_thread.start()

    ros_node.get_logger().info("[DEBUG] Starting Flask server on http://0.0.0.0:5000")

    # Run Flask (use_reloader=False so it doesn't conflict with ROS)
    app.run(host="0.0.0.0", port=5000, use_reloader=False)

    ros_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()