#!/usr/bin/env python3
"""
order_server.py — Web server that bridges the UI to the ROS 2 state machine.

Runs a Flask server on port 5000.
- POST /order  — receives {"items": [1, 3], "table": 2} and publishes to /new_order
- GET  /status — returns the current robot state from /robot_state

Run with: python3 order_server.py
Requires: pip install flask
"""

import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from flask import Flask, request, jsonify, send_file
import os

app = Flask(__name__)
ros_node = None


class OrderServer(Node):    
    def __init__(self):
        super().__init__("order_server")
        
        # Publisher for new orders
        self.order_pub = self.create_publisher(String, "/new_order", 10)
        
        # Subscriber for robot state
        self.current_state = "IDLE"
        self.state_sub = self.create_subscription(
            String, "/robot_state", self.state_callback, 10
        )
        
        self.get_logger().info("OrderServer node initialized")

    def state_callback(self, msg):        self.current_state = msg.data

    def publish_order(self, items, table):
        item_list = ", ".join(str(item) for item in items)
        order_str = f"{item_list}, table {table}"
        
        msg = String()
        msg.data = order_str
        self.order_pub.publish(msg)
        
        self.get_logger().info(f"Published order: '{order_str}'")
        return order_str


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
    html_path = os.path.join(os.path.dirname(__file__), "order_ui.html")
    return send_file(html_path)


@app.route("/status", methods=["GET"])
def get_status():
    return jsonify({"state": ros_node.current_state})


def main():
    global ros_node
    
    rclpy.init()
    ros_node = OrderServer()
    
    # Run ROS spin loop in background thread
    spin_thread = threading.Thread(target=rclpy.spin, args=(ros_node,), daemon=True)
    spin_thread.start()
    
    ros_node.get_logger().info("Starting Flask server on http://0.0.0.0:5000")
    
    # Disable reloader to prevent conflicts with ROS event loop
    app.run(host="0.0.0.0", port=5000, use_reloader=False)
    
    ros_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()