#!/usr/bin/env python3
"""
state_machine.py — The brain of roboChef.
Cycles through IDLE -> MAKING -> DELIVERING for each order.

Publishes to /make_order (grab_part.py listens)
Publishes to /deliver_order (find_table.py / Nav2 listens)
Listens on /new_order for incoming orders
Listens on /make_done and /deliver_done for completion signals
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from robo_chef.order import Order


class StateMachine(Node):
    def __init__(self):
        super().__init__('state_machine')
        self.get_logger().info('[DEBUG] StateMachine __init__ starting...')

        self.unique_ID = 1
        self.orders = []
        self.current_order = None
        self.state = 'IDLE'
        self.making_done = False
        self.delivery_done = False

        # topics for receiving orders and done signals
        self.order_sub = self.create_subscription(
            String, '/new_order', self.order_callback, 10
        )
        self.get_logger().info('[DEBUG] Subscribed to /new_order')

        # check for done making orders
        self.make_done_sub = self.create_subscription(
            String, '/make_done', self.make_done_callback, 10
        )
        self.get_logger().info('[DEBUG] Subscribed to /make_done')

        # check for done delivering
        self.deliver_done_sub = self.create_subscription(
            String, '/deliver_done', self.deliver_done_callback, 10
        )
        self.get_logger().info('[DEBUG] Subscribed to /deliver_done')

        # topics for sending commands out
        self.state_pub = self.create_publisher(String, '/robot_state', 10)
        self.make_pub = self.create_publisher(String, '/make_order', 10)
        self.deliver_pub = self.create_publisher(String, '/target_qr', 10)
        self.get_logger().info('[DEBUG] Publishers created for /robot_state, /make_order, /target_qr')

        # check state once per second
        self.timer = self.create_timer(1.0, self.run_loop)
        self.get_logger().info('[DEBUG] StateMachine fully initialized. State: IDLE')

    def order_callback(self, msg):
        """
        Receives order string like "1, 3, 5, table 2"
        """
        self.get_logger().info(f'[DEBUG] ===== NEW ORDER RECEIVED =====')
        self.get_logger().info(f'[DEBUG] Raw message: "{msg.data}"')

        items = msg.data.split(',')
        parts = [int(x.strip()) for x in items[:-1]]
        table = items[-1].strip()

        new_order = Order(self.unique_ID, parts, table)
        self.orders.append(new_order)

        self.get_logger().info(f'[DEBUG] Order #{self.unique_ID}: parts={parts}, table="{table}"')
        self.get_logger().info(f'[DEBUG] Queue size: {len(self.orders)}')
        self.unique_ID += 1

    def make_done_callback(self, msg):
        self.get_logger().info(f'[DEBUG] Received /make_done signal: "{msg.data}"')
        self.making_done = True

    def deliver_done_callback(self, msg):
        self.get_logger().info(f'[DEBUG] Received /deliver_done signal: "{msg.data}"')
        self.delivery_done = True

    def order_to_string(self, order):
        """
        Converts an Order object back to a string like "1, 3, 5, table 2"
        so it can be sent as msg.data (which must be a string).
        """
        parts_str = ", ".join(str(p) for p in order.parts)
        return f"{parts_str}, {order.table_number}"

    def run_loop(self):
        if self.state == 'IDLE':
            if len(self.orders) > 0:
                self.current_order = self.orders.pop(0)
                self.making_done = False

                self.state = 'MAKING'

                # Convert Order object to string for publishing
                order_str = self.order_to_string(self.current_order)
                msg = String()
                msg.data = order_str
                self.make_pub.publish(msg)

                self.get_logger().info(f'[DEBUG] State: IDLE -> MAKING')
                self.get_logger().info(f'[DEBUG] Sent to /make_order: "{order_str}"')
                self.get_logger().info(f'[DEBUG] Remaining orders in queue: {len(self.orders)}')

        elif self.state == 'MAKING':
            if self.making_done:
                self.delivery_done = False
                self.state = 'DELIVERING'

                # Convert Order object to string for publishing
                order_str = self.order_to_string(self.current_order)
                msg = String()
                msg.data = order_str
                self.deliver_pub.publish(msg)

                self.get_logger().info(f'[DEBUG] State: MAKING -> DELIVERING')
                self.get_logger().info(f'[DEBUG] Sent to /deliver_order: "{order_str}"')

        elif self.state == 'DELIVERING':
            if self.delivery_done:
                self.get_logger().info(f'[DEBUG] State: DELIVERING -> IDLE')
                self.get_logger().info(f'[DEBUG] Order complete!')
                self.current_order = None
                self.state = 'IDLE'

        # Always publish current state
        state_msg = String()
        state_msg.data = self.state
        self.state_pub.publish(state_msg)


def main(args=None):
    rclpy.init(args=args)
    node = StateMachine()
    node.get_logger().info('[DEBUG] StateMachine node spinning...')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('[DEBUG] KeyboardInterrupt — shutting down')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
