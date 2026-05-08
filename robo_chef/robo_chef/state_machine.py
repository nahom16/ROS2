#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from robo_chef.order import Order


class StateMachine(Node):
    def __init__(self):
        super().__init__('state_machine')
        
        self.next_id = 1
        self.order_queue = []
        self.current = None
        self.state = 'IDLE'
        self.ready_to_deliver = False
        self.delivery_complete = False

        # subscribers
        self.order_sub = self.create_subscription(
            String, '/new_order', self.order_callback, 10
        )
        self.make_done_sub = self.create_subscription(
            String, '/make_done', self.make_done_callback, 10
        )
        self.deliver_done_sub = self.create_subscription(
            String, '/deliver_done', self.deliver_done_callback, 10
        )

        # publishers
        self.state_pub = self.create_publisher(String, '/robot_state', 10)
        self.make_pub = self.create_publisher(String, '/make_order', 10)
        self.deliver_pub = self.create_publisher(String, '/target_qr', 10)

        self.timer = self.create_timer(1.0, self.run_loop)
        self.get_logger().info('StateMachine started')

    def order_callback(self, msg):
        parts = msg.data.split(',')
        item_numbers = [int(x.strip()) for x in parts[:-1]]
        table = parts[-1].strip()
        
        order = Order(self.next_id, item_numbers, table)
        self.order_queue.append(order)
        self.get_logger().info(f'Order #{self.next_id} queued: table {table}')
        self.next_id += 1

    def make_done_callback(self, msg):
        self.ready_to_deliver = True

    def deliver_done_callback(self, msg):
        self.delivery_complete = True

    def _format_order(self, order):
        parts = ", ".join(str(p) for p in order.parts)
        return f"{parts}, {order.table_number}"

    def run_loop(self):
        if self.state == 'IDLE':
            if self.order_queue:
                self.current = self.order_queue.pop(0)
                self.ready_to_deliver = False
                self.state = 'MAKING'
                
                msg = String()
                msg.data = self._format_order(self.current)
                self.make_pub.publish(msg)
                self.get_logger().info(f'Making: table {self.current.table_number}')

        elif self.state == 'MAKING' and self.ready_to_deliver:
            self.delivery_complete = False
            self.state = 'DELIVERING'
            
            msg = String()
            msg.data = self._format_order(self.current)
            self.deliver_pub.publish(msg)
            self.get_logger().info(f'Delivering to table {self.current.table_number}')

        elif self.state == 'DELIVERING' and self.delivery_complete:
            self.get_logger().info(f'Finished table {self.current.table_number}')
            self.current = None
            self.state = 'IDLE'

        # publish current state
        state_msg = String()
        state_msg.data = self.state
        self.state_pub.publish(state_msg)


def main(args=None):
    rclpy.init(args=args)
    node = StateMachine()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()