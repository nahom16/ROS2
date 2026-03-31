import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from order import Order


class StateMachine(Node):
    def __init__(self):
        super().__init__('state_machine')

        self.unique_ID = 1
        self.orders = []
        self.current_order = None
        self.state = 'IDLE'
        self.making_done = False
        self.delivery_done = False

        # topics for receiving orders and done signals
        self.order_sub = self.create_subscription(String, '/new_order', self.order_callback, 10)

        # check for done making orders
        self.make_done_sub = self.create_subscription(String, '/make_done', self.make_done_callback, 10)

        # check for done delivering
        self.deliver_done_sub = self.create_subscription(String, '/deliver_done', self.deliver_done_callback, 10)

        # topics for sending commands out
        self.state_pub = self.create_publisher(String, '/robot_state', 10)

        # send out make order instruction
        self.make_pub = self.create_publisher(String, '/make_order', 10)

        # send out deliver order instruction
        self.deliver_pub = self.create_publisher(String, '/deliver_order', 10)

        # check state once per second
        self.timer = self.create_timer(1.0, self.run_loop)
        self.get_logger().info('state machine node up')

    def order_callback(self, msg):
        # msg.data looks like "1, 3, 5, table 2"
        items = msg.data.split(',')
        parts = [int(x.strip()) for x in items[:-1]]   # everything except last
        table = items[-1].strip()                      # last item is the table
        new_order = Order(self.unique_ID, parts, table)
        self.orders.append(new_order)
        self.unique_ID += 1

    def make_done_callback(self, msg):
        self.making_done = True

    def deliver_done_callback(self, msg):
        self.delivery_done = True

    def run_loop(self):
        if self.state == 'IDLE':
            if len(self.orders) > 0:
                self.current_order = self.orders.pop(0)
                self.making_done = False

                self.state = 'MAKING'

                msg = String()
                msg.data = self.current_order
                self.make_pub.publish(msg)
                self.get_logger().info('sent order to arm: ' + self.current_order)

        elif self.state == 'MAKING':
            if self.making_done:
                self.delivery_done = False
                self.state = 'DELIVERING'

                msg = String()
                msg.data = self.current_order
                self.deliver_pub.publish(msg)
                self.get_logger().info('sent order to turtlebot')

        elif self.state == 'DELIVERING':
            if self.delivery_done:
                self.get_logger().info('done with order')
                self.current_order = None
                self.state = 'IDLE'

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