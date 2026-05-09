#!/usr/bin/env python3
"""
state_machine.py — The brain of roboChef.
Cycles through IDLE -> MAKING -> DELIVERING for each order.

When IDLE and the queue is empty the robot patrols:
  1. Drives to WAYPOINT  (7.2475, -1.6227, yaw=-0.027955)
  2. Returns to ORIGIN   (0.0, 0.0, yaw=0.0)
  3. Repeats until an order arrives.

When an order arrives mid-patrol the current Nav2 goal is cancelled
and the robot is sent straight back to ORIGIN before processing starts.

Publishes to /make_order   (grab_part.py listens)
Publishes to /aruco/navigate_to_id    (aruco_navigator.py / sends Nav2 goal)
Publishes to /robot_state  (current state string)
Listens on /new_order      for incoming orders
Listens on /make_done      for assembly-complete signal
Listens on /deliver_done   for delivery-complete signal
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String, Int32

from robo_chef.order import Order
import time
import re


# ---------------------------------------------------------------------------
# Patrol waypoints
# ---------------------------------------------------------------------------
WAYPOINT = (7.2475, -1.6227, -0.027955)   # (x, y, yaw)
ORIGIN   = (-0.15,   -0.10,      0.0)         # home position


def make_pose(x: float, y: float, yaw: float) -> PoseStamped:
    """Build a PoseStamped from (x, y, yaw) in the 'map' frame."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'

    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = 0.0

    # Convert yaw to quaternion (rotation around Z only)
    half = yaw / 2.0
    pose.pose.orientation.z = math.sin(half)
    pose.pose.orientation.w = math.cos(half)

    return pose


class StateMachine(Node):
    # Idle sub-phases for the patrol loop
    _IDLE_WAITING   = 'waiting'    # no nav goal in flight, decide what to do
    _IDLE_TO_WP     = 'to_wp'     # navigating to WAYPOINT
    _IDLE_TO_ORIGIN = 'to_origin' # navigating back to ORIGIN

    def __init__(self):
        super().__init__('state_machine')
        self.get_logger().info('[DEBUG] StateMachine __init__ starting...')

        self.unique_ID = 1
        self.orders = []
        self.current_order = None
        self.state = 'IDLE'
        self.making_done = False
        self.delivery_done = False

        # Idle-patrol tracking
        self._idle_phase = self._IDLE_WAITING
        self._nav_goal_handle = None   # handle to the in-flight Nav2 goal

        # ── Subscriptions ────────────────────────────────────────────────────
        self.order_sub = self.create_subscription(
            String, '/new_order', self.order_callback, 10)
        self.get_logger().info('[DEBUG] Subscribed to /new_order')

        self.make_done_sub = self.create_subscription(
            String, '/make_done', self.make_done_callback, 10)
        self.get_logger().info('[DEBUG] Subscribed to /make_done')

        self.deliver_done_sub = self.create_subscription(
            String, '/deliver_done', self.deliver_done_callback, 10)
        self.get_logger().info('[DEBUG] Subscribed to /deliver_done')

        # ── Publishers ───────────────────────────────────────────────────────
        self.state_pub   = self.create_publisher(String, '/robot_state', 10)
        self.make_pub    = self.create_publisher(String, '/make_order',  10)
        self.deliver_pub = self.create_publisher(Int32, '/aruco/navigate_to_id',   10)
        self.get_logger().info('[DEBUG] Publishers created')

        # ── Nav2 action client ───────────────────────────────────────────────
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.get_logger().info('[DEBUG] Nav2 action client created')

        # ── Timer ─────────────────────────────────────────────────────────────
        self.timer = self.create_timer(1.0, self.run_loop)
        self.get_logger().info('[DEBUG] StateMachine fully initialised. State: IDLE')

    # ── Subscription callbacks ───────────────────────────────────────────────

    def order_callback(self, msg: String):
        self.get_logger().info('[DEBUG] ===== NEW ORDER RECEIVED =====')
        self.get_logger().info(f'[DEBUG] Raw message: "{msg.data}"')

        items = msg.data.split(',')
        parts = [int(x.strip()) for x in items[:-1]]
        table = items[-1].strip()

        new_order = Order(self.unique_ID, parts, table)
        self.orders.append(new_order)

        self.get_logger().info(
            f'[DEBUG] Order #{self.unique_ID}: parts={parts}, table="{table}"')
        self.get_logger().info(f'[DEBUG] Queue size: {len(self.orders)}')
        self.unique_ID += 1

        # If we are currently patrolling, cancel and recall immediately
        if self.state == 'IDLE' and self._idle_phase != self._IDLE_WAITING:
            self.get_logger().info(
                '[DEBUG] Order arrived mid-patrol — cancelling nav goal & recalling to origin')
            self._cancel_nav_goal()
            time.sleep(2)
            self._send_nav_goal(*ORIGIN, label='recall-to-origin')
            self._idle_phase = self._IDLE_TO_ORIGIN

    def make_done_callback(self, msg: String):
        self.get_logger().info(f'[DEBUG] Received /make_done: "{msg.data}"')
        self.making_done = True

    def deliver_done_callback(self, msg: String):
        self.get_logger().info(f'[DEBUG] Received /deliver_done: "{msg.data}"')
        self.delivery_done = True

    # ── Nav2 helpers ─────────────────────────────────────────────────────────

    def _send_nav_goal(self, x: float, y: float, yaw: float, label: str = ''):
        """Send a NavigateToPose goal asynchronously and store the handle."""
        if not self._nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn('[WARN] navigate_to_pose action server not available')
            return

        goal = NavigateToPose.Goal()
        goal.pose = make_pose(x, y, yaw)
        goal.pose.header.stamp = self.get_clock().now().to_msg()

        self.get_logger().info(
            f'[DEBUG] Sending nav goal [{label}]: x={x}, y={y}, yaw={yaw:.4f}')

        send_future = self._nav_client.send_goal_async(goal)
        send_future.add_done_callback(
            lambda fut, lbl=label: self._goal_response_cb(fut, lbl))

    def _goal_response_cb(self, future, label: str):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn(f'[WARN] Nav goal [{label}] rejected')
            self._nav_goal_handle = None
            return
        self.get_logger().info(f'[DEBUG] Nav goal [{label}] accepted')
        self._nav_goal_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda fut, lbl=label: self._goal_result_cb(fut, lbl))

    def _goal_result_cb(self, future, label: str):
        status = future.result().status
        self._nav_goal_handle = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'[DEBUG] Nav goal [{label}] SUCCEEDED')
            self._on_nav_succeeded(label)
        else:
            self.get_logger().info(
                f'[DEBUG] Nav goal [{label}] ended with status={status} (cancelled or aborted)')

    def _on_nav_succeeded(self, label: str):
        """Advance the patrol state machine when a nav goal completes."""
        if self.state != 'IDLE':
            return  # state changed while navigating; ignore

        if label == 'idle-to-waypoint':
            self.get_logger().info('[DEBUG] Reached waypoint — returning to origin')
            self._idle_phase = self._IDLE_TO_ORIGIN
            self._send_nav_goal(*ORIGIN, label='idle-to-origin')

        elif label in ('idle-to-origin', 'recall-to-origin'):
            self.get_logger().info('[DEBUG] Back at origin')
            # If orders arrived while returning, run_loop will handle them;
            # otherwise restart the patrol.
            self._idle_phase = self._IDLE_WAITING

    def _cancel_nav_goal(self):
        """Request cancellation of the currently active Nav2 goal (fire-and-forget)."""
        if self._nav_goal_handle is not None:
            self.get_logger().info('[DEBUG] Cancelling in-flight nav goal')
            self._nav_goal_handle.cancel_goal_async()
            self._nav_goal_handle = None

    # ── Order helpers ─────────────────────────────────────────────────────────

    def order_to_string(self, order: Order) -> str:
        parts_str = ', '.join(str(p) for p in order.parts)
        return f'{parts_str}, {order.table_number}'

    # ── Main loop ─────────────────────────────────────────────────────────────

    def run_loop(self):
        if self.state == 'IDLE':
            if len(self.orders) > 0 and self._idle_phase == self._IDLE_WAITING:
                # Robot is at origin (or finished returning) — start the order
                self._start_making()

            elif len(self.orders) == 0 and self._idle_phase == self._IDLE_WAITING:
                # Nothing to do — begin patrol leg: go to waypoint
                self.get_logger().info('[DEBUG] Idle with no orders — patrolling to waypoint')
                self._idle_phase = self._IDLE_TO_WP
                self._send_nav_goal(*WAYPOINT, label='idle-to-waypoint')

            # (If _idle_phase is to_wp or to_origin, we're waiting for the
            #  nav result callback; nothing to do here.)

        elif self.state == 'MAKING':
            if self.making_done:
                self._start_delivering()

        elif self.state == 'DELIVERING':
            if self.delivery_done:
                self.get_logger().info('[DEBUG] State: DELIVERING -> IDLE')
                self.get_logger().info('[DEBUG] Order complete!')
                self.current_order = None
                self.state = 'IDLE'
                self._idle_phase = self._IDLE_WAITING

        # Always publish current state
        state_msg = String()
        state_msg.data = self.state
        self.state_pub.publish(state_msg)

    def _start_making(self):
        self.current_order = self.orders.pop(0)
        self.making_done = False
        self.state = 'MAKING'

        order_str = self.order_to_string(self.current_order)
        msg = String()
        msg.data = order_str
        self.make_pub.publish(msg)

        self.get_logger().info('[DEBUG] State: IDLE -> MAKING')
        self.get_logger().info(f'[DEBUG] Remaining orders in queue: {len(self.orders)}')

    def _start_delivering(self):
        self.delivery_done = False
        self.state = 'DELIVERING'

        msg = Int32()
        msg.data = int(re.search(r'\d+', self.current_order.table_number).group())
        self.deliver_pub.publish(msg)

        self.get_logger().info('[DEBUG] State: MAKING -> DELIVERING')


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
