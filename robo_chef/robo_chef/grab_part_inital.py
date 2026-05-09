#!/usr/bin/env python3
"""
grab_part.py — Hardcoded drop-off version.

Listens for orders on /make_order, moves the UR3e arm to each item,
hooks it, lifts it, moves to a hardcoded drop-off, releases, then
returns to idle. Publishes 'done' on /make_done when complete.

Requires: ur_control.launch.py and ur_moveit.launch.py both running.
"""

import time
import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Vector3
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest,
    JointConstraint,
    Constraints,
    MoveItErrorCodes,
)

# ====================================================================
#  Item positions
#  Joint order: [elbow, shoulder_lift, shoulder_pan,
#                wrist_1, wrist_2, wrist_3]
# ====================================================================


ITEM_POSITIONS = {
    1: [1.798823658620016, -4.155260940591329, -1.9074996153460901, -0.8657621902278443, 0.4114902913570404, 1.665429711341858],
    2: [1.7295931021319788, -4.19984569172048, -1.4023130575763147, -0.5621006053737183, 3.025697946548462, 1.5984071493148804],
}

ITEM_HOOK = {
    1: [1.1261537710772913, -3.815681596795553, -2.2403863112079065, -0.5213545125773926, 0.7741243839263916, 1.6818723678588867],
    2: [1.729365650807516, -4.199679037133688, -1.0183208624469202, -0.6167715948871155, 2.7748234272003174, 1.598001480102539],
}

ITEM_LIFT = {
    1: [1.144538704548971, -3.619260450402731, -2.240375343953268, -0.6470962923816224, 0.7624906897544861, 1.6819262504577637],
    2: [1.7472932974444788, -3.8273383579649867, -1.0176656881915491, -0.8427403134158631, 2.7318859100341797, 1.6686508655548096],
}

ITEM_DROP = {
    1: [0.05068713823427373, -2.9603826008238734, -1.4518240133868616, -0.6476143163493653, 1.4270988702774048, 1.6818759441375732],
    2: [0.05068713823427373, -2.9603826008238734, -1.4518240133868616, -0.6476143163493653, 1.4270988702774048, 1.6818759441375732],
}

DROP_OFF = [-0.0035906434059143066,
            -3.0981370411314906,
            -1.452122990285055,
            -0.0749473136714478,
            1.426857829093933,
            1.6819828748703003]

IDLE_STATE = [1.7897794882403772,
            -3.5595365963377894,
            -1.5146220366107386,
            -1.4217214298299332,
            1.4284436702728271,
            1.6680967807769775]

JOINT_NAMES = [
    "elbow_joint",
    "shoulder_lift_joint",
    "shoulder_pan_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

class GrabPart(Node):
    def __init__(self):
        super().__init__("grab_part")
        self.get_logger().info("[DEBUG] GrabPart (hardcoded drop-off) __init__ starting...")

        self.callback_group = ReentrantCallbackGroup()

        self.action_client = ActionClient(
            self, MoveGroup, "/move_action",
            callback_group=self.callback_group
        )
        self.get_logger().info("[DEBUG] Waiting for /move_action server...")
        self.action_client.wait_for_server()
        self.get_logger().info("[DEBUG] Connected to /move_action server!")

        self.order_sub = self.create_subscription(
            String, "/make_order", self.order_callback, 10,
            callback_group=self.callback_group
        )
        self.get_logger().info("[DEBUG] Subscribed to /make_order")

        self.done_pub = self.create_publisher(String, "/make_done", 10)
        self.get_logger().info("[DEBUG] Publisher created for /make_done")

        self.get_logger().info("[DEBUG] GrabPart node ready. Waiting for orders...")

    def order_callback(self, msg):
        self.get_logger().info(f"[DEBUG] ===== ORDER RECEIVED =====")
        self.get_logger().info(f"[DEBUG] Raw message: '{msg.data}'")
        thread = threading.Thread(target=self.process_order, args=(msg.data,))
        thread.start()

    def process_order(self, order_string):
        items = order_string.split(",")
        parts = [int(x.strip()) for x in items[:-1]]
        table = items[-1].strip()

        self.get_logger().info(f"[DEBUG] Parts to grab: {parts}")
        self.get_logger().info(f"[DEBUG] Deliver to: {table}")

        for i, part_id in enumerate(parts):
            self.get_logger().info(f"[DEBUG] --- Item {i+1}/{len(parts)}: part_id={part_id} ---")

            if part_id not in ITEM_POSITIONS:
                self.get_logger().error(f"[DEBUG] Unknown item {part_id}. Known: {list(ITEM_POSITIONS.keys())}")
                continue

            # 1) Move to item position
            self.get_logger().info(f"[DEBUG] Moving to item {part_id} position...")
            if not self.move_to(f"Item {part_id} position", ITEM_POSITIONS[part_id]):
                self.get_logger().error(f"[DEBUG] Failed to reach item {part_id}. Skipping.")
                continue
            time.sleep(1)

            # 2) Hook item
            self.get_logger().info(f"[DEBUG] Hooking item {part_id}...")
            if not self.move_to(f"Item {part_id} hook", ITEM_HOOK[part_id]):
                self.get_logger().error(f"[DEBUG] Failed to hook item {part_id}. Skipping.")
                continue
            time.sleep(1)

            # 3) Lift item
            self.get_logger().info(f"[DEBUG] Lifting item {part_id}...")
            if not self.move_to(f"Item {part_id} lift", ITEM_LIFT[part_id]):
                self.get_logger().error(f"[DEBUG] Failed to lift item {part_id}. Skipping.")
                continue
            time.sleep(1)

            # 4) Move to drop-off
            self.get_logger().info(f"[DEBUG] Moving to drop-off...")
            if not self.move_to("Drop-off", DROP_OFF):
                self.get_logger().error(f"[DEBUG] Failed to reach drop-off. Skipping.")
                continue
            time.sleep(1)

            # 5) Release item
            self.get_logger().info(f"[DEBUG] Releasing item {part_id}...")
            if not self.move_to(f"Item {part_id} release", ITEM_DROP[part_id]):
                self.get_logger().error(f"[DEBUG] Failed to release item {part_id}. Skipping.")
                continue
            time.sleep(1)

            self.get_logger().info(f"[DEBUG] Item {part_id} done!")

        # Return to idle
        self.get_logger().info("[DEBUG] ===== ALL ITEMS DONE =====")
        self.get_logger().info("[DEBUG] Returning to IDLE_STATE...")
        self.move_to("Idle", IDLE_STATE)

        done_msg = String()
        done_msg.data = "done"
        self.done_pub.publish(done_msg)
        self.get_logger().info("[DEBUG] Published 'done' to /make_done")

    def move_to(self, name, joint_angles):
        self.get_logger().info(f"[DEBUG]   move_to('{name}') called")

        request = MotionPlanRequest()
        request.group_name = "ur_manipulator"
        request.num_planning_attempts = 10
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.1
        request.max_acceleration_scaling_factor = 0.1
        request.workspace_parameters.header.frame_id = "base_link"
        request.workspace_parameters.min_corner = Vector3(x=-1.0, y=-1.0, z=-1.0)
        request.workspace_parameters.max_corner = Vector3(x=1.0, y=1.0, z=1.0)

        constraints = Constraints()
        for joint_name, angle in zip(JOINT_NAMES, joint_angles):
            jc = JointConstraint()
            jc.joint_name = joint_name
            jc.position = angle
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        request.goal_constraints.append(constraints)

        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 5
        goal.planning_options.planning_scene_diff.is_diff = True

        self.get_logger().info(f"[DEBUG]   Sending goal to /move_action...")

        goal_event = threading.Event()
        goal_handle = None

        def goal_response_callback(future):
            nonlocal goal_handle
            goal_handle = future.result()
            goal_event.set()

        send_future = self.action_client.send_goal_async(goal)
        send_future.add_done_callback(goal_response_callback)
        goal_event.wait(timeout=30.0)

        if goal_handle is None:
            self.get_logger().error(f"[DEBUG]   Timed out waiting for goal response!")
            return False

        if not goal_handle.accepted:
            self.get_logger().error(f"[DEBUG]   Goal REJECTED by MoveGroup!")
            return False

        self.get_logger().info(f"[DEBUG]   Goal accepted. Waiting for execution...")

        result_event = threading.Event()
        result_wrapper = [None]

        def result_callback(future):
            result_wrapper[0] = future.result()
            result_event.set()

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(result_callback)
        result_event.wait(timeout=60.0)

        if result_wrapper[0] is None:
            self.get_logger().error(f"[DEBUG]   Timed out waiting for result!")
            return False

        error_code = result_wrapper[0].result.error_code.val
        if error_code == MoveItErrorCodes.SUCCESS:
            self.get_logger().info(f"[DEBUG]   Reached {name}!")
            return True
        else:
            self.get_logger().error(f"[DEBUG]   Failed to reach {name}. Error code: {error_code}")
            return False


def main(args=None):
    rclpy.init(args=args)
    node = GrabPart()
    node.get_logger().info("[DEBUG] GrabPart node spinning...")

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info("[DEBUG] Shutting down")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
