#!/usr/bin/env python3
"""
grab_part.py — Listens for orders on /make_order, moves the UR3e arm
to each item position, then to the drop-off point.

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
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest,
    JointConstraint,
    Constraints,
    MoveItErrorCodes,
)

# ====================================================================
#  Item positions — joint angles for each item location
#  Joint order: [elbow, shoulder_lift, shoulder_pan,
#                wrist_1, wrist_2, wrist_3]
# ====================================================================

ITEM_POSITIONS = {
    1: [-1.6096272468566895, 0.9381958681293945, 0.30346232652664185,
                   3.7936388689228515, -0.2516873518573206, -0.2567537466632288],
    2: [-0.4550137221813202, 0.6252872186848144, 0.2944689691066742,
        2.9403835970112304, -1.8513692061053675, -0.011817757283345998],
    3: [-1.2511423826217651, 1.036999149913452, -0.3537786642657679,
        3.392552538509033, -1.2652776877032679, -0.011839214955465138],
}


ITEM_HOOK ={
    1: [-1.1972917318344116, 0.7871956068226318, 0.703270435333252,
                  3.469653292293213, -0.8008773962603968, -0.7105262915240687],
    2: [-0.4550137221813202, 0.6252872186848144, 0.2944689691066742,
        2.9403835970112304, -1.8513692061053675, -0.011817757283345998],
    3: [-1.2511423826217651, 1.036999149913452, -0.3537786642657679,
        3.392552538509033, -1.2652776877032679, -0.011839214955465138],
}

ITEM_LIFT = {
    1: [-1.2265785932540894, 0.5146543222614746, 0.6995487213134766,
                3.6115328508564453, -0.8649733702289026, -0.710545841847555],
    2: [-0.4550137221813202, 0.6252872186848144, 0.2944689691066742,
        2.9403835970112304, -1.8513692061053675, -0.011817757283345998],
    3: [-1.2511423826217651, 1.036999149913452, -0.3537786642657679,
        3.392552538509033, -1.2652776877032679, -0.011839214955465138],
}

- -1.756966471672058
- 0.4571234422871093
- 2.000765800476074
- 5.64020715931014
- -1.2380083242999476
- 0.29052484035491943


ITEM_DROP = {
     1: [-1.756966471672058, 0.4571234422871093, 2.000765800476074,
                5.64020715931014, -1.2380083242999476, 0.29052484035491943],
    2: [-1.756966471672058, 0.4571234422871093, 2.000765800476074,
                5.64020715931014, -1.2380083242999476, 0.29052484035491943],
    3: [-1.756966471672058, 0.4571234422871093, 2.000765800476074,
                5.64020715931014, -1.2380083242999476, 0.29052484035491943],
}

IDLE_STATE = [ -1.8551667928695679
, 0.7030116754719238
, 0.9970464706420898
, 2.8575216966816406
, -1.3896706740008753
, -0.01977092424501592
]

DROP_OFF = [ -1.2509628534317017,
 0.4605991083332519,
 2.0182671546936035,
3.7386953073688964,
-0.3476527372943323,0.2669454514980316]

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
        self.get_logger().info("[DEBUG] GrabPart node __init__ starting...")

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
                self.get_logger().error(f"[DEBUG] Unknown item {part_id}. Known items: {list(ITEM_POSITIONS.keys())}")
                continue

            # Move to item position
            self.get_logger().info(f"[DEBUG] Moving to item {part_id} position...")
            success = self.move_to(f"Item {part_id}", ITEM_POSITIONS[part_id])
            if not success:
                self.get_logger().error(f"[DEBUG] Failed to reach item {part_id}. Skipping.")
                continue
            time.sleep(1)

            self.get_logger().info(f"[DEBUG] Hooking item {part_id} position...")
            success = self.move_to(f"Item {part_id}", ITEM_HOOK[part_id])
            if not success:
                self.get_logger().error(f"[DEBUG] Failed to reach item {part_id}. Skipping.")
                continue
            time.sleep(1)

            self.get_logger().info(f"[DEBUG] Lifting item {part_id} position...")
            success = self.move_to(f"Item {part_id}", ITEM_LIFT[part_id])
            if not success:
                self.get_logger().error(f"[DEBUG] Failed to reach item {part_id}. Skipping.")
                continue
            time.sleep(1)
            # TODO: grab the item here (gripper close)

            # Move to drop-off
            self.get_logger().info(f"[DEBUG] Moving to drop-off...")
            success = self.move_to("Drop-off", DROP_OFF)
            if not success:
                self.get_logger().error(f"[DEBUG] Failed to reach drop-off. Skipping.")
                continue
            time.sleep(1)

            self.get_logger().info(f"[DEBUG] Dropping item {part_id} position...")
            success = self.move_to(f"Item {part_id}", ITEM_DROP[part_id])
            if not success:
                self.get_logger().error(f"[DEBUG] Failed to reach item {part_id}. Skipping.")
                continue
            time.sleep(1)

    

            self.get_logger().info(f"[DEBUG] Item {part_id} done!")

        self.get_logger().info(f"[DEBUG] ===== ALL ITEMS DONE =====")
        done_msg = String()
        done_msg.data = "done"

        self.get_logger().info(f"[DEBUG] returning to IDLE STATE ")
        success = self.move_to(f"Item {part_id}", IDLE_STATE)
        if not success:
            self.get_logger().error(f"[DEBUG] Failed to reach item {part_id}. Skipping.")
            time.sleep(1)
        self.done_pub.publish(done_msg)
        self.get_logger().info(f"[DEBUG] Published 'done' to /make_done")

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

