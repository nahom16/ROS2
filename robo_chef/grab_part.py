#!/usr/bin/env python3
"""
grab_part.py — Listens for orders on /make_order, moves the UR3e arm
to grab each part and place it on the TurtleBot, then signals /make_done.

Requires: ur_control.launch.py and ur_moveit.launch.py both running.
"""

import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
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
#  Joint positions for each part
#  Keys = part IDs (matching what the state machine sends)
#  Values = dict of named waypoints the arm moves through
#
#  Joint order: [elbow, shoulder_lift, shoulder_pan,
#                wrist_1, wrist_2, wrist_3]
#
#  TODO: Replace these with real measured positions
# ====================================================================

PART_POSITIONS = {
    1: {
        "above": [1.934, -3.4437, -1.3308, 3.1537, -1.7107, 0.1889],
        "grab":  [1.934, -3.4437, -1.2308, 3.1537, -1.7107, 0.1889],
        "place": [1.500, -2.800,  -1.0000, 2.800,  -1.5000, 0.0000],
    },
    3: {
        "above": [1.800, -3.200, -1.4000, 3.000, -1.6000, 0.2000],
        "grab":  [1.800, -3.200, -1.3000, 3.000, -1.6000, 0.2000],
        "place": [1.500, -2.800, -1.0000, 2.800, -1.5000, 0.0000],
    },
    5: {
        "above": [1.700, -3.100, -1.5000, 2.900, -1.5500, 0.1500],
        "grab":  [1.700, -3.100, -1.4000, 2.900, -1.5500, 0.1500],
        "place": [1.500, -2.800, -1.0000, 2.800, -1.5000, 0.0000],
    },
}

HOME = [1.934, -3.4437, -1.3308, 3.1537, -1.7107, 0.1889]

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

        # MoveGroup action client
        self.action_client = ActionClient(self, MoveGroup, "/move_action")
        self.get_logger().info("[DEBUG] Waiting for /move_action server...")
        self.action_client.wait_for_server()
        self.get_logger().info("[DEBUG] Connected to /move_action server!")

        # Subscribe to orders from state machine
        self.order_sub = self.create_subscription(
            String, "/make_order", self.order_callback, 10
        )
        self.get_logger().info("[DEBUG] Subscribed to /make_order")

        # Publish when done making
        self.done_pub = self.create_publisher(String, "/make_done", 10)
        self.get_logger().info("[DEBUG] Publisher created for /make_done")

        self.get_logger().info("[DEBUG] GrabPart node fully initialized. Waiting for orders...")

    def order_callback(self, msg):
        """
        Receives an order string like "1, 3, 5, table 2"
        Parses out the part IDs and grabs each one.
        """
        self.get_logger().info(f"[DEBUG] ===== ORDER RECEIVED =====")
        self.get_logger().info(f"[DEBUG] Raw message: '{msg.data}'")

        items = msg.data.split(",")
        self.get_logger().info(f"[DEBUG] Split items: {items}")

        # Everything except last item is a part ID
        parts = [int(x.strip()) for x in items[:-1]]
        # Last item is the table
        table = items[-1].strip()

        self.get_logger().info(f"[DEBUG] Parsed parts: {parts}")
        self.get_logger().info(f"[DEBUG] Parsed table: {table}")

        # Grab each part
        for i, part_id in enumerate(parts):
            self.get_logger().info(f"[DEBUG] --- Starting part {i+1}/{len(parts)}: part_id={part_id} ---")
            success = self.grab_and_place(part_id)
            if not success:
                self.get_logger().error(f"[DEBUG] FAILED on part {part_id}. Aborting order.")
                return
            self.get_logger().info(f"[DEBUG] --- Finished part {i+1}/{len(parts)}: part_id={part_id} ---")

        # All parts grabbed — signal done
        self.get_logger().info(f"[DEBUG] ===== ALL PARTS DONE =====")
        self.get_logger().info(f"[DEBUG] Publishing to /make_done...")
        done_msg = String()
        done_msg.data = "done"
        self.done_pub.publish(done_msg)
        self.get_logger().info(f"[DEBUG] Published 'done' to /make_done. Order complete!")

    def grab_and_place(self, part_id):
        """
        Moves the arm through the pick-and-place sequence for one part:
        home -> above part -> grab part -> above part -> place on turtlebot -> home
        """
        if part_id not in PART_POSITIONS:
            self.get_logger().error(f"[DEBUG] Unknown part ID: {part_id}. Known parts: {list(PART_POSITIONS.keys())}")
            return False

        positions = PART_POSITIONS[part_id]
        self.get_logger().info(f"[DEBUG] Found positions for part {part_id}")

        steps = [
            ("above part",         positions["above"]),
            ("grab part",          positions["grab"]),
            # TODO: activate gripper here
            ("lift above part",    positions["above"]),
            ("place on turtlebot", positions["place"]),
            # TODO: release gripper here
            ("return home",        HOME),
        ]

        for step_num, (step_name, joint_angles) in enumerate(steps, 1):
            self.get_logger().info(f"[DEBUG]   Step {step_num}/{len(steps)}: '{step_name}'")
            self.get_logger().info(f"[DEBUG]   Target joints: {joint_angles}")

            success = self.move_to(joint_angles)

            if not success:
                self.get_logger().error(f"[DEBUG]   Step '{step_name}' FAILED!")
                return False

            self.get_logger().info(f"[DEBUG]   Step '{step_name}' SUCCEEDED")
            time.sleep(0.5)

        self.get_logger().info(f"[DEBUG] Part {part_id} grab-and-place complete!")
        return True

    def move_to(self, joint_angles):
        """
        Sends a joint-space goal to MoveGroup and waits for the result.
        """
        self.get_logger().info(f"[DEBUG]     move_to() called")
        self.get_logger().info(f"[DEBUG]     Building MotionPlanRequest...")

        request = MotionPlanRequest()
        request.group_name = "ur_manipulator"
        request.num_planning_attempts = 10
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.3
        request.max_acceleration_scaling_factor = 0.3
        request.workspace_parameters.header.frame_id = "base_link"
        request.workspace_parameters.min_corner = Vector3(x=-1.0, y=-1.0, z=-1.0)
        request.workspace_parameters.max_corner = Vector3(x=1.0, y=1.0, z=1.0)

        constraints = Constraints()
        for name, angle in zip(JOINT_NAMES, joint_angles):
            jc = JointConstraint()
            jc.joint_name = name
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

        self.get_logger().info(f"[DEBUG]     Sending goal to /move_action...")
        future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"[DEBUG]     Goal REJECTED by MoveGroup!")
            return False

        self.get_logger().info(f"[DEBUG]     Goal accepted. Waiting for result...")
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        error_code = result_future.result().result.error_code.val
        if error_code == MoveItErrorCodes.SUCCESS:
            self.get_logger().info(f"[DEBUG]     Motion SUCCEEDED (code: {error_code})")
            return True
        else:
            self.get_logger().error(f"[DEBUG]     Motion FAILED (code: {error_code})")
            return False


def main(args=None):
    rclpy.init(args=args)
    node = GrabPart()
    node.get_logger().info("[DEBUG] GrabPart node spinning...")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("[DEBUG] KeyboardInterrupt — shutting down")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
