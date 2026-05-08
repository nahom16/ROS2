#!/usr/bin/env python3

import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Vector3
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest,
    JointConstraint,
    Constraints,
    MoveItErrorCodes,
)

# ====================================================================
#  Positions
# ====================================================================

DROP_OFF = [ -1.2509628534317017,
 0.4605991083332519,
 2.0182671546936035,
3.7386953073688964,
-0.3476527372943323,0.2669454514980316]


LEVEL_WITH_ITEM =  [-0.4550137221813202, 0.6252872186848144, 0.2944689691066742,
        2.9403835970112304, -1.8513692061053675, -0.011817757283345998]

HOOK_INTO_ITEM = [-1.1972917318344116, 0.7871956068226318, 0.703270435333252,
                  3.469653292293213, -0.8008773962603968, -0.7105262915240687]

LIFT_ITEM_UP = [-1.2265785932540894, 0.5146543222614746, 0.6995487213134766,
                3.6115328508564453, -0.8649733702289026, -0.710545841847555]

JOINT_NAMES = [
    "elbow_joint",
    "shoulder_lift_joint",
    "shoulder_pan_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


class HookTest(Node):
    def __init__(self):
        super().__init__("hook_test")
        self.action_client = ActionClient(self, MoveGroup, "/move_action")
        print("Connecting to MoveGroup...")
        self.action_client.wait_for_server()
        print("Connected.\n")

    def move_to(self, name, joint_angles):
        print(f"Moving to {name}...")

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

        future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        result_future = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        if result_future.result().result.error_code.val == MoveItErrorCodes.SUCCESS:
            print(f"  Reached {name}.\n")
        else:
            print(f"  FAILED {name}. Error code: {result_future.result().result.error_code.val}\n")


def main():
    rclpy.init()
    robot = HookTest()

    print("=== Starting hook test ===\n")

    robot.move_to("1. Drop-off (start)", DROP_OFF)
    time.sleep(1)

    robot.move_to("2. Level with item", LEVEL_WITH_ITEM)
    time.sleep(1)

    # robot.move_to("3. Hook into item", HOOK_INTO_ITEM)
    # time.sleep(1)

    # robot.move_to("4. Lift item up", LIFT_ITEM_UP)
    # time.sleep(1)

    # robot.move_to("5. Drop-off (deliver)", DROP_OFF)

    print("=== Hook test complete ===")

    robot.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()



