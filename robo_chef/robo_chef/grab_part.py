#!/usr/bin/env python3
"""
grab_part.py - UR3e pick and place with QR-based drop-off.
Pick positions are hardcoded (table is static).
Drop-off uses IK from turtlebot_qr TF frame (TurtleBot moves).
"""

import asyncio
from typing import Dict, List, Optional
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration

from geometry_msgs.msg import Vector3, PoseStamped
from std_msgs.msg import String
from sensor_msgs.msg import JointState

from moveit_msgs.action import MoveGroup
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import (
    MotionPlanRequest,
    JointConstraint,
    PositionIKRequest,
    RobotState,
    Constraints,
    MoveItErrorCodes,
)

import tf2_ros


JOINT_NAMES = [
    "elbow_joint",
    "shoulder_lift_joint",
    "shoulder_pan_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# Hardcoded pick positions (static table)
PICK_POSITIONS = {
    1: [-1.6096272468566895, 0.9381958681293945, 0.30346232652664185,
        3.7936388689228515, -0.2516873518573206, -0.2567537466632288],
    2: [-0.4550137221813202, 0.6252872186848144, 0.2944689691066742,
        2.9403835970112304, -1.8513692061053675, -0.011817757283345998],
    3: [-1.2511423826217651, 1.036999149913452, -0.3537786642657679,
        3.392552538509033, -1.2652776877032679, -0.011839214955465138],
}

PICK_HOOK = {
    1: [-1.1972917318344116, 0.7871956068226318, 0.703270435333252,
        3.469653292293213, -0.8008773962603968, -0.7105262915240687],
    2: [-0.4550137221813202, 0.6252872186848144, 0.2944689691066742,
        2.9403835970112304, -1.8513692061053675, -0.011817757283345998],
    3: [-1.2511423826217651, 1.036999149913452, -0.3537786642657679,
        3.392552538509033, -1.2652776877032679, -0.011839214955465138],
}

PICK_LIFT = {
    1: [-1.2265785932540894, 0.5146543222614746, 0.6995487213134766,
        3.6115328508564453, -0.8649733702289026, -0.710545841847555],
    2: [-0.4550137221813202, 0.6252872186848144, 0.2944689691066742,
        2.9403835970112304, -1.8513692061053675, -0.011817757283345998],
    3: [-1.2511423826217651, 1.036999149913452, -0.3537786642657679,
        3.392552538509033, -1.2652776877032679, -0.011839214955465138],
}

IDLE_STATE = [-1.8551667928695679, 0.7030116754719238, 0.9970464706420898,
              2.8575216966816406, -1.3896706740008753, -0.01977092424501592]

# Drop-off configuration
QR_FRAME = "turtlebot_qr"
PLANNING_FRAME = "base_link"
APPROACH_HEIGHT = 0.15
RELEASE_TILT = 0.30


class GrabPart(Node):
    def __init__(self):
        super().__init__("grab_part")
        
        self.callback_group = ReentrantCallbackGroup()
        
        # MoveIt action
        self.action_client = ActionClient(
            self, MoveGroup, "/move_action",
            callback_group=self.callback_group
        )
        self.action_client.wait_for_server()
        
        # IK service
        self.ik_client = self.create_client(
            GetPositionIK, "/compute_ik",
            callback_group=self.callback_group
        )
        self.ik_client.wait_for_service()
        
        # TF2
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # State
        self._current_joints: Dict[str, float] = {}
        self._busy = False
        self._order_queue: List[str] = []
        
        # Subscribers
        self.order_sub = self.create_subscription(
            String, "/make_order", self.order_callback, 10,
            callback_group=self.callback_group
        )
        self.joint_sub = self.create_subscription(
            JointState, "/joint_states", self.joint_callback, 10,
            callback_group=self.callback_group
        )
        
        # Publishers
        self.done_pub = self.create_publisher(String, "/make_done", 10)
        
        self.timer = self.create_timer(0.1, self.process_queue)
        self.get_logger().info("GrabPart ready")

    def joint_callback(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            self._current_joints[name] = pos

    def order_callback(self, msg: String):
        self._order_queue.append(msg.data)

    def process_queue(self):
        if self._busy or not self._order_queue:
            return
        self._busy = True
        order = self._order_queue.pop(0)
        asyncio.run_coroutine_threadsafe(
            self.execute_order(order),
            rclpy.get_global_executor().get_loop()
        )

    async def execute_order(self, order_string: str):
        parts = order_string.split(",")
        item_ids = [int(x.strip()) for x in parts[:-1]]
        
        for item_id in item_ids:
            # Pick sequence (hardcoded joints)
            if not await self.move_to_joints(f"pick_{item_id}", PICK_POSITIONS[item_id]):
                break
            await self.ros_sleep(0.5)
            
            if not await self.move_to_joints(f"hook_{item_id}", PICK_HOOK[item_id]):
                break
            await self.ros_sleep(0.5)
            
            if not await self.move_to_joints(f"lift_{item_id}", PICK_LIFT[item_id]):
                break
            await self.ros_sleep(0.5)
            
            # Drop-off via IK from QR pose
            qr_pose = self.get_qr_approach_pose()
            if qr_pose is None:
                self.get_logger().error("QR not found")
                break
            
            approach_joints = await self.solve_ik(qr_pose)
            if approach_joints is None:
                self.get_logger().error("IK failed for QR approach")
                break
            
            if not await self.move_to_joints("approach_qr", approach_joints):
                break
            await self.ros_sleep(0.5)
            
            # Release tilt
            release_joints = self.get_release_joints()
            if not await self.move_to_joints("release", release_joints):
                break
            await self.ros_sleep(0.5)
            
            self.get_logger().info(f"Item {item_id} complete")
        
        await self.move_to_joints("idle", IDLE_STATE)
        
        done_msg = String()
        done_msg.data = "done"
        self.done_pub.publish(done_msg)
        self._busy = False

    async def move_to_joints(self, name: str, angles: List[float]) -> bool:
        request = MotionPlanRequest()
        request.group_name = "ur_manipulator"
        request.num_planning_attempts = 10
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.1
        request.max_acceleration_scaling_factor = 0.1
        
        request.workspace_parameters.header.frame_id = PLANNING_FRAME
        request.workspace_parameters.min_corner = Vector3(x=-1.0, y=-1.0, z=-1.0)
        request.workspace_parameters.max_corner = Vector3(x=1.0, y=1.0, z=1.0)
        
        constraints = Constraints()
        for joint_name, angle in zip(JOINT_NAMES, angles):
            jc = JointConstraint()
            jc.joint_name = joint_name
            jc.position = angle
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        request.goal_constraints.append(constraints)
        
        return await self.send_goal(name, request)

    async def send_goal(self, name: str, request: MotionPlanRequest) -> bool:
        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 5
        
        try:
            goal_handle = await self.action_client.send_goal_async(goal)
            if not goal_handle.accepted:
                return False
            result = await goal_handle.get_result_async()
            return result.result.error_code.val == MoveItErrorCodes.SUCCESS
        except Exception as e:
            self.get_logger().error(f"{name}: {e}")
            return False

    def get_qr_approach_pose(self) -> Optional[PoseStamped]:
        try:
            tf = self.tf_buffer.lookup_transform(
                PLANNING_FRAME, QR_FRAME,
                rclpy.time.Time(seconds=0),
                timeout=Duration(seconds=1.0)
            )
        except Exception as e:
            self.get_logger().warn(f"QR lookup failed: {e}")
            return None
        
        pose = PoseStamped()
        pose.header.frame_id = PLANNING_FRAME
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = tf.transform.translation.x
        pose.pose.position.y = tf.transform.translation.y
        pose.pose.position.z = tf.transform.translation.z + APPROACH_HEIGHT
        pose.pose.orientation.w = 1.0
        return pose

    async def solve_ik(self, pose: PoseStamped) -> Optional[List[float]]:
        req = GetPositionIK.Request()
        req.ik_request = PositionIKRequest()
        req.ik_request.group_name = "ur_manipulator"
        req.ik_request.ik_link_name = "tool0"
        req.ik_request.pose_stamped = pose
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout = Duration(seconds=2.0).to_msg()
        
        # Seed with current joint state for better solutions
        if self._current_joints:
            seed_state = RobotState()
            seed_state.joint_state.name = JOINT_NAMES
            seed_state.joint_state.position = [self._current_joints.get(n, 0.0) for n in JOINT_NAMES]
            req.ik_request.robot_state = seed_state
        
        try:
            future = self.ik_client.call_async(req)
            result = await future
            
            if result.error_code.val != MoveItErrorCodes.SUCCESS:
                self.get_logger().warn(f"IK failed: error {result.error_code.val}")
                return None
            
            # Map back to JOINT_NAMES order
            names = result.solution.joint_state.name
            positions = result.solution.joint_state.position
            return [positions[names.index(n)] for n in JOINT_NAMES]
        except Exception as e:
            self.get_logger().error(f"IK exception: {e}")
            return None

    def get_release_joints(self) -> List[float]:
        if not self._current_joints:
            return list(IDLE_STATE)
        
        angles = []
        for name in JOINT_NAMES:
            angle = self._current_joints.get(name, 0.0)
            if name == "wrist_1_joint":
                angle += RELEASE_TILT
            angles.append(angle)
        return angles

    async def ros_sleep(self, seconds: float):
        start = self.get_clock().now()
        while (self.get_clock().now() - start) < Duration(seconds=seconds):
            await asyncio.sleep(0.01)


def main(args=None):
    rclpy.init(args=args)
    node = GrabPart()
    
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(node)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()