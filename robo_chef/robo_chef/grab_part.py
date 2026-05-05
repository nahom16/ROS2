#!/usr/bin/env python3
"""
grab_part.py — Listens for orders on /make_order, moves the UR3e arm
to each item position, then to the drop-off point on the TurtleBot
(located dynamically via the turtlebot_qr TF frame).

Requires:
    - ur_control.launch.py and ur_moveit.launch.py both running
    - perception.launch.py running (publishes turtlebot_qr TF)
"""

import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.duration import Duration

from geometry_msgs.msg import Vector3, PoseStamped
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from sensor_msgs.msg import JointState

from moveit_msgs.action import MoveGroup
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import (
    MotionPlanRequest,
    JointConstraint,
    PositionConstraint,
    PositionIKRequest,
    RobotState,
    Constraints,
    BoundingVolume,
    MoveItErrorCodes,
)

import tf2_ros
from tf2_ros import TransformException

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

ITEM_HOOK = {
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

# Old hardcoded drop-off — kept for fallback/comparison only.
# DROP_OFF = [-1.2509628534317017, 0.4605991083332519, 2.0182671546936035,
#             3.7386953073688964, -0.3476527372943323, 0.2669454514980316]

IDLE_STATE = [-1.8551667928695679, 0.7030116754719238, 0.9970464706420898,
              2.8575216966816406, -1.3896706740008753, -0.01977092424501592]



# Canonical UR joint order — what MoveIt's UR kinematics solver expects.
# This is independent of JOINT_NAMES (which matches /joint_states publishing
# order on this build). We use this explicitly when seeding IK.
UR_JOINT_ORDER = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

JOINT_NAMES = [
    "elbow_joint",
    "shoulder_lift_joint",
    "shoulder_pan_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# --------------------------------------------------------------------
# QR-based drop-off configuration
# --------------------------------------------------------------------
# Frame the QR is reported in (published by qr_detector node)
QR_FRAME = "turtlebot_qr"
# Frame the arm plans in
PLANNING_FRAME = "base_link"
# End-effector link (must match your MoveIt setup; usually tool0 for UR3e)
EE_LINK = "tool0"

# Offset from the QR origin to the approach point above it. Applied in
# BASE_LINK frame (world axes), so Z+ is straight up regardless of how
# the QR's local axes are oriented or how the TurtleBot is rotated.
APPROACH_OFFSET_XYZ = (0.0, 0.0, 0.15)
# Tilt applied to wrist_1 (in radians) to make the hook point slightly
# downward so the item slides forward off the hook. Positive = pitch
# down for a typical UR3e wrist orientation; flip the sign if it tilts
# the wrong way during testing.
RELEASE_WRIST_TILT_RAD = 0.30   # ~17 degrees, tweak after first test
WRIST_1_INDEX = JOINT_NAMES.index("wrist_1_joint")


class GrabPart(Node):
    def __init__(self):
        super().__init__("grab_part")
        self.get_logger().info("[DEBUG] GrabPart node __init__ starting...")

        self.callback_group = ReentrantCallbackGroup()

        # MoveIt action client
        self.action_client = ActionClient(
            self, MoveGroup, "/move_action",
            callback_group=self.callback_group
        )
        self.get_logger().info("[DEBUG] Waiting for /move_action server...")
        self.action_client.wait_for_server()
        self.get_logger().info("[DEBUG] Connected to /move_action server!")

        # MoveIt IK service client
        self.ik_client = self.create_client(
            GetPositionIK, "/compute_ik",
            callback_group=self.callback_group,
        )
        self.get_logger().info("[DEBUG] Waiting for /compute_ik service...")
        if not self.ik_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error(
                "[DEBUG] /compute_ik service not available after 10s. "
                "QR-based drop-off will fail."
            )
        else:
            self.get_logger().info("[DEBUG] Connected to /compute_ik service!")

        # TF buffer/listener — used to look up turtlebot_qr in base_link
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.get_logger().info("[DEBUG] TF listener up")

        # Latest joint state — needed to compute a wrist tilt delta from the
        # post-approach pose. Indexed by joint name.
        self._latest_joints = {}
        self._joints_lock = threading.Lock()
        self.joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self._joint_state_callback, 10,
            callback_group=self.callback_group
        )

        # Order subscription
        self.order_sub = self.create_subscription(
            String, "/make_order", self.order_callback, 10,
            callback_group=self.callback_group
        )
        self.get_logger().info("[DEBUG] Subscribed to /make_order")

        # Done publisher
        self.done_pub = self.create_publisher(String, "/make_done", 10)
        self.get_logger().info("[DEBUG] Publisher created for /make_done")

        self.get_logger().info("[DEBUG] GrabPart node ready. Waiting for orders...")

    # ----------------------------------------------------------------
    # Callbacks
    # ----------------------------------------------------------------

    def order_callback(self, msg):
        self.get_logger().info("[DEBUG] ===== ORDER RECEIVED =====")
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
            self.get_logger().info(
                f"[DEBUG] --- Item {i+1}/{len(parts)}: part_id={part_id} ---"
            )

            if part_id not in ITEM_POSITIONS:
                self.get_logger().error(
                    f"[DEBUG] Unknown item {part_id}. "
                    f"Known items: {list(ITEM_POSITIONS.keys())}"
                )
                continue

            # 1) Approach item
            if not self.move_to(f"Item {part_id} approach", ITEM_POSITIONS[part_id]):
                continue
            time.sleep(1)

            # 2) Hook item
            if not self.move_to(f"Item {part_id} hook", ITEM_HOOK[part_id]):
                continue
            time.sleep(1)

            # 3) Lift item
            if not self.move_to(f"Item {part_id} lift", ITEM_LIFT[part_id]):
                continue
            time.sleep(1)
            # TODO: gripper close here, if applicable

            # 4) Approach above the TurtleBot QR.
            #    Look up QR pose, solve IK seeded with current joints to pick
            #    a sensible IK solution close to the lift configuration, then
            #    send the resulting joint angles via the standard joint goal.
            approach_pose = self.lookup_approach_pose()
            if approach_pose is None:
                self.get_logger().error(
                    "[DEBUG] Could not resolve QR-based approach pose. Skipping item."
                )
                continue

            seed_joints = self.get_current_joints()
            if seed_joints is None:
                self.get_logger().error(
                    "[DEBUG] No current joint state available for IK seed. Skipping."
                )
                continue

            approach_joints = self.solve_ik(approach_pose, seed_joints)
            if approach_joints is None:
                self.get_logger().error(
                    "[DEBUG] IK could not find a solution for QR approach. Skipping."
                )
                continue

            if not self.move_to(f"QR approach (item {part_id})", approach_joints):
                self.get_logger().error("[DEBUG] Failed to reach QR approach. Skipping.")
                continue
            time.sleep(1)

            # 5) Tilt wrist_1 to release: read current joints, add a small
            # wrist_1 delta, send back as a joint goal. The arm stays at the
            # same XYZ; only the hook tilts.
            release_joints = self.compute_release_joints()
            if release_joints is None:
                self.get_logger().error(
                    "[DEBUG] Could not read joint_states for release tilt. Skipping."
                )
                continue

            if not self.move_to(f"Release tilt (item {part_id})", release_joints):
                self.get_logger().error("[DEBUG] Failed to tilt for release. Skipping.")
                continue
            time.sleep(1)

            self.get_logger().info(f"[DEBUG] Item {part_id} done!")

        # Return to idle and signal completion
        self.get_logger().info("[DEBUG] ===== ALL ITEMS DONE =====")
        self.get_logger().info("[DEBUG] Returning to IDLE_STATE")
        self.move_to("Idle", IDLE_STATE)

        done_msg = String()
        done_msg.data = "done"
        self.done_pub.publish(done_msg)
        self.get_logger().info("[DEBUG] Published 'done' to /make_done")

    # ----------------------------------------------------------------
    # Joint state tracking
    # ----------------------------------------------------------------

    def _joint_state_callback(self, msg: JointState):
        with self._joints_lock:
            for name, pos in zip(msg.name, msg.position):
                self._latest_joints[name] = pos

    def get_current_joints(self):
        """Return current joint angles in JOINT_NAMES order, or None if any
        are missing from /joint_states yet.
        """
        with self._joints_lock:
            try:
                return [self._latest_joints[n] for n in JOINT_NAMES]
            except KeyError:
                return None

    def compute_release_joints(self):
        """Read current joint angles and offset wrist_1 by RELEASE_WRIST_TILT_RAD."""
        joints = self.get_current_joints()
        if joints is None:
            return None
        joints = list(joints)
        joints[WRIST_1_INDEX] += RELEASE_WRIST_TILT_RAD
        self.get_logger().info(
            f"[DEBUG] Release tilt: wrist_1 "
            f"{joints[WRIST_1_INDEX] - RELEASE_WRIST_TILT_RAD:.3f} -> "
            f"{joints[WRIST_1_INDEX]:.3f} rad"
        )
        return joints

    # ----------------------------------------------------------------
    # IK solve via /compute_ik
    # ----------------------------------------------------------------

    def solve_ik(self, pose_stamped: PoseStamped, seed_joints,
                 timeout_sec: float = 5.0):
        """Call /compute_ik to find joint angles that put EE_LINK at the
        given pose. The seed (current joints) biases the solver toward an
        IK solution close to the current config, avoiding wild flips.

        The orientation passed to IK is the seed's *current* tool0
        orientation (looked up via TF), so the solver translates the arm
        without trying to rotate the wrist. Returns a list of joint angles
        in JOINT_NAMES order, or None on failure.

        Note: seed_joints is accepted for API symmetry but the seed is
        actually built fresh from self._latest_joints keyed by joint name,
        so ordering bugs can't poison the seed.
        """
        # Look up tool0's current orientation in the planning frame so we
        # can ask IK to keep that orientation at the new position.
        try:
            ee_tf = self.tf_buffer.lookup_transform(
                PLANNING_FRAME, EE_LINK,
                rclpy.time.Time(),
                timeout=Duration(seconds=2.0),
            )
        except TransformException as ex:
            self.get_logger().error(
                f"[DEBUG] IK seed: TF lookup {EE_LINK} -> {PLANNING_FRAME} "
                f"failed: {ex}"
            )
            return None

        target_pose = PoseStamped()
        target_pose.header.frame_id = PLANNING_FRAME
        target_pose.header.stamp = self.get_clock().now().to_msg()
        target_pose.pose.position = pose_stamped.pose.position
        target_pose.pose.orientation = ee_tf.transform.rotation

        # Build the seed RobotState in CANONICAL UR ORDER. Looking up each
        # value by joint name from /joint_states means we can never get the
        # mapping wrong — the values land on the joints they belong to
        # regardless of how /joint_states or JOINT_NAMES order things.
        with self._joints_lock:
            try:
                seed_positions = [self._latest_joints[n] for n in UR_JOINT_ORDER]
            except KeyError as e:
                self.get_logger().error(
                    f"[DEBUG] IK seed missing joint from /joint_states: {e}"
                )
                return None

        seed_state = RobotState()
        seed_state.joint_state.name = list(UR_JOINT_ORDER)
        seed_state.joint_state.position = list(seed_positions)

        # Build the IK request
        req = GetPositionIK.Request()
        req.ik_request = PositionIKRequest()
        req.ik_request.group_name = "ur_manipulator"
        req.ik_request.ik_link_name = EE_LINK
        req.ik_request.pose_stamped = target_pose
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout = Duration(seconds=timeout_sec).to_msg()
        req.ik_request.robot_state = seed_state

        self.get_logger().info(
            f"[DEBUG]   IK request: target=("
            f"{target_pose.pose.position.x:.3f}, "
            f"{target_pose.pose.position.y:.3f}, "
            f"{target_pose.pose.position.z:.3f}), "
            f"seed (UR order): "
            f"{[f'{v:.3f}' for v in seed_positions]}"
        )

        # Call the service synchronously by waiting on the future
        future = self.ik_client.call_async(req)
        done_event = threading.Event()
        future.add_done_callback(lambda _f: done_event.set())
        if not done_event.wait(timeout=timeout_sec + 2.0):
            self.get_logger().error("[DEBUG]   IK call timed out")
            return None

        response = future.result()
        if response is None:
            self.get_logger().error("[DEBUG]   IK call returned no response")
            return None

        ec = response.error_code.val
        if ec != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(
                f"[DEBUG]   IK failed. error_code={ec} "
                f"(SUCCESS=1, NO_IK_SOLUTION=-31, FRAME_TRANSFORM_FAILURE=-26)"
            )
            return None

        # Pull joint angles out of the response, mapped into JOINT_NAMES order
        # (the order our move_to() expects).
        names = list(response.solution.joint_state.name)
        positions = list(response.solution.joint_state.position)
        try:
            result = [positions[names.index(n)] for n in JOINT_NAMES]
        except ValueError as e:
            self.get_logger().error(
                f"[DEBUG]   IK response missing expected joint: {e}. "
                f"Got names: {names}"
            )
            return None

        # Compare IK result to the seed (in JOINT_NAMES order) so we can
        # see at a glance whether the solver flipped any joints.
        seed_in_jn = [self._latest_joints[n] for n in JOINT_NAMES]
        deltas = [abs(r - s) for r, s in zip(result, seed_in_jn)]
        self.get_logger().info(
            f"[DEBUG]   IK solution (JOINT_NAMES order): "
            f"{[f'{p:.3f}' for p in result]}"
        )
        self.get_logger().info(
            f"[DEBUG]   IK delta from seed: "
            f"{[f'{d:.3f}' for d in deltas]}"
        )
        return result

    # ----------------------------------------------------------------
    # TF lookup → approach pose
    # ----------------------------------------------------------------

    def lookup_approach_pose(self, timeout_sec: float = 2.0):
        """
        Look up turtlebot_qr's origin in base_link, then apply
        APPROACH_OFFSET_XYZ in BASE_LINK (i.e. world axes — Z+ is up).
        This avoids any ambiguity about which way the QR's local axes
        point. Returns a PoseStamped in base_link, or None on failure.
        """
        try:
            self.tf_buffer.can_transform(
                PLANNING_FRAME, QR_FRAME,
                rclpy.time.Time(),
                timeout=Duration(seconds=timeout_sec),
            )
            tf = self.tf_buffer.lookup_transform(
                PLANNING_FRAME, QR_FRAME,
                rclpy.time.Time(),
                timeout=Duration(seconds=timeout_sec),
            )
        except TransformException as ex:
            self.get_logger().error(
                f"[DEBUG] TF lookup {QR_FRAME} -> {PLANNING_FRAME} failed: {ex}"
            )
            return None

        qr_x = tf.transform.translation.x
        qr_y = tf.transform.translation.y
        qr_z = tf.transform.translation.z
        self.get_logger().info(
            f"[DEBUG] QR origin in {PLANNING_FRAME}: "
            f"x={qr_x:.3f} y={qr_y:.3f} z={qr_z:.3f}"
        )

        out = PoseStamped()
        out.header.frame_id = PLANNING_FRAME
        out.header.stamp = self.get_clock().now().to_msg()
        out.pose.position.x = qr_x + APPROACH_OFFSET_XYZ[0]
        out.pose.position.y = qr_y + APPROACH_OFFSET_XYZ[1]
        out.pose.position.z = qr_z + APPROACH_OFFSET_XYZ[2]
        out.pose.orientation.w = 1.0  # ignored by position-only goal

        p = out.pose.position
        self.get_logger().info(
            f"[DEBUG] Approach pose in {PLANNING_FRAME}: "
            f"x={p.x:.3f} y={p.y:.3f} z={p.z:.3f}"
        )
        return out

    # ----------------------------------------------------------------
    # MoveIt: joint-space goal (unchanged from original)
    # ----------------------------------------------------------------

    def move_to(self, name, joint_angles):
        self.get_logger().info(f"[DEBUG]   move_to('{name}') called")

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
        for joint_name, angle in zip(JOINT_NAMES, joint_angles):
            jc = JointConstraint()
            jc.joint_name = joint_name
            jc.position = angle
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        request.goal_constraints.append(constraints)

        return self._send_goal(name, request)

    # ----------------------------------------------------------------
    # MoveIt: Cartesian position-only goal (NEW)
    # ----------------------------------------------------------------

    def move_to_position(self, name, pose_stamped: PoseStamped,
                         position_tolerance: float = 0.01):
        """Send a position-only Cartesian goal to MoveIt: constrain
        EE_LINK to a small sphere around target xyz, leaving orientation
        free for the planner to choose. Use this for the approach above
        the QR; tilt is then applied as a wrist-joint delta.
        """
        self.get_logger().info(f"[DEBUG]   move_to_position('{name}') called")

        request = MotionPlanRequest()
        request.group_name = "ur_manipulator"
        request.num_planning_attempts = 10
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.1
        request.max_acceleration_scaling_factor = 0.1
        request.workspace_parameters.header.frame_id = PLANNING_FRAME
        request.workspace_parameters.min_corner = Vector3(x=-1.0, y=-1.0, z=-1.0)
        request.workspace_parameters.max_corner = Vector3(x=1.0, y=1.0, z=1.0)

        pos_constraint = PositionConstraint()
        pos_constraint.header.frame_id = pose_stamped.header.frame_id
        pos_constraint.link_name = EE_LINK
        pos_constraint.target_point_offset.x = 0.0
        pos_constraint.target_point_offset.y = 0.0
        pos_constraint.target_point_offset.z = 0.0

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [position_tolerance]

        bv = BoundingVolume()
        bv.primitives.append(sphere)
        bv.primitive_poses.append(pose_stamped.pose)
        pos_constraint.constraint_region = bv
        pos_constraint.weight = 1.0

        self.get_logger().info(
            f"[DEBUG]   PositionConstraint: link={pos_constraint.link_name}, "
            f"frame={pos_constraint.header.frame_id}, "
            f"sphere_radius={position_tolerance}, "
            f"sphere_center=({pose_stamped.pose.position.x:.3f}, "
            f"{pose_stamped.pose.position.y:.3f}, "
            f"{pose_stamped.pose.position.z:.3f}), "
            f"sphere_orient_w={pose_stamped.pose.orientation.w}"
        )

        constraints = Constraints()
        constraints.position_constraints.append(pos_constraint)
        request.goal_constraints.append(constraints)

        return self._send_goal(name, request)

    # ----------------------------------------------------------------
    # Shared goal-send helper
    # ----------------------------------------------------------------

    def _send_goal(self, name, request: MotionPlanRequest) -> bool:
        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 5
        goal.planning_options.planning_scene_diff.is_diff = True

        self.get_logger().info("[DEBUG]   Sending goal to /move_action...")

        goal_event = threading.Event()
        goal_handle_box = [None]

        def goal_response_callback(future):
            goal_handle_box[0] = future.result()
            goal_event.set()

        send_future = self.action_client.send_goal_async(goal)
        send_future.add_done_callback(goal_response_callback)
        goal_event.wait(timeout=30.0)

        goal_handle = goal_handle_box[0]
        if goal_handle is None:
            self.get_logger().error("[DEBUG]   Timed out waiting for goal response!")
            return False

        if not goal_handle.accepted:
            self.get_logger().error("[DEBUG]   Goal REJECTED by MoveGroup!")
            return False

        self.get_logger().info("[DEBUG]   Goal accepted. Waiting for execution...")

        result_event = threading.Event()
        result_box = [None]

        def result_callback(future):
            result_box[0] = future.result()
            result_event.set()

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(result_callback)
        result_event.wait(timeout=60.0)

        if result_box[0] is None:
            self.get_logger().error("[DEBUG]   Timed out waiting for result!")
            return False

        error_code = result_box[0].result.error_code.val
        if error_code == MoveItErrorCodes.SUCCESS:
            self.get_logger().info(f"[DEBUG]   Reached {name}!")
            return True
        else:
            self.get_logger().error(
                f"[DEBUG]   Failed to reach {name}. Error code: {error_code}"
            )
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


