"""Brazo UR3e por MoveIt 2 (move_group): mover articulaciones o la pose de tool0."""

import threading
import time
from typing import Any

from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    BoundingVolume,
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    OrientationConstraint,
    PlanningScene,
    PositionConstraint,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPositionIK
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

PLANNING_GROUP = "robot"
WORLD_FRAME = "world"
TOOL_LINK = "tool0"  # brida; la RG2 cuelga de aquí
ARM_JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)
SPEED_SCALING = 0.2  # fracción de velocidad y aceleración máximas (antes 0.4)
JOINT_TOLERANCE_RAD = 0.001
POSITION_TOLERANCE_M = 0.002
ORIENTATION_TOLERANCE_RAD = 0.02
PLANNING_ATTEMPTS = 10
PLANNING_TIME_S = 5.0
FLOOR_SIZE_M = (2.0, 2.0, 0.05)
FLOOR_TOP_Z_M = -0.05  # bajo la mesa real: el modelo de la RG2 choca antes que la pinza real
POLL_PERIOD_S = 0.01
IK_TIMEOUT_S = 0.5  # KDL necesita tiempo lejos de la semilla
IK_ATTEMPTS = 3


class Arm(Node):
    """Bloquea hasta que MoveIt y /joint_states están disponibles."""

    def __init__(self) -> None:
        super().__init__("arm")
        self._joint_positions: dict[str, float] = {}
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        self._move_client = ActionClient(self, MoveGroup, "move_action")
        self._scene_client = self.create_client(ApplyPlanningScene, "apply_planning_scene")
        self._ik_client = self.create_client(GetPositionIK, "compute_ik")

        # Callbacks en un hilo aparte para que los métodos públicos puedan bloquear
        executor = MultiThreadedExecutor()
        executor.add_node(self)
        threading.Thread(target=executor.spin, daemon=True).start()

        self.get_logger().info("Waiting for MoveIt (move_group)...")
        self._move_client.wait_for_server()
        self._scene_client.wait_for_service()
        while not all(joint in self._joint_positions for joint in ARM_JOINTS):
            time.sleep(POLL_PERIOD_S)
        self._add_floor()

    def move_joints(self, target: list[float]) -> bool:
        """Articulaciones en rad, orden ARM_JOINTS."""
        constraints = Constraints()
        for joint, position in zip(ARM_JOINTS, target):
            constraints.joint_constraints.append(JointConstraint(
                joint_name=joint, position=float(position),
                tolerance_above=JOINT_TOLERANCE_RAD, tolerance_below=JOINT_TOLERANCE_RAD, weight=1.0))
        return self._plan_and_execute(constraints)

    def move_pose(self, position: tuple[float, float, float],
                  orientation: tuple[float, float, float, float], link: str = TOOL_LINK) -> bool:
        """position (m) y cuaternión (x, y, z, w) en WORLD_FRAME."""
        pose = _pose(position, orientation)

        region = BoundingVolume()
        region.primitives.append(
            SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[POSITION_TOLERANCE_M]))
        region.primitive_poses.append(pose)
        position_constraint = PositionConstraint(
            link_name=link, constraint_region=region, weight=1.0)
        position_constraint.header.frame_id = WORLD_FRAME

        orientation_constraint = OrientationConstraint(
            link_name=link, orientation=pose.orientation,
            absolute_x_axis_tolerance=ORIENTATION_TOLERANCE_RAD,
            absolute_y_axis_tolerance=ORIENTATION_TOLERANCE_RAD,
            absolute_z_axis_tolerance=ORIENTATION_TOLERANCE_RAD, weight=1.0)
        orientation_constraint.header.frame_id = WORLD_FRAME

        return self._plan_and_execute(Constraints(
            position_constraints=[position_constraint],
            orientation_constraints=[orientation_constraint]))

    def can_reach(self, position: tuple[float, float, float],
                  orientation: tuple[float, float, float, float], link: str = TOOL_LINK,
                  seed: list[float] | None = None) -> bool:
        """IK sin colisiones, sin mover."""
        if not self._ik_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warning("compute_ik not available: reachability not checked")
            return True
        return self.ik(position, orientation, link, seed) is not None

    def ik(self, position: tuple[float, float, float],
           orientation: tuple[float, float, float, float], link: str = TOOL_LINK,
           seed: list[float] | None = None) -> list[float] | None:
        """Articulaciones (orden ARM_JOINTS) sin colisiones para esa pose, o None.

        KDL devuelve la solución más cercana a `seed` que encuentra.
        """
        if not self._ik_client.wait_for_service(timeout_sec=2.0):
            return None
        target = PoseStamped(pose=_pose(position, orientation))
        target.header.frame_id = WORLD_FRAME
        request = GetPositionIK.Request()
        request.ik_request.group_name = PLANNING_GROUP
        request.ik_request.ik_link_name = link
        request.ik_request.pose_stamped = target
        request.ik_request.robot_state.is_diff = True
        if seed is not None:
            request.ik_request.robot_state.joint_state.name = list(ARM_JOINTS)
            request.ik_request.robot_state.joint_state.position = [float(v) for v in seed]
        request.ik_request.avoid_collisions = True
        request.ik_request.timeout = Duration(seconds=IK_TIMEOUT_S).to_msg()
        for _ in range(IK_ATTEMPTS):  # KDL reinicia al azar: otro intento puede salir
            response = self._wait(self._ik_client.call_async(request))
            if response.error_code.val == MoveItErrorCodes.SUCCESS:
                state = response.solution.joint_state
                positions = dict(zip(state.name, state.position))
                return [positions[j] for j in ARM_JOINTS]
        return None

    def _plan_and_execute(self, constraints: Constraints) -> bool:
        goal = MoveGroup.Goal()
        goal.request.group_name = PLANNING_GROUP
        goal.request.goal_constraints.append(constraints)
        goal.request.num_planning_attempts = PLANNING_ATTEMPTS
        goal.request.allowed_planning_time = PLANNING_TIME_S
        goal.request.max_velocity_scaling_factor = SPEED_SCALING
        goal.request.max_acceleration_scaling_factor = SPEED_SCALING
        goal.request.start_state.is_diff = True
        goal.planning_options.planning_scene_diff.is_diff = True

        goal_handle = self._wait(self._move_client.send_goal_async(goal))
        if not goal_handle.accepted:
            return False
        result = self._wait(goal_handle.get_result_async()).result
        return result.error_code.val == MoveItErrorCodes.SUCCESS

    def _on_joint_states(self, msg: JointState) -> None:
        self._joint_positions.update(zip(msg.name, msg.position))

    def _add_floor(self) -> None:
        floor_pose = Pose()
        floor_pose.position.z = FLOOR_TOP_Z_M - FLOOR_SIZE_M[2] / 2
        floor_pose.orientation.w = 1.0

        floor = CollisionObject(id="floor", operation=CollisionObject.ADD)
        floor.header.frame_id = WORLD_FRAME
        floor.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(FLOOR_SIZE_M)))
        floor.primitive_poses.append(floor_pose)

        request = ApplyPlanningScene.Request(scene=PlanningScene(is_diff=True))
        request.scene.robot_state.is_diff = True
        request.scene.world.collision_objects.append(floor)
        self._wait(self._scene_client.call_async(request))

    @staticmethod
    def _wait(future: Future) -> Any:
        while not future.done():
            time.sleep(POLL_PERIOD_S)
        return future.result()


def _pose(position, orientation) -> Pose:
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in position)
    (pose.orientation.x, pose.orientation.y,
     pose.orientation.z, pose.orientation.w) = (float(v) for v in orientation)
    return pose
