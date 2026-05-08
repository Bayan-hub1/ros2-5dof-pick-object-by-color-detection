import json
import os
from dataclasses import dataclass
import xml.etree.ElementTree as ET
from typing import Dict, List, Tuple

from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


JOINT_NAMES = [
    "panda_joint1",
    "panda_joint2",
    "panda_joint3",
    "panda_joint4",
    "panda_joint5",
    "panda_joint6",
    "panda_joint7",
]
GRIPPER_JOINT_NAMES = [
    "panda_finger_joint1",
    "panda_finger_joint2",
]


@dataclass(frozen=True)
class MotionStage:
    positions: List[float]
    seconds: float


@dataclass(frozen=True)
class ScanWaypoint:
    name: str
    joints: List[float]
    table_xy: Tuple[float, float]


@dataclass(frozen=True)
class TableBounds:
    min_x: float
    max_x: float
    min_y: float
    max_y: float


HOME = [0.0, -0.65, 0.0, -2.1, 0.0, 1.55, 0.0]
LIFT = [0.0, 0.05, 0.2, -1.85, 0.0, 1.65, 0.0]
GRIPPER_OPEN = [0.04, 0.04]
GRIPPER_CONTACT_ERROR = 0.0015
DEFAULT_CUBE_SIZE = (0.05, 0.05, 0.05)
GRIPPER_PRECONTACT_CLEARANCE = 0.008
GRIPPER_HOLD_COMPRESSION = 0.0015
GRIPPER_CONTACT_CLEARANCE = 0.0012
GRIPPER_MIN_SAFE_LIMIT = 0.020
GRIPPER_MAX_SAFE_LIMIT = 0.038
IMAGE_CENTER_X = 640.0
IMAGE_CENTER_Y = 360.0
TABLE_FACING_WRIST = 0.0
BASKET_BASE_ROTATIONS: Dict[str, float] = {
    "red": 1.5708,
    "green": 3.14159,
    "blue": -1.5708,
}
CENTER_ADJUST_LIMIT = 0.28
APPROACH_STEP = 0.018
MAX_APPROACH_DROP = 0.50
FLOOR_RELEASE_DROP = 0.36
FLOOR_SETTLE_STEP = 0.08
PRE_GRASP_LIFT = 0.26
SLOW_APPROACH_LIFT = 0.16
GUARDED_GRASP_LIFT = 0.09
BASKET_BASE_TOP_Z = 0.020
CUBE_HALF_HEIGHT = 0.025
FALLBACK_TABLE_BOUNDS = TableBounds(min_x=-0.85, max_x=-0.25, min_y=-0.30, max_y=0.30)
CORNER_JOINT_SEEDS = {
    "far_left": [0.42, -0.22, -0.18, -1.95, 0.0, 1.78, TABLE_FACING_WRIST],
    "far_right": [-0.42, -0.22, 0.18, -1.95, 0.0, 1.78, TABLE_FACING_WRIST],
    "near_left": [0.44, -0.38, -0.20, -2.06, 0.0, 1.87, TABLE_FACING_WRIST],
    "near_right": [-0.44, -0.38, 0.20, -2.06, 0.0, 1.87, TABLE_FACING_WRIST],
}
CUBE_COLORS = ("red", "green", "blue")
BASKET_DROP_JOINT6 = 2.35
BASKET_APPROACH_TEMPLATE = [
    0.0,
    0.12,
    0.30,
    -1.86,
    0.02,
    BASKET_DROP_JOINT6,
    TABLE_FACING_WRIST,
]
STORED_BASKET_APPROACH_POSES: Dict[str, List[float]] = {
    color: [
        BASKET_BASE_ROTATIONS[color],
        *BASKET_APPROACH_TEMPLATE[1:],
    ]
    for color in CUBE_COLORS
}
class MotionExecutor(Node):
    def __init__(self) -> None:
        super().__init__("motion_executor")
        self.publisher_ = self.create_publisher(
            JointTrajectory, "/arm_controller/joint_trajectory", 10
        )
        self.gripper_publisher_ = self.create_publisher(
            JointTrajectory, "/gripper_controller/joint_trajectory", 10
        )
        self.arm_action_client = ActionClient(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"
        )
        self.gripper_action_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/gripper_controller/follow_joint_trajectory",
        )
        self.status_pub_ = self.create_publisher(String, "/sorting_status", 10)
        self.scan_pose_pub_ = self.create_publisher(String, "/motion/scan_pose", 10)
        self.subscription = self.create_subscription(
            String, "/sorting_task", self.handle_task, 10
        )
        self.create_subscription(String, "/vision/depth_feedback", self._handle_depth, 10)
        self.create_subscription(JointState, "/joint_states", self._handle_joint_state, 10)
        self._table_bounds = self._load_table_bounds_from_world()
        self._cube_sizes = self._load_cube_sizes_from_world()
        self._table_corners = self._table_corners_from_bounds(self._table_bounds)
        self._scan_waypoints = self._table_scan_waypoints(self._table_bounds)
        self._busy = False
        self._scan_index = 0
        self._current_scan_joints = list(self._scan_waypoints[0].joints)
        self._scan_started = False
        self._finger_positions: Dict[str, float] = {}
        self._finger_velocities: Dict[str, float] = {}
        self._depth_feedback: Dict = {}
        self._basket_approach_positions = {
            color: list(pose) for color, pose in STORED_BASKET_APPROACH_POSES.items()
        }
        self._secured_cubes = set()
        self._timers = []
        self.status_pub_.publish(String(data="idle"))
        self._schedule(1.0, lambda: self._command_gripper(GRIPPER_OPEN, 1.0))
        self._schedule(8.0, self._start_initial_scan)
        self.get_logger().info(
            "Motion executor ready. Using simple table-center contour tracking."
        )
        self.get_logger().info(
            "Stored basket approach arm positions: "
            + json.dumps(self._basket_approach_positions)
        )
        self.get_logger().info("Loaded cube sizes from world: " + json.dumps(self._cube_sizes))

    def handle_task(self, msg: String) -> None:
        if self._busy:
            return

        task = json.loads(msg.data)
        action = task.get("action", "pick")
        if action == "scan_start":
            self._run_scan(start=True)
            return
        if action == "scan_next":
            self._run_scan(start=False)
            return
        if action == "scan_adjust":
            self._adjust_scan_pose(task.get("pixel", {}))
            return
        if action == "track_color":
            self._track_color(task)
            return
        if action == "approach_color":
            self._approach_color(task)
            return
        if action == "grasp_place":
            self._grasp_place(task)
            return
        if action == "inspect":
            self._inspect_recorded_pose(task)
            return
        self.get_logger().warning(f"Ignoring unknown sorting action: {action}")

    def _run_scan(self, start: bool) -> None:
        self._busy = True
        self._scan_started = True
        if start:
            self._scan_index = 0
        else:
            self._scan_index = (self._scan_index + 1) % len(self._scan_waypoints)

        waypoint = self._scan_waypoints[self._scan_index]
        self._current_scan_joints = list(waypoint.joints)
        self.status_pub_.publish(String(data=f"busy:scan:{self._scan_index}"))
        self._command_gripper(GRIPPER_OPEN, 0.5)
        stages = [MotionStage(self._current_scan_joints, 2.0)]
        self._send_arm_trajectory(stages)
        self._schedule(2.2, self._finish_scan_step)
        self.get_logger().info(
            f"Moving to {waypoint.name} for color detection."
        )

    def _inspect_recorded_pose(self, task: Dict) -> None:
        self._busy = True
        object_id = task.get("object_id", "unknown")
        arm_joints = task.get("arm_joints", self._current_scan_joints)
        if len(arm_joints) != len(JOINT_NAMES):
            arm_joints = self._current_scan_joints
        self._current_scan_joints = list(arm_joints)
        self.status_pub_.publish(String(data=f"busy:inspect:{object_id}"))
        self._command_gripper(GRIPPER_OPEN, 0.5)
        self._send_arm_trajectory([MotionStage(self._current_scan_joints, 1.5)])
        self._schedule(1.7, lambda: self._finish_inspect(object_id))

    def _finish_inspect(self, object_id: str) -> None:
        self._busy = False
        self._publish_scan_pose()
        self.status_pub_.publish(String(data=f"inspect_ready:{object_id}"))

    def _start_initial_scan(self) -> None:
        if self._scan_started or self._busy:
            return

        self.get_logger().info("No external scan command received; starting scan.")
        self._run_scan(start=True)

    def _finish_scan_step(self) -> None:
        self._busy = False
        self._publish_scan_pose()
        self.status_pub_.publish(String(data=f"scan_ready:{self._scan_index}"))
        self.get_logger().info(
            f"{self._scan_waypoints[self._scan_index].name} pose ready."
        )

    def _adjust_scan_pose(self, pixel: Dict, reverse: bool = True) -> None:
        self._busy = True
        cx = float(pixel.get("cx", IMAGE_CENTER_X))
        cy = float(pixel.get("cy", IMAGE_CENTER_Y))
        x_error = max(-1.0, min(1.0, (cx - IMAGE_CENTER_X) / IMAGE_CENTER_X))
        y_error = max(-1.0, min(1.0, (cy - IMAGE_CENTER_Y) / IMAGE_CENTER_Y))
        direction = -1.0 if reverse else 1.0

        adjusted = list(self._current_scan_joints)
        adjusted[0] = self._clamp(
            adjusted[0] - direction * 0.030 * x_error,
            self._scan_waypoints[0].joints[0] - CENTER_ADJUST_LIMIT,
            self._scan_waypoints[0].joints[0] + CENTER_ADJUST_LIMIT,
        )
        adjusted[2] = self._clamp(
            adjusted[2] - direction * 0.016 * x_error,
            self._scan_waypoints[0].joints[2] - CENTER_ADJUST_LIMIT,
            self._scan_waypoints[0].joints[2] + CENTER_ADJUST_LIMIT,
        )
        # Keep height fixed during lateral tracking. The camera y error is not
        # controllable enough here and was driving the object out of frame.
        adjusted[1] = self._current_scan_joints[1]
        adjusted[6] = TABLE_FACING_WRIST
        self._current_scan_joints = adjusted
        self.status_pub_.publish(String(data=f"busy:center:{self._scan_index}"))
        self._send_arm_trajectory([MotionStage(adjusted, 1.0)])
        self._schedule(1.2, self._finish_scan_step)
        self.get_logger().info(
            f"Center adjust command: err=({cx - IMAGE_CENTER_X:.0f},"
            f"{cy - IMAGE_CENTER_Y:.0f}), reverse={reverse}, "
            f"joints=({adjusted[0]:.3f},{adjusted[1]:.3f},{adjusted[2]:.3f})."
        )

    def _track_color(self, task: Dict) -> None:
        color = task.get("color", "unknown")
        self.get_logger().info(
            f"Centering camera over {color} at same table-facing height."
        )
        self._adjust_scan_pose(
            task.get("pixel", {}),
            reverse=bool(task.get("reverse", False)),
        )

    def _approach_color(self, task: Dict) -> None:
        self._busy = True
        color = task.get("color", "unknown")
        step = int(task.get("step", 0))
        base_pose = task.get("arm_joints", self._current_scan_joints)
        if len(base_pose) != len(JOINT_NAMES):
            base_pose = self._current_scan_joints

        center_pose = self._scan_waypoints[0].joints
        adjusted = list(base_pose)
        adjusted[1] = self._clamp(
            adjusted[1] + APPROACH_STEP,
            center_pose[1] - CENTER_ADJUST_LIMIT,
            center_pose[1] + MAX_APPROACH_DROP,
        )
        adjusted[6] = TABLE_FACING_WRIST
        self._current_scan_joints = adjusted
        self.status_pub_.publish(String(data=f"busy:approach:{color}"))
        self._send_arm_trajectory([MotionStage(adjusted, 2.2)])
        self._schedule(2.4, lambda: self._finish_approach_step(color))
        self.get_logger().info(
            f"Slow table-perpendicular approach for {color}: "
            f"step={step}, joint2={adjusted[1]:.3f}."
        )

    def _finish_approach_step(self, color: str) -> None:
        self._busy = False
        self._publish_scan_pose()
        self.status_pub_.publish(String(data=f"approach_ready:{color}"))

    def _grasp_place(self, task: Dict) -> None:
        color = task["color"]
        cube_name = task["cube_name"]
        current_pose = task.get("arm_joints", self._current_scan_joints)
        if len(current_pose) != len(JOINT_NAMES):
            current_pose = self._current_scan_joints

        self._busy = True
        self.status_pub_.publish(String(data=f"busy:grasp:{color}"))
        self._current_scan_joints = list(current_pose)
        precontact, hold = self._gripper_targets_for_cube(cube_name)
        self._send_arm_trajectory([MotionStage(current_pose, 1.4)])
        self._command_gripper(GRIPPER_OPEN, 0.3)
        self._schedule(0.4, lambda: self._command_gripper(precontact, 1.2))
        self._schedule(1.7, lambda: self._start_adaptive_gripper_close(color, cube_name))
        self._schedule(
            6.4,
            lambda: self._lift_and_place_after_grasp(color, cube_name, current_pose),
        )
        self.get_logger().info(
            f"Closing on {cube_name} using world cube width: "
            f"precontact={precontact[0]:.4f}, hold={hold[0]:.4f}; "
            f"using staged contact close, then waiting for grip settle before lift."
        )

    def _start_adaptive_gripper_close(self, color: str, cube_name: str) -> None:
        self.get_logger().info(
            f"Starting adaptive staged gripper close for {cube_name}."
        )
        self._adaptive_gripper_step(color, cube_name, 0)

    def _adaptive_gripper_step(self, color: str, cube_name: str, index: int) -> None:
        targets = self._gripper_contact_profile_for_cube(cube_name)
        if index >= len(targets):
            final_gap = targets[-1]
            self.get_logger().info(
                f"Adaptive gripper close reached final target {final_gap:.4f}."
            )
            self._secure_cube_after_grasp(color, cube_name)
            return

        target = targets[index]
        self._command_gripper([target, target], 1.0)
        self._schedule(
            1.15,
            lambda: self._evaluate_gripper_contact(color, cube_name, index, target),
        )

    def _evaluate_gripper_contact(
        self, color: str, cube_name: str, index: int, target: float
    ) -> None:
        measured = self._average_finger_position()
        if measured is None:
            self.get_logger().warning(
                "No gripper joint state yet; continuing staged close."
            )
            self._adaptive_gripper_step(color, cube_name, index + 1)
            return

        compression_error = measured - target
        if compression_error > GRIPPER_CONTACT_ERROR:
            _, hold_targets = self._gripper_targets_for_cube(cube_name)
            hold = max(hold_targets[0], measured - 0.0002)
            self._command_gripper([hold, hold], 1.0)
            self._schedule(0.4, lambda: self._secure_cube_after_grasp(color, cube_name))
            self.get_logger().info(
                f"Adaptive close stopped on contact for {cube_name}: "
                f"target={target:.4f}, measured={measured:.4f}, hold={hold:.4f}."
            )
            return

        self.get_logger().info(
            f"Adaptive close step {index + 1}: "
            f"target={target:.4f}, measured={measured:.4f}."
        )
        self._adaptive_gripper_step(color, cube_name, index + 1)

    def _secure_cube_after_grasp(self, color: str, cube_name: str) -> None:
        if cube_name in self._secured_cubes:
            return

        self._secured_cubes.add(cube_name)
        self.get_logger().info(
            f"Secured {cube_name} with physical gripper hold."
        )

    def _lift_and_place_after_grasp(
        self, color: str, cube_name: str, grasp_pose: List[float]
    ) -> None:
        lift_pose = self._offset_pose(grasp_pose, joint1_offset=0.24)
        rotated_lift_pose = self._with_base_rotation(lift_pose, color)
        basket_approach_pose = list(self._basket_approach_positions[color])
        basket_release_pose = self._basket_release_pose(basket_approach_pose)
        stages = [
            MotionStage(grasp_pose, 0.4),
            MotionStage(lift_pose, 2.8),
            MotionStage(rotated_lift_pose, 5.4),
            MotionStage(basket_approach_pose, 8.4),
            MotionStage(basket_release_pose, 10.0),
        ]
        self._send_arm_trajectory(stages)
        self._schedule(
            10.2,
            lambda: self._guarded_basket_release(
                color, cube_name, basket_release_pose, basket_approach_pose
            ),
        )
        self.get_logger().info(
            f"Gripper held on {cube_name}; lifting, rotating base 180deg, "
            f"approaching stored {color} basket pose {basket_approach_pose}, "
            f"then using depth for release."
        )

    def _guarded_basket_release(
        self,
        color: str,
        cube_name: str,
        basket_pose: List[float],
        retreat_pose: List[float],
    ) -> None:
        if self._depth_near_surface():
            self.get_logger().info(
                f"Depth confirms {color} basket is close ({self._depth_text()}); releasing."
            )
            self._release_and_retreat(color, cube_name, retreat_pose)
            return

        settle_pose = self._basket_settle_pose(basket_pose)
        self._send_arm_trajectory([MotionStage(settle_pose, 1.8)])
        self._schedule(2.0, lambda: self._release_and_retreat(color, cube_name, retreat_pose))
        self.get_logger().warning(
            f"Depth not near {color} basket yet ({self._depth_text()}); "
            f"settling lower before release."
        )

    def _release_and_retreat(
        self, color: str, cube_name: str, retreat_pose: List[float]
    ) -> None:
        self._command_gripper(GRIPPER_OPEN, 0.8)
        stages = [
            MotionStage(retreat_pose, 2.0),
            MotionStage(self._scan_waypoints[0].joints, 5.0),
        ]
        self._schedule(0.9, lambda: self._release_cube_at_zone(color, cube_name))
        self._schedule(1.0, lambda: self._send_arm_trajectory(stages))
        self._schedule(6.2, lambda: self._finish(color))

    def _release_cube_at_zone(self, color: str, cube_name: str) -> None:
        self._secured_cubes.discard(cube_name)
        self.get_logger().info(
            f"Opening gripper over {color} basket for physical release of {cube_name}."
        )

    def _handle_depth(self, msg: String) -> None:
        self._depth_feedback = json.loads(msg.data)

    def _depth_near_surface(self) -> bool:
        return bool(
            self._depth_feedback.get("valid", False)
            and self._depth_feedback.get("near_pick", False)
        )

    def _depth_text(self) -> str:
        if not self._depth_feedback.get("valid", False):
            return "invalid"
        return f"{float(self._depth_feedback.get('center_depth_m', 0.0)):.3f}m"

    def _handle_joint_state(self, msg: JointState) -> None:
        for index, name in enumerate(msg.name):
            if name not in GRIPPER_JOINT_NAMES:
                continue

            if index < len(msg.position):
                self._finger_positions[name] = msg.position[index]
            if index < len(msg.velocity):
                self._finger_velocities[name] = msg.velocity[index]

    def _average_finger_position(self) -> float | None:
        positions = [
            self._finger_positions[name]
            for name in GRIPPER_JOINT_NAMES
            if name in self._finger_positions
        ]
        if len(positions) != len(GRIPPER_JOINT_NAMES):
            return None
        return sum(positions) / len(positions)

    def _gripper_targets_for_cube(self, cube_name: str) -> Tuple[List[float], List[float]]:
        size = self._cube_sizes.get(cube_name, DEFAULT_CUBE_SIZE)
        cube_width = max(size[0], size[1])
        half_width = cube_width / 2.0
        precontact = self._clamp(
            half_width + GRIPPER_PRECONTACT_CLEARANCE,
            GRIPPER_MIN_SAFE_LIMIT,
            GRIPPER_MAX_SAFE_LIMIT,
        )
        hold = self._clamp(
            half_width - GRIPPER_HOLD_COMPRESSION,
            GRIPPER_MIN_SAFE_LIMIT,
            GRIPPER_MAX_SAFE_LIMIT,
        )
        if hold > precontact:
            hold = precontact

        return [precontact, precontact], [hold, hold]

    def _gripper_contact_profile_for_cube(self, cube_name: str) -> List[float]:
        size = self._cube_sizes.get(cube_name, DEFAULT_CUBE_SIZE)
        cube_width = max(size[0], size[1])
        half_width = cube_width / 2.0
        _, hold_targets = self._gripper_targets_for_cube(cube_name)
        approach = self._clamp(
            half_width + GRIPPER_CONTACT_CLEARANCE,
            GRIPPER_MIN_SAFE_LIMIT,
            GRIPPER_MAX_SAFE_LIMIT,
        )
        light_hold = self._clamp(
            half_width,
            GRIPPER_MIN_SAFE_LIMIT,
            GRIPPER_MAX_SAFE_LIMIT,
        )
        hold = hold_targets[0]
        return sorted({approach, light_hold, hold}, reverse=True)

    def _offset_pose(self, pose: List[float], joint1_offset: float) -> List[float]:
        adjusted = list(pose)
        adjusted[1] = adjusted[1] - joint1_offset
        adjusted[6] = TABLE_FACING_WRIST
        return adjusted

    def _with_base_rotation(self, pose: List[float], color: str) -> List[float]:
        adjusted = list(pose)
        adjusted[0] = BASKET_BASE_ROTATIONS[color]
        adjusted[6] = TABLE_FACING_WRIST
        return adjusted

    def _basket_release_pose(self, pose: List[float]) -> List[float]:
        adjusted = list(pose)
        adjusted[1] = self._clamp(
            adjusted[1] + FLOOR_RELEASE_DROP,
            self._scan_waypoints[0].joints[1] - CENTER_ADJUST_LIMIT,
            self._scan_waypoints[0].joints[1] + MAX_APPROACH_DROP,
        )
        adjusted[5] = BASKET_DROP_JOINT6
        adjusted[6] = TABLE_FACING_WRIST
        return adjusted

    def _basket_settle_pose(self, pose: List[float]) -> List[float]:
        adjusted = list(pose)
        adjusted[1] = self._clamp(
            adjusted[1] + FLOOR_SETTLE_STEP,
            self._scan_waypoints[0].joints[1] - CENTER_ADJUST_LIMIT,
            self._scan_waypoints[0].joints[1] + MAX_APPROACH_DROP,
        )
        adjusted[5] = BASKET_DROP_JOINT6
        adjusted[6] = TABLE_FACING_WRIST
        return adjusted

    def _publish_scan_pose(self) -> None:
        waypoint = self._scan_waypoints[min(self._scan_index, len(self._scan_waypoints) - 1)]
        payload = {
            "index": self._scan_index,
            "name": waypoint.name,
            "arm_joints": self._current_scan_joints,
            "table_xy": {"x": waypoint.table_xy[0], "y": waypoint.table_xy[1]},
            "table_corners": {
                name: {"x": xy[0], "y": xy[1]} for name, xy in self._table_corners.items()
            },
            "basket_approach_arm_positions": self._basket_approach_positions,
            "mode": "table_center_tracking",
        }
        self.scan_pose_pub_.publish(String(data=json.dumps(payload)))

    def _clamp(self, value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def _load_table_bounds_from_world(self) -> TableBounds:
        try:
            root = self._load_world_root()
            table = root.find(".//model[@name='sorting_table']")
            if table is None:
                raise ValueError("sorting_table model not found")

            table_pose = self._pose_values(table.findtext("pose", "0 0 0 0 0 0"))
            top = table.find("./link[@name='table_top']")
            if top is None:
                raise ValueError("table_top link not found")

            top_pose = self._pose_values(top.findtext("pose", "0 0 0 0 0 0"))
            size_text = top.findtext("./visual/geometry/box/size")
            if size_text is None:
                size_text = top.findtext("./collision/geometry/box/size")
            if size_text is None:
                raise ValueError("table_top size not found")

            size = [float(value) for value in size_text.split()]
            center_x = table_pose[0] + top_pose[0]
            center_y = table_pose[1] + top_pose[1]
            return TableBounds(
                min_x=center_x - size[0] / 2.0,
                max_x=center_x + size[0] / 2.0,
                min_y=center_y - size[1] / 2.0,
                max_y=center_y + size[1] / 2.0,
            )
        except Exception as exc:
            self.get_logger().warning(
                f"Could not read table corners from world; using fallback bounds: {exc}"
            )
            return FALLBACK_TABLE_BOUNDS

    def _load_cube_sizes_from_world(self) -> Dict[str, Tuple[float, float, float]]:
        sizes: Dict[str, Tuple[float, float, float]] = {}
        try:
            root = self._load_world_root()
            for color in CUBE_COLORS:
                cube_name = self._cube_names_from_color(color)
                model = root.find(f".//model[@name='{cube_name}']")
                size_text = None
                if model is not None:
                    size_text = model.findtext(
                        "./link/visual/geometry/box/size"
                    ) or model.findtext("./link/collision/geometry/box/size")
                if size_text is None:
                    raise ValueError(f"{cube_name} size not found")

                values = [float(value) for value in size_text.split()]
                if len(values) < 3:
                    raise ValueError(f"{cube_name} size has fewer than 3 values")
                sizes[cube_name] = (values[0], values[1], values[2])
        except Exception as exc:
            self.get_logger().warning(
                f"Could not read cube sizes from world; using fallback size: {exc}"
            )

        for color in CUBE_COLORS:
            sizes.setdefault(self._cube_names_from_color(color), DEFAULT_CUBE_SIZE)
        return sizes

    def _load_world_root(self):
        share_dir = get_package_share_directory("robot_description")
        world_path = os.path.join(share_dir, "worlds", "pick_place.world")
        return ET.parse(world_path).getroot()

    def _pose_values(self, text: str) -> List[float]:
        values = [float(value) for value in text.split()]
        return values + [0.0] * (6 - len(values))

    def _table_corners_from_bounds(
        self, bounds: TableBounds
    ) -> Dict[str, Tuple[float, float]]:
        return {
            "far_left": (bounds.min_x, bounds.max_y),
            "far_right": (bounds.max_x, bounds.max_y),
            "near_left": (bounds.min_x, bounds.min_y),
            "near_right": (bounds.max_x, bounds.min_y),
        }

    def _table_center_waypoint(self, bounds: TableBounds) -> ScanWaypoint:
        center_x = (bounds.min_x + bounds.max_x) / 2.0
        center_y = (bounds.min_y + bounds.max_y) / 2.0
        return ScanWaypoint(
            "table_center",
            self._joints_for_table_xy(center_x, center_y, bounds),
            (center_x, center_y),
        )

    def _table_scan_waypoints(self, bounds: TableBounds) -> List[ScanWaypoint]:
        center_x = (bounds.min_x + bounds.max_x) / 2.0
        center_y = (bounds.min_y + bounds.max_y) / 2.0
        span_x = bounds.max_x - bounds.min_x
        span_y = bounds.max_y - bounds.min_y
        samples = [
            ("table_center", center_x, center_y),
            ("left_center", center_x - 0.25 * span_x, center_y),
            ("right_center", center_x + 0.25 * span_x, center_y),
            ("near_center", center_x, center_y - 0.25 * span_y),
            ("far_center", center_x, center_y + 0.25 * span_y),
        ]
        return [
            ScanWaypoint(name, self._joints_for_table_xy(x, y, bounds), (x, y))
            for name, x, y in samples
        ]

    def _joints_for_table_xy(
        self, x: float, y: float, bounds: TableBounds
    ) -> List[float]:
        x_ratio = self._ratio(x, bounds.min_x, bounds.max_x)
        y_ratio = self._ratio(y, bounds.min_y, bounds.max_y)
        far = self._lerp_joints(
            CORNER_JOINT_SEEDS["far_left"], CORNER_JOINT_SEEDS["far_right"], x_ratio
        )
        near = self._lerp_joints(
            CORNER_JOINT_SEEDS["near_left"], CORNER_JOINT_SEEDS["near_right"], x_ratio
        )
        joints = self._lerp_joints(near, far, y_ratio)
        joints[6] = TABLE_FACING_WRIST
        return joints

    def _ratio(self, value: float, low: float, high: float) -> float:
        if abs(high - low) < 1e-9:
            return 0.0
        return self._clamp((value - low) / (high - low), 0.0, 1.0)

    def _lerp_joints(self, start: List[float], end: List[float], ratio: float) -> List[float]:
        return [
            start_value + (end_value - start_value) * ratio
            for start_value, end_value in zip(start, end)
        ]

    def _send_arm_trajectory(self, stages: List[MotionStage]) -> None:
        trajectory = self._build_trajectory(stages)
        if self.arm_action_client.wait_for_server(timeout_sec=0.5):
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = trajectory
            future = self.arm_action_client.send_goal_async(goal)
            future.add_done_callback(
                lambda done: self._handle_trajectory_goal(done, "arm")
            )
            return

        self.get_logger().warning(
            "arm_controller action server unavailable; publishing trajectory topic."
        )
        self.publisher_.publish(trajectory)

    def _build_trajectory(self, stages: List[MotionStage]) -> JointTrajectory:
        trajectory = JointTrajectory()
        trajectory.joint_names = JOINT_NAMES
        for stage in stages:
            point = JointTrajectoryPoint()
            point.positions = stage.positions
            point.time_from_start.sec = int(stage.seconds)
            point.time_from_start.nanosec = int((stage.seconds % 1.0) * 1e9)
            trajectory.points.append(point)
        return trajectory

    def _command_gripper(self, positions: List[float], seconds: float) -> None:
        trajectory = JointTrajectory()
        trajectory.joint_names = GRIPPER_JOINT_NAMES
        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start.sec = int(seconds)
        point.time_from_start.nanosec = int((seconds % 1.0) * 1e9)
        trajectory.points.append(point)
        if self.gripper_action_client.wait_for_server(timeout_sec=0.5):
            goal = FollowJointTrajectory.Goal()
            goal.trajectory = trajectory
            future = self.gripper_action_client.send_goal_async(goal)
            future.add_done_callback(
                lambda done: self._handle_trajectory_goal(done, "gripper")
            )
            return

        self.get_logger().warning(
            "gripper_controller action server unavailable; publishing trajectory topic."
        )
        self.gripper_publisher_.publish(trajectory)

    def _handle_trajectory_goal(self, future, controller_name: str) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"{controller_name} trajectory goal rejected.")
            return

        self.get_logger().info(f"{controller_name} trajectory goal accepted.")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda done: self._handle_trajectory_result(done, controller_name)
        )

    def _handle_trajectory_result(self, future, controller_name: str) -> None:
        result = future.result().result
        if result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
            self.get_logger().info(f"{controller_name} trajectory completed.")
        else:
            self.get_logger().error(
                f"{controller_name} trajectory failed: "
                f"{result.error_code} {result.error_string}"
            )

    def _cube_names_from_color(self, color: str) -> str:
        return f"cube_{color}"

    def _finish(self, color: str) -> None:
        self._busy = False
        self.status_pub_.publish(String(data=f"done:{color}"))
        self.status_pub_.publish(String(data="idle"))
        self.get_logger().info(f"Completed sorting task for {color}.")

    def _schedule(self, delay: float, callback) -> None:
        timer = None

        def wrapped() -> None:
            nonlocal timer
            if timer is not None:
                timer.cancel()
            callback()

        timer = self.create_timer(delay, wrapped)
        self._timers.append(timer)


def main() -> None:
    rclpy.init()
    node = MotionExecutor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
