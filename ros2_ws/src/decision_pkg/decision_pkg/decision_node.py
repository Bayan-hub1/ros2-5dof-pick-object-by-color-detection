import json
from typing import Dict, List, Optional, Set

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class DecisionNode(Node):
    def __init__(self) -> None:
        super().__init__("sorting_coordinator")
        self.publisher_ = self.create_publisher(String, "/sorting_task", 10)
        self.debug_pub_ = self.create_publisher(String, "/debug/target_object", 10)
        self.create_subscription(String, "/vision/detections", self.handle_detections, 10)
        self.create_subscription(String, "/vision/depth_feedback", self.handle_depth, 10)
        self.create_subscription(String, "/sorting_status", self.handle_status, 10)
        self.create_subscription(String, "/motion/scan_pose", self.handle_scan_pose, 10)

        self._completed: Set[str] = set()
        self._active: Optional[str] = None
        self._target_color: Optional[str] = None
        self._target_start_area = 0.0
        self._best_centered_area = 0.0
        self._best_centered_pose: List[float] = []
        self._last_approach_area = 0.0
        self._best_approach_area = 0.0
        self._best_approach_pose: List[float] = []
        self._last_seen_area = 0.0
        self._last_seen_pose: List[float] = []
        self._last_seen_pixel: Dict = {}
        self._approach_steps = 0
        self._track_attempts = 0
        self._stale_track_attempts = 0
        self._last_error_magnitude: Optional[float] = None
        self._reverse_tracking = True
        self._lost_frames = 0
        self._empty_scan_frames = 0
        self._current_scan_pose: Dict = {}
        self._depth_feedback: Dict = {}
        self._scan_ready = False
        self._last_waiting_log = self.get_clock().now()
        self._priority = ["red", "green", "blue"]
        self._center_tolerance_x_px = 80.0
        self._grasp_tolerance_x_px = 240.0
        self._edge_reject_margin_x_px = 90.0
        self._area_growth_ratio = 4.50
        self._min_grasp_area = 52000.0
        self._min_close_growth_ratio = 2.00
        self._lost_close_area = 30000.0
        self._min_track_area = 900.0
        self._min_approach_steps_before_close = 5
        self._min_depth_fallback_approach_steps = 2
        self._max_approach_steps = 24
        self._max_track_attempts = 18
        self._cube_names: Dict[str, str] = {
            "red": "cube_red",
            "green": "cube_green",
            "blue": "cube_blue",
        }
        self.create_timer(1.0, self._start_center_search_once)
        self.get_logger().info(
            "Sorting coordinator ready: visual-center, guarded-approach mode."
        )

    def _start_center_search_once(self) -> None:
        if self._active is not None or self._scan_ready:
            return

        self._active = "scan"
        self._publish_task({"action": "scan_start"})
        self.get_logger().info("Moving arm to table midpoint for color detection.")

    def handle_scan_pose(self, msg: String) -> None:
        self._current_scan_pose = json.loads(msg.data)

    def handle_depth(self, msg: String) -> None:
        self._depth_feedback = json.loads(msg.data)

    def handle_detections(self, msg: String) -> None:
        if not self._scan_ready or self._active is not None:
            return

        payload = json.loads(msg.data)
        detections: List[dict] = payload.get("detected", [])
        detection = self._target_detection(detections)
        if detection is None:
            self._log_no_detection(detections)
            if self._target_color is not None:
                self._lost_frames += 1
                close_on_lost = (
                    self._depth_pick_ready()
                    and self._approach_steps > 0
                    and self._last_seen_pose
                )
                if (
                    self._lost_frames >= 2
                    and close_on_lost
                    and self._last_seen_pose
                ):
                    approach_pose = self._current_scan_pose.get("arm_joints", [])
                    grasp_pose = (
                        approach_pose
                        if len(approach_pose) == 7
                        else self._best_approach_pose or self._last_seen_pose
                    )
                    self.get_logger().warning(
                        f"Lost centered target {self._target_color} near table after "
                        f"{self._approach_steps} approach step(s), "
                        f"depth={self._depth_text()}; closing at current approach pose."
                    )
                    self._active = self._target_color
                    self._scan_ready = False
                    self._publish_grasp(
                        self._target_color,
                        self._last_seen_pixel,
                        grasp_pose,
                    )
                    return

                if self._lost_frames >= 3 and self._approach_steps > 0:
                    self.get_logger().warning(
                        f"Lost target {self._target_color} before stable grasp "
                        f"conditions (steps={self._approach_steps}, "
                        f"last_area={self._last_seen_area:.0f}); "
                        "backing out instead of closing on an edge grasp."
                    )
                    self._reset_target()
                    self._active = "scan"
                    self._scan_ready = False
                    self._publish_task({"action": "scan_start"})
                    return

                if self._lost_frames < 3:
                    self.get_logger().warning(
                        f"Temporarily lost target {self._target_color}; "
                        f"holding pose for another camera frame ({self._lost_frames}/3)."
                    )
                    return

                self.get_logger().warning(
                    f"Lost target {self._target_color}; backing out to table midpoint."
                )
                self._reset_target()
                self._active = "scan"
                self._scan_ready = False
                self._publish_task({"action": "scan_start"})
            return

        color = detection["color"]
        self._empty_scan_frames = 0
        self._lost_frames = 0
        self._publish_debug_target(detection)
        self._record_last_seen(detection)
        if self._target_color is None:
            self._target_color = color
            self._target_start_area = float(detection.get("area", 0.0))
            self._approach_steps = 0
            self.get_logger().info(
                f"Selected {color} target at area={self._target_start_area:.0f}."
            )

        self._advance_target(detection)

    def handle_status(self, msg: String) -> None:
        if msg.data.startswith("scan_ready"):
            self._active = None
            self._scan_ready = True
            self.get_logger().info("Camera pose ready; waiting for color detection.")
        elif msg.data.startswith("approach_ready"):
            self._active = None
            self._scan_ready = True
            color = msg.data.split(":", 1)[1] if ":" in msg.data else "unknown"
            self.get_logger().info(
                f"Guarded approach step ready for {color}; checking camera again."
            )
        elif msg.data.startswith("done:"):
            color = msg.data.split(":", 1)[1]
            self._completed.add(color)
            self._reset_target()
            self._active = None
            self._scan_ready = False
            if len(self._completed) >= len(self._priority):
                self.get_logger().info("All cubes placed; sorting task complete.")
                return
            self.get_logger().info(f"Placed {color}; returning to table midpoint.")
            self._publish_task({"action": "scan_start"})
            self._active = "scan"
        elif msg.data == "idle" and self._active in self._completed:
            self._active = None

    def _best_detection(self, detections: List[dict]) -> Optional[dict]:
        available = [
            item
            for item in detections
            if item.get("color") in self._priority
            and item.get("color") not in self._completed
        ]
        if not available:
            return None

        usable = [item for item in available if not self._is_edge_detection(item)]
        if not usable:
            usable = available

        visible_by_color = {item.get("color"): item for item in usable}
        for color in self._priority:
            if color in visible_by_color:
                return visible_by_color[color]
        return None

    def _target_detection(self, detections: List[dict]) -> Optional[dict]:
        if self._target_color is None:
            return self._best_detection(detections)

        for item in detections:
            if item.get("color") == self._target_color:
                if (
                    self._track_attempts >= self._max_track_attempts
                    and self._is_edge_detection(item)
                ):
                    self.get_logger().warning(
                        f"Dropping {self._target_color}: target stayed on camera "
                        f"edge for {self._track_attempts} tracking attempts; "
                        "returning to table midpoint."
                    )
                    self._reset_target()
                    self._active = "scan"
                    self._scan_ready = False
                    self._publish_task({"action": "scan_start"})
                    return None
                return item
        return None

    def _advance_target(self, detection: dict) -> None:
        color = detection["color"]
        pixel = self._pixel_payload(detection)
        centered = self._is_centered(detection)
        area = float(detection.get("area", 0.0))
        depth_ready = self._depth_pick_ready()

        self._scan_ready = False
        if not centered:
            self._update_tracking_progress(detection)
            self._active = "track"
            self._publish_task(
                {
                    "action": "track_color",
                    "color": color,
                    "pixel": pixel,
                    "arm_joints": self._current_scan_pose.get("arm_joints", []),
                    "reverse": self._reverse_tracking,
                }
            )
            self.get_logger().info(
                f"Tracking {color}: err=({pixel['error_x']:.0f},"
                f"{pixel['error_y']:.0f}), area={area:.0f}, "
                f"attempt={self._track_attempts}, reverse={self._reverse_tracking}."
            )
            return

        self._track_attempts = 0
        self._stale_track_attempts = 0
        self._last_error_magnitude = None
        self._reverse_tracking = True
        self._record_best_centered(area)
        if self._approach_steps > 0:
            self._record_best_approach(area)

        if depth_ready and self._approach_steps > 0:
            self._active = color
            grasp_pose = self._best_approach_pose or self._current_scan_pose.get("arm_joints", [])
            self._publish_grasp(color, pixel, grasp_pose)
            self.get_logger().info(
                f"{color} centered and depth-ready "
                f"(area={area:.0f}, depth={self._depth_text()}); closing gripper."
            )
            return

        if self._approach_steps >= self._max_approach_steps:
            self.get_logger().warning(
                f"{color} reached max guarded approach steps. "
                f"area={area:.0f}, best_area={self._best_approach_area:.0f}, "
                f"depth={self._depth_text()}; backing out instead of closing without depth."
            )
            self._reset_target()
            self._active = "scan"
            self._scan_ready = False
            self._publish_task({"action": "scan_start"})
            return

        if self._approach_steps == 0:
            self._target_start_area = area
            self.get_logger().info(
                f"{color} horizontally centered; using area={area:.0f} "
                "as guarded approach baseline."
            )

        self._approach_steps += 1
        self._last_approach_area = area
        self._active = "approach"
        self._publish_task(
            {
                "action": "approach_color",
                "color": color,
                "pixel": pixel,
                "arm_joints": self._current_scan_pose.get("arm_joints", []),
                "step": self._approach_steps,
            }
        )
        self.get_logger().info(
            f"{color} centered; slow perpendicular approach step "
            f"{self._approach_steps}/{self._max_approach_steps}, area={area:.0f}."
        )

    def _is_centered(self, detection: dict) -> bool:
        return abs(float(detection.get("error_x", 0.0))) <= self._center_tolerance_x_px

    def _depth_pick_ready(self) -> bool:
        if self._depth_feedback.get("valid", False):
            return bool(self._depth_feedback.get("near_pick", False))

        return self._approach_steps >= self._min_depth_fallback_approach_steps

    def _depth_text(self) -> str:
        if not self._depth_feedback.get("valid", False):
            if self._approach_steps >= self._min_depth_fallback_approach_steps:
                return "invalid-after-centered-approach"
            return "invalid"
        depth = float(self._depth_feedback.get("center_depth_m", 0.0))
        return f"{depth:.3f}m"

    def _is_edge_detection(self, detection: dict) -> bool:
        cx = float(detection.get("cx", 0.0))
        return cx <= self._edge_reject_margin_x_px or cx >= 1280.0 - self._edge_reject_margin_x_px

    def _record_best_centered(self, area: float) -> None:
        pose = self._current_scan_pose.get("arm_joints", [])
        if len(pose) == 7 and area >= self._best_centered_area:
            self._best_centered_area = area
            self._best_centered_pose = list(pose)

    def _record_last_seen(self, detection: dict) -> None:
        pose = self._current_scan_pose.get("arm_joints", [])
        area = float(detection.get("area", 0.0))
        if len(pose) == 7 and area >= self._last_seen_area:
            self._last_seen_area = area
            self._last_seen_pose = list(pose)
            self._last_seen_pixel = self._pixel_payload(detection)

    def _record_best_approach(self, area: float) -> None:
        pose = self._current_scan_pose.get("arm_joints", [])
        if len(pose) == 7 and area >= self._best_approach_area:
            self._best_approach_area = area
            self._best_approach_pose = list(pose)

    def _publish_grasp(self, color: str, pixel: Dict, arm_joints: List[float]) -> None:
        self._publish_task(
            {
                "action": "grasp_place",
                "color": color,
                "cube_name": self._cube_names[color],
                "pixel": pixel,
                "arm_joints": arm_joints,
            }
        )

    def _update_tracking_progress(self, detection: dict) -> None:
        error_magnitude = (
            abs(float(detection.get("error_x", 0.0)))
            + abs(float(detection.get("error_y", 0.0)))
        )
        self._track_attempts += 1
        if self._last_error_magnitude is None:
            self._last_error_magnitude = error_magnitude
            return

        if error_magnitude >= self._last_error_magnitude - 12.0:
            self._stale_track_attempts += 1
        else:
            self._stale_track_attempts = 0

        self._last_error_magnitude = error_magnitude
        if self._stale_track_attempts == 3:
            self._reverse_tracking = not self._reverse_tracking
            self._stale_track_attempts = 0
            self.get_logger().warning(
                "Camera centering error is not improving; reversing tracking direction."
            )

    def _reset_target(self) -> None:
        self._target_color = None
        self._target_start_area = 0.0
        self._best_centered_area = 0.0
        self._best_centered_pose = []
        self._last_approach_area = 0.0
        self._best_approach_area = 0.0
        self._best_approach_pose = []
        self._last_seen_area = 0.0
        self._last_seen_pose = []
        self._last_seen_pixel = {}
        self._approach_steps = 0
        self._track_attempts = 0
        self._stale_track_attempts = 0
        self._last_error_magnitude = None
        self._reverse_tracking = True
        self._lost_frames = 0
        self._empty_scan_frames = 0

    def _log_no_detection(self, detections: List[dict]) -> None:
        if len(self._completed) >= len(self._priority):
            return

        if self._target_color is None:
            self._empty_scan_frames += 1
            if self._empty_scan_frames >= 3:
                self._empty_scan_frames = 0
                self._active = "scan"
                self._scan_ready = False
                self._publish_task({"action": "scan_next"})
                self.get_logger().warning(
                    "No eligible cubes in this camera view; moving to next scan pose."
                )
                return

        now = self.get_clock().now()
        if (now - self._last_waiting_log).nanoseconds < 1_000_000_000:
            return

        self._last_waiting_log = now
        visible = [item.get("color", "unknown") for item in detections]
        self.get_logger().info(
            "Scan ready but no eligible object selected. "
            f"visible={visible}, completed={sorted(self._completed)}"
        )

    def _pixel_payload(self, detection: dict) -> Dict:
        return {
            "cx": detection["cx"],
            "cy": detection["cy"],
            "area": detection["area"],
            "centered": detection.get("centered", False),
            "error_x": detection.get("error_x", 0.0),
            "error_y": detection.get("error_y", 0.0),
        }

    def _publish_debug_target(self, detection: dict) -> None:
        payload = {
            "detection": self._pixel_payload(detection),
            "color": detection["color"],
            "scan_pose": self._current_scan_pose,
        }
        self.debug_pub_.publish(String(data=json.dumps(payload)))

    def _publish_task(self, task: Dict) -> None:
        self.publisher_.publish(String(data=json.dumps(task)))


def main() -> None:
    rclpy.init()
    node = DecisionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
