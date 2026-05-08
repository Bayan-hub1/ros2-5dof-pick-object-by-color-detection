import json

from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class DepthMonitor(Node):
    def __init__(self) -> None:
        super().__init__("depth_monitor")
        self.bridge = CvBridge()
        self.publisher_ = self.create_publisher(String, "/vision/depth_feedback", 10)
        self.create_subscription(
            Image,
            "/camera/depth/wrist_depth_camera/depth/image_raw",
            self.handle_depth,
            qos_profile_sensor_data,
        )
        self.window_radius_px = 80
        self.near_pick_depth_m = 0.12
        self._last_log = self.get_clock().now()
        self.get_logger().info(
            "Depth monitor listening to /camera/depth/wrist_depth_camera/depth/image_raw."
        )

    def handle_depth(self, msg: Image) -> None:
        depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        depth = np.asarray(depth)
        if depth.ndim == 3:
            depth = depth[:, :, 0]

        depth_m = depth.astype(np.float32)
        if msg.encoding in ("16UC1", "mono16"):
            depth_m *= 0.001

        height, width = depth_m.shape[:2]
        cx = width // 2
        cy = height // 2
        r = self.window_radius_px
        roi = depth_m[
            max(0, cy - r):min(height, cy + r),
            max(0, cx - r):min(width, cx + r),
        ]
        valid = roi[np.isfinite(roi) & (roi > 0.0)]
        payload = {
            "valid": bool(valid.size),
            "frame_id": msg.header.frame_id,
            "center_px": {"x": cx, "y": cy},
            "sample_count": int(valid.size),
            "near_pick": False,
        }
        if valid.size:
            center_depth = float(np.median(valid))
            min_depth = float(np.min(valid))
            near_pick = (
                center_depth <= self.near_pick_depth_m
                or min_depth <= self.near_pick_depth_m
            )
            payload.update(
                {
                    "center_depth_m": center_depth,
                    "min_depth_m": min_depth,
                    "near_pick": near_pick,
                }
            )

        self.publisher_.publish(String(data=json.dumps(payload)))
        self._log_feedback(payload)

    def _log_feedback(self, payload: dict) -> None:
        now = self.get_clock().now()
        if (now - self._last_log).nanoseconds < 1_000_000_000:
            return

        self._last_log = now
        if not payload["valid"]:
            self.get_logger().info("Depth feedback: no valid center depth.")
            return

        self.get_logger().info(
            f"Depth feedback: center={payload['center_depth_m']:.3f}m, "
            f"min={payload['min_depth_m']:.3f}m, near_pick={payload['near_pick']}."
        )


def main() -> None:
    rclpy.init()
    node = DepthMonitor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
