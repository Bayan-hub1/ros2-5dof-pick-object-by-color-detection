import json
from typing import List

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class ColorDetector(Node):
    def __init__(self) -> None:
        super().__init__("color_detector")
        self.bridge = CvBridge()
        self.publisher_ = self.create_publisher(String, "/vision/detections", 10)
        self.image_pub_ = self.create_publisher(
            Image, "/vision/processed", qos_profile_sensor_data
        )
        self.image_raw_pub_ = self.create_publisher(
            Image, "/vision/processed/image_raw", qos_profile_sensor_data
        )
        self.subscription = self.create_subscription(
            Image,
            "/camera/sorting_camera/image_raw",
            self.handle_image,
            qos_profile_sensor_data,
        )
        self.area_threshold = 700
        self.max_object_area = 50000
        self.table_area_threshold = 8000
        self.center_tolerance_px = 55.0
        self._frame_count = 0
        self._last_detection_log = self.get_clock().now()
        self.get_logger().info(
            "Color detector listening to /camera/sorting_camera/image_raw."
        )

    def handle_image(self, msg: Image) -> None:
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        detections = []
        table = self._detect_table(hsv, frame)
        height, width = frame.shape[:2]
        frame_center = {"cx": width / 2.0, "cy": height / 2.0}

        color_ranges = {
            "red": [((0, 120, 90), (10, 255, 255)), ((170, 120, 90), (180, 255, 255))],
            "green": [((40, 70, 60), (90, 255, 255))],
            "blue": [((95, 80, 60), (130, 255, 255))],
        }
        draw_colors = {
            "red": (0, 0, 255),
            "green": (0, 200, 0),
            "blue": (255, 80, 0),
        }

        for color, ranges in color_ranges.items():
            mask = None
            for lower, upper in ranges:
                partial = cv2.inRange(hsv, lower, upper)
                mask = partial if mask is None else cv2.bitwise_or(mask, partial)

            mask = cv2.morphologyEx(
                mask,
                cv2.MORPH_OPEN,
                cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5)),
            )
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            candidate = None
            for contour in sorted(contours, key=cv2.contourArea, reverse=True):
                area = cv2.contourArea(contour)
                if area < self.area_threshold:
                    break
                if area > self.max_object_area:
                    continue

                x, y, w, h = cv2.boundingRect(contour)
                cx = x + w / 2.0
                cy = y + h / 2.0
                candidate = (x, y, w, h, cx, cy, area)
                break

            if candidate is None:
                continue

            x, y, w, h, cx, cy, area = candidate
            error_x = cx - frame_center["cx"]
            error_y = cy - frame_center["cy"]
            centered = (
                abs(error_x) <= self.center_tolerance_px
                and abs(error_y) <= self.center_tolerance_px
            )
            detections.append(
                {
                    "color": color,
                    "cx": cx,
                    "cy": cy,
                    "area": area,
                    "bbox": [x, y, w, h],
                    "centered": centered,
                    "error_x": error_x,
                    "error_y": error_y,
                    "on_table": self._point_on_table(cx, cy, table),
                }
            )
            cv2.rectangle(frame, (x, y), (x + w, y + h), draw_colors[color], 2)
            cv2.circle(frame, (int(cx), int(cy)), 5, draw_colors[color], -1)
            cv2.putText(
                frame,
                color.upper(),
                (x, max(20, y - 8)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                draw_colors[color],
                2,
                cv2.LINE_AA,
            )

        detections.sort(key=lambda item: item["cx"])
        self._log_detection_summary(detections, table)
        cv2.drawMarker(
            frame,
            (int(frame_center["cx"]), int(frame_center["cy"])),
            (255, 255, 255),
            cv2.MARKER_CROSS,
            28,
            2,
        )
        self.publisher_.publish(
            String(
                data=json.dumps(
                    {
                        "detected": detections,
                        "table": table,
                        "frame_center": frame_center,
                        "center_tolerance_px": self.center_tolerance_px,
                    }
                )
            )
        )
        processed_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        processed_msg.header = msg.header
        self.image_pub_.publish(processed_msg)
        self.image_raw_pub_.publish(processed_msg)

    def _log_detection_summary(self, detections: List[dict], table: dict) -> None:
        self._frame_count += 1
        now = self.get_clock().now()
        if (now - self._last_detection_log).nanoseconds < 1_000_000_000:
            return

        self._last_detection_log = now
        if detections:
            summary = ", ".join(
                f"{item['color']}(area={item['area']:.0f}, "
                f"cx={item['cx']:.0f}, cy={item['cy']:.0f}, "
                f"err=({item['error_x']:.0f},{item['error_y']:.0f}))"
                for item in detections
            )
        else:
            summary = "none"
        self.get_logger().info(
            f"Color detections: {summary}; table_visible={table.get('visible', False)}"
        )

    def _detect_table(self, hsv, frame):
        height, width = frame.shape[:2]
        mask = cv2.inRange(hsv, (8, 25, 70), (35, 180, 255))
        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_CLOSE,
            cv2.getStructuringElement(cv2.MORPH_RECT, (9, 9)),
        )
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return {
                "visible": False,
                "edge_reached": True,
                "area": 0.0,
                "bottom": 0.0,
            }

        contour = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(contour)
        if area < self.table_area_threshold:
            return {
                "visible": False,
                "edge_reached": True,
                "area": area,
                "bottom": 0.0,
            }

        x, y, w, h = cv2.boundingRect(contour)
        margin = 18
        left_edge = x <= margin
        right_edge = (x + w) >= (width - margin)
        top_edge = y <= margin
        bottom_edge = (y + h) >= (height - margin)
        bottom = (y + h) / float(height)
        # In the top-down camera view, losing table coverage near the lower image
        # boundary means the scan has reached the far table edge.
        edge_reached = not bottom_edge or bottom < 0.72
        cv2.rectangle(frame, (x, y), (x + w, y + h), (80, 180, 255), 2)
        cv2.putText(
            frame,
            "TABLE",
            (x, max(20, y - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (80, 180, 255),
            2,
            cv2.LINE_AA,
        )
        return {
            "visible": True,
            "edge_reached": edge_reached,
            "area": area,
            "bottom": bottom,
            "bbox": [x, y, w, h],
            "edges": {
                "left": left_edge,
                "right": right_edge,
                "top": top_edge,
                "bottom": bottom_edge,
            },
        }

    def _point_on_table(self, cx: float, cy: float, table: dict) -> bool:
        if not table.get("visible", False):
            return False

        x, y, w, h = table.get("bbox", [0, 0, 0, 0])
        margin = 12
        return (x + margin) <= cx <= (x + w - margin) and (
            y + margin
        ) <= cy <= (y + h - margin)


def main() -> None:
    rclpy.init()
    node = ColorDetector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
