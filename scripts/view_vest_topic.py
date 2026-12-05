#!/usr/bin/env python3
"""Real-time viewer for /webcam/image_raw + /store/vision/vest_detected topics."""

import json

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String


def _parse_vest_msg(raw: str) -> tuple[bool, float, list[dict]]:
    """Support both current (detected/confidence/boxes) and legacy (vest_detected/max_conf/detections) schemas."""
    try:
        res = json.loads(raw)
    except (json.JSONDecodeError, TypeError):
        return False, 0.0, []
    if not isinstance(res, dict):
        return False, 0.0, []
    detected = bool(res.get('detected', res.get('vest_detected', False)))
    conf = float(res.get('confidence', res.get('max_conf', 0.0)) or 0.0)
    boxes = res.get('boxes')
    if not isinstance(boxes, list):
        boxes = res.get('detections')
    return detected, conf, boxes if isinstance(boxes, list) else []


class VestTopicViewer(Node):
    """Subscribes to webcam frames and vest detections and renders an OpenCV window."""

    def __init__(self) -> None:
        super().__init__('vest_topic_viewer')
        self.bridge = CvBridge()
        self.latest_frame = None
        self.latest_result: tuple[bool, float, list[dict]] = (False, 0.0, [])

        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/webcam/image_raw', self._on_image, sensor_qos)
        self.create_subscription(String, '/store/vision/vest_detected', self._on_vest, 10)

    def _on_image(self, msg: Image) -> None:
        self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def _on_vest(self, msg: String) -> None:
        self.latest_result = _parse_vest_msg(msg.data)


def main() -> None:
    rclpy.init()
    node = VestTopicViewer()
    win_name = 'Vest Topic Viewer (/store/vision/vest_detected)'
    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.latest_frame is None:
                continue

            frame = node.latest_frame.copy()
            detected, max_conf, boxes = node.latest_result

            for det in boxes:
                bbox = det.get('bbox_px', [0, 0, 0, 0])
                if len(bbox) < 4:
                    continue
                x1, y1, x2, y2 = (int(v) for v in bbox[:4])
                conf = float(det.get('conf', 0.0))
                cls_name = str(det.get('class_name', 'vest'))
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 220, 0), 2)
                cv2.putText(
                    frame,
                    f'{cls_name} {conf:.2f}',
                    (x1, max(20, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (0, 220, 0),
                    2,
                )

            status_text = (
                f'VEST DETECTED (conf={max_conf:.2f})'
                if detected
                else f'NO VEST (conf={max_conf:.2f})'
            )
            status_color = (0, 220, 0) if detected else (0, 0, 255)
            cv2.putText(
                frame,
                status_text,
                (12, 32),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                status_color,
                2,
            )

            cv2.imshow(win_name, frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
