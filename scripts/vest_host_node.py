#!/usr/bin/env python3
"""Host-side ROS 2 vest detector fallback (runs vest.pt without Docker).

Subscribes to /webcam/image_raw and publishes /store/vision/vest_detected with
the exact same JSON schema as docker/vision_ws/store_yolo_docker/yolo_docker_node.py.
Use this when Docker GPU/CPU or CycloneDDS container networking is unavailable on a PC.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import rclpy
import torch
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO

WS_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_WEIGHTS = str(WS_ROOT / 'config' / 'weights' / 'vest.pt')


class VestHostNode(Node):
    """Run vest.pt inference directly on the host and publish /store/vision/vest_detected."""

    def __init__(self) -> None:
        super().__init__('vest_host_node')
        self.declare_parameter('vest_weights_path', DEFAULT_WEIGHTS)
        self.declare_parameter('vest_conf_threshold', 0.70)
        self.declare_parameter('device', 'auto')

        weights_path = str(self.get_parameter('vest_weights_path').value)
        self._conf_threshold = float(self.get_parameter('vest_conf_threshold').value)
        device_param = str(self.get_parameter('device').value).strip().lower()
        if not device_param or device_param == 'auto':
            self._device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
        else:
            self._device = device_param

        if not Path(weights_path).is_file():
            raise FileNotFoundError(f'조끼 가중치 파일을 찾을 수 없습니다: {weights_path}')

        self._bridge = CvBridge()
        self._model = YOLO(weights_path)
        self._model.predict(np.zeros((640, 640, 3), dtype=np.uint8), device=self._device, verbose=False)
        self.get_logger().info(
            f'조끼 YOLO 모델 로드 완료: path={weights_path}, device={self._device}, '
            f'conf={self._conf_threshold:.2f}, names={self._model.names}'
        )

        self._vest_pub = self.create_publisher(String, '/store/vision/vest_detected', 10)
        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/webcam/image_raw', self.on_webcam_image, sensor_qos)

    def on_webcam_image(self, msg: Image) -> None:
        try:
            frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            results = self._model.predict(
                frame, conf=self._conf_threshold, device=self._device, verbose=False
            )
            if not results:
                return
            result = results[0]
        except Exception as exc:
            self.get_logger().warning(f'웹캠 조끼 추론 실패: {exc}')
            return

        boxes = []
        confidence = 0.0
        if result.boxes is not None:
            for box in result.boxes:
                conf = float(box.conf[0].item())
                cls_id = int(box.cls[0].item())
                cls_name = str(self._model.names.get(cls_id, cls_id))
                if conf > confidence:
                    confidence = conf
                if conf >= self._conf_threshold:
                    x1, y1, x2, y2 = [int(round(v)) for v in box.xyxy[0].tolist()]
                    boxes.append({'class_name': cls_name, 'conf': conf, 'bbox_px': [x1, y1, x2, y2]})

        payload = {
            'detected': confidence > 0.0 and confidence >= self._conf_threshold,
            'confidence': float(confidence),
            'source': 'vision',
            'boxes': boxes,
        }
        self._vest_pub.publish(String(data=json.dumps(payload)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VestHostNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
