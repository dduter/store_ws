import json
from pathlib import Path

import cv2
import numpy as np
import rclpy
import torch
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from ultralytics import YOLO


class YoloDockerNode(Node):
    """한 프로세스에서 상품과 조끼를 검출한다."""

    def __init__(self) -> None:
        super().__init__('yolo_docker_node')
        self.declare_parameter('weights_path', '/config/weights/products_yolov8n.pt')
        self.declare_parameter('conf_threshold', 0.40)
        self.declare_parameter('vest_weights_path', '/config/weights/vest.pt')
        self.declare_parameter('vest_conf_threshold', 0.70)
        self._d435i_vest_estop_enabled = self.declare_parameter('d435i_vest_estop_enabled', False).value
        self._d435i_vest_conf_threshold = self.declare_parameter('d435i_vest_conf_threshold', 0.85).value
        self._d435i_vest_min_frames = int(self.declare_parameter('d435i_vest_min_frames', 3).value)
        self._d435i_vest_hit_streak = 0

        weights_path = self.get_parameter('weights_path').get_parameter_value().string_value
        self.conf_threshold = (
            self.get_parameter('conf_threshold').get_parameter_value().double_value
        )

        self.bridge = CvBridge()
        self.device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
        self._vest_conf_threshold = self.get_parameter('vest_conf_threshold').value
        self.model = self._load_model(weights_path, '상품')
        vest_weights_path = self.get_parameter('vest_weights_path').value
        self.vest_model = self._load_model(vest_weights_path, '조끼', optional=True)

        self.estop_pub = self.create_publisher(Bool, '/store/emergency_stop', 10)
        self.det_pub = self.create_publisher(String, '/store/yolo_detections', 10)
        self.vest_pub = self.create_publisher(String, '/store/vision/vest_detected', 10)
        self.health_pub = self.create_publisher(String, '/store/node_health_raw', 10)

        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/camera/color/image_raw', self.on_color_image, sensor_qos)
        self.create_subscription(Image, '/webcam/image_raw', self.on_webcam_image, sensor_qos)
        self.create_timer(1.0, self.publish_heartbeat)

    def _load_model(self, path: str, label: str, *, optional: bool = False) -> YOLO | None:
        logger = self.get_logger()
        if not Path(path).is_file():
            log = logger.info if optional else logger.error
            log(f'{label} YOLO 가중치 파일을 찾지 못했습니다 ({path}).')
            return None
        try:
            model = YOLO(path)
            model.predict(np.zeros((640, 640, 3), dtype=np.uint8), device=self.device, verbose=False)
        except Exception as exc:
            logger.error(f'{label} YOLO 모델 로딩 실패 ({path}). {exc}')
            return None
        logger.info(f'{label} YOLO 모델을 로드했습니다 ({path}, {self.device}, {model.names}).')
        return model

    @staticmethod
    def _estimate_yaw_deg(crop_bgr: np.ndarray) -> float:
        """물체의 짧은 축을 파지하는 그리퍼 회전각을 (-90, 90] 범위로 추정한다."""
        if crop_bgr.size == 0:
            return 0.0
        gray = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 50, 150)
        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return 0.0
        largest = max(contours, key=cv2.contourArea)
        if cv2.contourArea(largest) < 100:
            return 0.0
        (_, _), (rw, rh), angle = cv2.minAreaRect(largest)
        # 경계 사각형의 짧은 변을 가로지르도록 그리퍼 방향(rz=0°: 짧은 변이 X축, 긴 변이 Y축)을 맞춘다.
        if rw > rh:
            angle += 90.0
        while angle > 90.0:
            angle -= 180.0
        while angle <= -90.0:
            angle += 180.0
        return round(float(angle), 2)

    def _has_workspace_vest(self, model, result) -> bool:
        if result.boxes is None:
            return False
        frame_shape = getattr(result, 'orig_shape', None)
        h = int(frame_shape[0]) if frame_shape is not None and len(frame_shape) >= 2 else 0
        w = int(frame_shape[1]) if frame_shape is not None and len(frame_shape) >= 2 else 0
        for box in result.boxes:
            name = str(model.names.get(int(box.cls[0].item()), '')).strip().lower()
            conf = float(box.conf[0].item())
            if name not in ('vest', 'fluorescent_vest') or conf < self._d435i_vest_conf_threshold:
                continue
            if h >= 240 and w >= 240 and getattr(box, 'xyxy', None) is not None:
                x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].tolist()]
                area_ratio = max(0.0, (x2 - x1) * (y2 - y1)) / float(w * h)
                # 그리퍼 노란 패드(화면 하단 끝) 또는 작은 노란 배경 조각 오탐 제외
                if y1 >= 0.82 * h or area_ratio < 0.025:
                    continue
            return True
        return False

    def on_color_image(self, msg: Image) -> None:
        enabled = self._d435i_vest_estop_enabled
        if self.model is None and (not enabled or self.vest_model is None):
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().warning(f'D435i 이미지 변환 실패: {exc}')
            return
        res = None
        vest_detected = False
        try:
            if self.model is not None:
                threshold = min(self.conf_threshold, self._d435i_vest_conf_threshold) if enabled else self.conf_threshold
                results = self.model.predict(frame, conf=threshold, device=self.device, verbose=False)
                if results:
                    res = results[0]
                    vest_detected = enabled and self._has_workspace_vest(self.model, res)
            if enabled and not vest_detected and self.vest_model is not None:
                vest_results = self.vest_model.predict(
                    frame, conf=self._d435i_vest_conf_threshold, device=self.device, verbose=False,
                )
                if vest_results:
                    vest_detected = self._has_workspace_vest(self.vest_model, vest_results[0])
        except Exception as exc:
            self.get_logger().warning(f'D435i YOLO 추론 실패: {exc}')
            return
        min_frames = int(getattr(self, '_d435i_vest_min_frames', 1))
        if vest_detected:
            streak = int(getattr(self, '_d435i_vest_hit_streak', 0)) + 1
            self._d435i_vest_hit_streak = streak
            if streak >= min_frames:
                self.estop_pub.publish(Bool(data=True))
                self.get_logger().warning(
                    f'D435i 작업공간에서 조끼를 연속 {streak}프레임 감지해 비상 정지를 요청합니다.'
                )
        else:
            self._d435i_vest_hit_streak = 0
        if res is None:
            return
        h, w = frame.shape[:2]

        detections = []
        if res.boxes is not None:
            for box in res.boxes:
                cls_id = int(box.cls[0].item())
                cls_name = str(self.model.names.get(cls_id, cls_id))
                conf = float(box.conf[0].item())
                if conf < self.conf_threshold:
                    continue
                x1, y1, x2, y2 = [int(round(v)) for v in box.xyxy[0].tolist()]
                x1_c, y1_c = max(0, x1), max(0, y1)
                x2_c, y2_c = min(w, x2), min(h, y2)
                yaw_deg = self._estimate_yaw_deg(frame[y1_c:y2_c, x1_c:x2_c])
                detections.append(
                    {
                        'class_name': cls_name,
                        'is_backside': cls_name == 'product_back',
                        'conf': conf,
                        'bbox_px': [x1, y1, x2, y2],
                        'yaw_deg': yaw_deg,
                    }
                )

        payload = {
            'stamp_sec': int(msg.header.stamp.sec),
            'stamp_nanosec': int(msg.header.stamp.nanosec),
            'detections': detections,
        }
        self.det_pub.publish(String(data=json.dumps(payload)))

    def on_webcam_image(self, msg: Image) -> None:
        if self.vest_model is None:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            results = self.vest_model.predict(
                frame, conf=self._vest_conf_threshold, device=self.device, verbose=False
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
                cls_name = str(self.vest_model.names.get(cls_id, cls_id))
                if conf > confidence:
                    confidence = conf
                if conf >= self._vest_conf_threshold:
                    x1, y1, x2, y2 = [int(round(v)) for v in box.xyxy[0].tolist()]
                    boxes.append({'class_name': cls_name, 'conf': conf, 'bbox_px': [x1, y1, x2, y2]})
        payload = {
            'detected': confidence > 0.0 and confidence >= self._vest_conf_threshold,
            'confidence': float(confidence),
            'source': 'vision',
            'boxes': boxes,
        }
        self.vest_pub.publish(String(data=json.dumps(payload)))

    def publish_heartbeat(self) -> None:
        models = ', '.join(
            label for label, model in (('products', self.model), ('vest', self.vest_model))
            if model is not None
        )
        payload = {
            'node_name': 'yolo_docker_node',
            'alive': True,
            'state': 'OK' if self.model is not None else 'ERROR',
            'message': f'로드된 모델: {models or "없음"}, 장치: {self.device}',
        }
        self.health_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = YoloDockerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
