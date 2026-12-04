#!/usr/bin/env python3
"""Live USB webcam + vest YOLO detection overlay viewer with Korean banner."""

import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image as PilImage
from PIL import ImageDraw, ImageFont
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String


_FONT_CANDIDATES = (
    '/usr/share/fonts/truetype/nanum/NanumBarunGothicBold.ttf',
    '/usr/share/fonts/truetype/nanum/NanumSquareB.ttf',
    '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',
)


def _load_korean_font(size: int = 18) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for path in _FONT_CANDIDATES:
        if Path(path).exists():
            try:
                return ImageFont.truetype(path, size=size)
            except OSError:
                continue
    return ImageFont.load_default()


class VestOverlayViewer(Node):
    """Subscribes to /webcam/image_raw and /store/vision/vest_detected."""

    def __init__(self) -> None:
        super().__init__('vest_overlay_viewer')
        self.bridge = CvBridge()
        self._font = _load_korean_font(size=18)
        self._latest_frame = None
        self._vest_detected = False
        self._latest_dets: list[dict] = []

        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/webcam/image_raw', self.on_image, sensor_qos)
        self.create_subscription(String, '/store/vision/vest_detected', self.on_vest, 10)
        self.create_timer(1.0 / 30.0, self.on_render)
        self.get_logger().info('Vest viewer started. Press "q" in the window to quit.')

    def on_image(self, msg: Image) -> None:
        self._latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def on_vest(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                return
            self._vest_detected = bool(payload.get('detected', payload.get('vest_detected', False)))
            boxes = payload.get('boxes')
            if not isinstance(boxes, list):
                boxes = payload.get('detections', [])
            self._latest_dets = boxes if isinstance(boxes, list) else []
        except json.JSONDecodeError:
            pass

    def on_render(self) -> None:
        if self._latest_frame is None:
            return
        vis = self._latest_frame.copy()
        img_h, img_w = vis.shape[:2]

        for det in self._latest_dets:
            bbox = det.get('bbox_px', [0, 0, 0, 0])
            if len(bbox) < 4:
                continue
            x1, y1, x2, y2 = [int(v) for v in bbox[:4]]
            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 220, 0), 2)

        pil_img = PilImage.fromarray(cv2.cvtColor(vis, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil_img)

        banner = '직원 모드 (조끼 감지됨)' if self._vest_detected else '고객 모드 (조끼 미감지)'
        banner_bg = (0, 180, 0) if self._vest_detected else (60, 60, 60)
        btb = draw.textbbox((0, 0), banner, font=self._font)
        draw.rectangle((10, 10, 24 + btb[2] - btb[0], 20 + btb[3] - btb[1]), fill=banner_bg)
        draw.text((17, 14 - btb[1]), banner, font=self._font, fill=(255, 255, 255))

        for det in self._latest_dets:
            bbox = det.get('bbox_px', [0, 0, 0, 0])
            if len(bbox) < 4:
                continue
            x1, y1, _, _ = [int(v) for v in bbox[:4]]
            conf = float(det.get('conf', 0.0))
            label = f'직원 조끼 {conf * 100:.0f}%'
            tb = draw.textbbox((0, 0), label, font=self._font)
            tw, th = tb[2] - tb[0], tb[3] - tb[1]
            rx = max(0, min(x1, img_w - tw - 10))
            ry = max(0, min(y1 - th - 10, img_h - th - 8))
            draw.rectangle((rx, ry, rx + tw + 10, ry + th + 8), fill=(0, 220, 0))
            draw.text((rx + 5, ry + 3 - tb[1]), label, font=self._font, fill=(0, 0, 0))

        vis = cv2.cvtColor(np.asarray(pil_img), cv2.COLOR_RGB2BGR)
        cv2.imshow('Webcam + Vest Detection', vis)
        if (cv2.waitKey(1) & 0xFF) == ord('q'):
            raise KeyboardInterrupt


def main() -> None:
    rclpy.init()
    node = VestOverlayViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
