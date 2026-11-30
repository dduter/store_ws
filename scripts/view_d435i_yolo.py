#!/usr/bin/env python3
"""Live D435i + YOLO + Stage 2 VLM inspection overlay viewer (Korean labels, non-overlapping)."""

import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image as PilImage
from PIL import ImageDraw, ImageFont
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


_CLASS_DISPLAY_KO = {
    'drink_front': '토마토주스',
    'pepero_almond_front': '빼빼로',
    'postick_front': '포스틱',
    'product_back': '뒷면',
}

_STATUS_DISPLAY_KO = {
    'Normal': '정상',
    'Expired': '만료',
    'MarkerContaminated': '오염',
    'Unreadable': '판독불가',
    'Unjudgeable': '판정불가',
    'NeedsReorientation': '뒷면',
}

_STATUS_COLORS_BGR = {
    'Normal': (0, 220, 0),
    'Expired': (0, 120, 255),
    'MarkerContaminated': (0, 0, 255),
    'Unreadable': (220, 0, 200),
    'Unjudgeable': (180, 0, 180),
    'NeedsReorientation': (0, 200, 255),
}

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


def _bbox_iou(box_a: list[int], box_b: list[int]) -> float:
    ax1, ay1, ax2, ay2 = box_a[:4]
    bx1, by1, bx2, by2 = box_b[:4]
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0, ix2 - ix1), max(0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    area_a = max(0, ax2 - ax1) * max(0, ay2 - ay1)
    area_b = max(0, bx2 - bx1) * max(0, by2 - by1)
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


def _rects_overlap(a: tuple[int, int, int, int], b: tuple[int, int, int, int]) -> bool:
    return not (a[2] <= b[0] or a[0] >= b[2] or a[3] <= b[1] or a[1] >= b[3])


def _find_non_overlapping_rect(
    x1: int,
    y1: int,
    x2: int,
    y2: int,
    rw: int,
    rh: int,
    img_w: int,
    img_h: int,
    placed: list[tuple[int, int, int, int]],
) -> tuple[int, int, int, int]:
    """Choose a label rectangle near (x1, y1, x2, y2) that avoids existing labels."""
    cx = max(0, min(x1, img_w - rw))
    candidates_y = [
        y1 - rh - 2,
        y1 + 4,
        y2 + 2,
        y2 - rh - 4,
    ]
    # Expand search with vertical offsets if all primary slots collide.
    for step in range(1, 5):
        candidates_y.append(y1 - (rh + 4) * (step + 1))
        candidates_y.append(y1 + 4 + (rh + 4) * step)

    for cy in candidates_y:
        cy_clamped = max(0, min(cy, img_h - rh))
        rect = (cx, cy_clamped, cx + rw, cy_clamped + rh)
        if not any(_rects_overlap(rect, other) for other in placed):
            return rect

    cy_fallback = max(0, min(y1 - rh - 2, img_h - rh))
    return (cx, cy_fallback, cx + rw, cy_fallback + rh)


class YoloOverlayViewer(Node):
    """Renders live YOLO boxes and overlays Stage 2 VLM status/date in Korean."""

    def __init__(self) -> None:
        super().__init__('yolo_overlay_viewer')
        self.bridge = CvBridge()
        self._font = _load_korean_font(size=18)
        self._latest_dets: list[dict] = []
        self._latest_vlm: list[dict] = []
        self._latest_frame = None

        self.create_subscription(String, '/store/yolo_detections', self.on_dets, 10)
        self.create_subscription(String, '/store/vlm_inspection_debug', self.on_vlm, 10)
        self.create_subscription(Image, '/camera/color/image_raw', self.on_image, 10)
        self.create_timer(1.0 / 30.0, self.on_render)
        self.get_logger().info('Viewer started. Keys: [c]=clear VLM overlay, [q]=quit.')

    def on_dets(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            self._latest_dets = payload.get('detections', [])
        except json.JSONDecodeError:
            pass

    def on_vlm(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            self._latest_vlm = payload.get('products', [])
        except json.JSONDecodeError:
            pass

    def on_image(self, msg: Image) -> None:
        self._latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def _match_vlm(self, bbox: list[int], cls_name: str) -> dict | None:
        best_item = None
        best_iou = 0.35
        for item in self._latest_vlm:
            v_bbox = item.get('bbox_px', [])
            if len(v_bbox) < 4:
                continue
            if item.get('yolo_class') and item.get('yolo_class') != cls_name:
                continue
            iou = _bbox_iou(bbox, v_bbox)
            if iou > best_iou:
                best_iou = iou
                best_item = item
        return best_item

    def on_render(self) -> None:
        if self._latest_frame is None:
            return
        vis = self._latest_frame.copy()
        img_h, img_w = vis.shape[:2]

        draw_items: list[tuple[tuple[int, int, int, int], tuple[int, int, int], str]] = []
        for det in self._latest_dets:
            bbox = det.get('bbox_px', [0, 0, 0, 0])
            if len(bbox) < 4:
                continue
            x1, y1, x2, y2 = [int(v) for v in bbox[:4]]
            cls_name = str(det.get('class_name', 'unknown'))
            display_name = _CLASS_DISPLAY_KO.get(cls_name, cls_name)
            is_back = bool(det.get('is_backside', False))
            conf = float(det.get('conf', 0.0))
            yaw = float(det.get('yaw_deg', 0.0))

            vlm = None if is_back else self._match_vlm(bbox, cls_name)
            if vlm is not None:
                status = str(vlm.get('status', 'Normal'))
                status_ko = _STATUS_DISPLAY_KO.get(status, status)
                exp_raw = str(vlm.get('expiration_raw', '')).strip()
                color_bgr = _STATUS_COLORS_BGR.get(status, (0, 220, 0))
                tag = status_ko if status == 'MarkerContaminated' or not exp_raw else f'{status_ko} {exp_raw}'.strip()
                label = f'{display_name} [{tag}] {conf * 100:.0f}%'
            else:
                color_bgr = (0, 200, 255) if is_back else (0, 220, 0)
                if is_back:
                    label = f'{display_name} {conf * 100:.0f}%'
                else:
                    label = f'{display_name} [앞면] {conf * 100:.0f}%'

            cv2.rectangle(vis, (x1, y1), (x2, y2), color_bgr, 2)
            draw_items.append(((x1, y1, x2, y2), color_bgr, label))

        # Render Korean labels with Pillow without overlaps.
        pil_img = PilImage.fromarray(cv2.cvtColor(vis, cv2.COLOR_BGR2RGB))
        draw = ImageDraw.Draw(pil_img)
        placed_rects: list[tuple[int, int, int, int]] = []
        for (x1, y1, x2, y2), color_bgr, label in draw_items:
            tb = draw.textbbox((0, 0), label, font=self._font)
            tw = tb[2] - tb[0]
            th = tb[3] - tb[1]
            rw, rh = tw + 10, th + 8
            rect = _find_non_overlapping_rect(x1, y1, x2, y2, rw, rh, img_w, img_h, placed_rects)
            placed_rects.append(rect)

            color_rgb = (color_bgr[2], color_bgr[1], color_bgr[0])
            text_rgb = (255, 255, 255) if color_bgr == (0, 0, 255) else (0, 0, 0)
            draw.rectangle(rect, fill=color_rgb)
            draw.text((rect[0] + 5, rect[1] + 3 - tb[1]), label, font=self._font, fill=text_rgb)

        vis = cv2.cvtColor(np.asarray(pil_img), cv2.COLOR_RGB2BGR)
        cv2.imshow('D435i + YOLO Detections', vis)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('c'):
            self._latest_vlm = []
        elif key == ord('q'):
            raise KeyboardInterrupt


def main() -> None:
    rclpy.init()
    node = YoloOverlayViewer()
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
