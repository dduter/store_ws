#!/usr/bin/env python3
"""Capture 3 upright back-side reference images from RealSense + YOLO BBox."""

from __future__ import annotations

import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

REF_ROOT = Path("/home/ms-04/store_ws/config/ref_images")


class RefCaptureNode(Node):
    def __init__(self) -> None:
        super().__init__("ref_back_capture")
        self.color_bgr: np.ndarray | None = None
        self.detections: list[dict] = []
        self.create_subscription(Image, "/camera/color/image_raw", self._on_img, 5)
        self.create_subscription(String, "/store/yolo_detections", self._on_det, 5)

    def _on_img(self, msg: Image) -> None:
        if msg.encoding not in ("rgb8", "bgr8"):
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        self.color_bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else arr.copy()

    def _on_det(self, msg: String) -> None:
        try:
            dets = json.loads(msg.data).get("detections", [])
            if isinstance(dets, list):
                self.detections = dets
        except Exception:
            pass


def main() -> int:
    target = sys.argv[1] if len(sys.argv) > 1 else "postick_back"
    if target not in ("postick_back", "pepero_almond_back", "product_back"):
        print("Usage: python3 scripts/capture_ref_back.py [postick_back|pepero_almond_back]")
        return 1

    out_dir = REF_ROOT / target
    out_dir.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = RefCaptureNode()
    win = f"Capture {target} (SPACE/c: save 1/3, r: rotate 90deg, q: quit)"
    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    saved = 0
    rot_steps = 0

    try:
        while rclpy.ok() and saved < 3:
            rclpy.spin_once(node, timeout_sec=0.02)
            img = node.color_bgr
            if img is None:
                time.sleep(0.02)
                continue

            vis = cv2.resize(img, (640, 480))
            sx, sy = 640.0 / img.shape[1], 480.0 / img.shape[0]
            best_bbox = None
            for d in node.detections:
                b = d.get("bbox_px") or d.get("bbox")
                if isinstance(b, (list, tuple)) and len(b) >= 4:
                    best_bbox = [int(b[0]), int(b[1]), int(b[2]), int(b[3])]
                    x1, y1, x2, y2 = int(b[0] * sx), int(b[1] * sy), int(b[2] * sx), int(b[3] * sy)
                    cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    break

            cv2.putText(vis, f"{target}: {saved}/3 | rot={rot_steps*90}deg (TOP=UP)", (12, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 255), 2, cv2.LINE_AA)
            cv2.imshow(win, vis)
            key = cv2.waitKey(20) & 0xFF
            if key in (ord("q"), 27):
                break
            elif key == ord("r"):
                rot_steps = (rot_steps + 1) % 4
            elif key in (ord(" "), ord("c")):
                if best_bbox is not None:
                    x1, y1, x2, y2 = best_bbox
                    crop = img[max(0, y1):min(img.shape[0], y2), max(0, x1):min(img.shape[1], x2)]
                else:
                    h, w = img.shape[:2]
                    crop = img[h // 4: 3 * h // 4, w // 4: 3 * w // 4]
                for _ in range(rot_steps):
                    crop = cv2.rotate(crop, cv2.ROTATE_90_CLOCKWISE)
                out_path = out_dir / f"ref_{saved}.png"
                cv2.imwrite(str(out_path), crop)
                print(f"[Saved] {out_path} ({crop.shape[1]}x{crop.shape[0]})")
                saved += 1
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
