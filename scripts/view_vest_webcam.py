#!/usr/bin/env python3
"""Live USB webcam + vest.pt YOLOv8 standalone detection viewer (no ROS/Docker required)."""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import cv2
import torch
from ultralytics import YOLO

WS_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MODEL = str(WS_ROOT / "config" / "weights" / "vest.pt")


def _resolve_camera_source(raw: str) -> int | str:
    """Resolve explicit camera index/path or auto-pick the first non-RealSense V4L2 device."""
    text = (raw or "").strip()
    if text and text.lower() != "auto":
        return int(text) if text.isdigit() else text

    by_id_dir = Path("/dev/v4l/by-id")
    if by_id_dir.is_dir():
        for pattern in ("*046d*C270*video-index0", "*C270*video-index0", "*046d*video-index0", "*video-index0"):
            for entry in sorted(by_id_dir.glob(pattern)):
                if "realsense" not in entry.name.lower():
                    return str(entry)

    sys_v4l = Path("/sys/class/video4linux")
    if sys_v4l.is_dir():
        for dev_dir in sorted(sys_v4l.glob("video*"), key=lambda p: int(p.name[5:]) if p.name[5:].isdigit() else 999):
            name_file = dev_dir / "name"
            idx_file = dev_dir / "index"
            dev_name = name_file.read_text(encoding="utf-8", errors="ignore").strip().lower() if name_file.is_file() else ""
            sub_idx = idx_file.read_text(encoding="utf-8", errors="ignore").strip() if idx_file.is_file() else "0"
            if sub_idx != "0" or any(skip in dev_name for skip in ("realsense", "ipu6 isys", "metadata")):
                continue
            return int(dev_dir.name[5:]) if dev_dir.name[5:].isdigit() else f"/dev/{dev_dir.name}"
    return 0


def _resolve_device(raw: str) -> str:
    text = (raw or "").strip()
    if not text or text.lower() == "auto":
        return "0" if torch.cuda.is_available() else "cpu"
    return text


def _boxes_should_merge(
    a: tuple[int, int, int, int, float, str],
    b: tuple[int, int, int, int, float, str],
) -> bool:
    """Merge horizontally adjacent or overlapping boxes of the same vest (e.g. split by zipper)."""
    ax1, ay1, ax2, ay2, _, a_cls = a
    bx1, by1, bx2, by2, _, b_cls = b
    if a_cls != b_cls:
        return False

    ah = max(1, ay2 - ay1)
    bh = max(1, by2 - by1)
    overlap_y = max(0, min(ay2, by2) - max(ay1, by1))
    if overlap_y < 0.4 * min(ah, bh):
        return False

    aw = max(1, ax2 - ax1)
    bw = max(1, bx2 - bx1)
    gap_x = max(ax1, bx1) - min(ax2, bx2)
    return gap_x <= max(40, int(0.25 * max(aw, bw)))


def _merge_adjacent_boxes(
    boxes: list[tuple[int, int, int, int, float, str]],
) -> list[tuple[int, int, int, int, float, str]]:
    """Iteratively union adjacent boxes so a zipper-split vest becomes one box."""
    merged = list(boxes)
    changed = True
    while changed:
        changed = False
        next_boxes: list[tuple[int, int, int, int, float, str]] = []
        used = [False] * len(merged)
        for i in range(len(merged)):
            if used[i]:
                continue
            cur = merged[i]
            used[i] = True
            for j in range(i + 1, len(merged)):
                if used[j]:
                    continue
                if _boxes_should_merge(cur, merged[j]):
                    cx1, cy1, cx2, cy2, c_conf, c_cls = cur
                    ox1, oy1, ox2, oy2, o_conf, _ = merged[j]
                    cur = (
                        min(cx1, ox1),
                        min(cy1, oy1),
                        max(cx2, ox2),
                        max(cy2, oy2),
                        max(c_conf, o_conf),
                        c_cls,
                    )
                    used[j] = True
                    changed = True
            next_boxes.append(cur)
        merged = next_boxes
    return merged


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Live webcam vest detection viewer.")
    parser.add_argument("--camera", default="auto", help="Camera index, /dev/videoX path, or 'auto' (default)")
    parser.add_argument("--model", default=DEFAULT_MODEL, help="Path to vest.pt weights")
    parser.add_argument("--conf", type=float, default=0.50, help="Confidence threshold")
    parser.add_argument("--device", default="auto", help="CUDA device id, 'cpu', or 'auto' (default)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    model_path = Path(args.model)
    if not model_path.exists():
        raise FileNotFoundError(f"Model weights not found: {model_path}")

    device = _resolve_device(args.device)
    camera_src = _resolve_camera_source(args.camera)
    print(f"[view_vest_webcam] model={model_path} device={device} camera={camera_src}")

    model = YOLO(str(model_path))
    cap = cv2.VideoCapture(camera_src)
    if not cap.isOpened():
        raise RuntimeError(f"Failed to open camera source: {camera_src}")

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    win_name = "Webcam - Vest Detection (q/ESC to quit)"
    cv2.namedWindow(win_name, cv2.WINDOW_NORMAL)

    prev_t = time.monotonic()
    fps = 0.0

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("[view_vest_webcam] Failed to read frame from webcam.")
                break

            results = model.predict(
                source=frame,
                conf=args.conf,
                device=device,
                verbose=False,
            )

            now_t = time.monotonic()
            dt = now_t - prev_t
            prev_t = now_t
            if dt > 0:
                fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps > 0 else (1.0 / dt)

            raw_boxes: list[tuple[int, int, int, int, float, str]] = []
            for res in results:
                if res.boxes is None:
                    continue
                for box in res.boxes:
                    x1, y1, x2, y2 = (int(v) for v in box.xyxy[0].tolist())
                    conf = float(box.conf[0].item())
                    cls_id = int(box.cls[0].item())
                    cls_name = model.names.get(cls_id, str(cls_id))
                    raw_boxes.append((x1, y1, x2, y2, conf, cls_name))

            merged_boxes = _merge_adjacent_boxes(raw_boxes)
            best_conf = 0.0
            det_count = len(merged_boxes)

            for x1, y1, x2, y2, conf, cls_name in merged_boxes:
                best_conf = max(best_conf, conf)
                color = (0, 220, 0) if conf >= 0.70 else (0, 200, 255)
                cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)

                label = f"{cls_name} {conf:.2f}"
                (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
                ty = max(y1 - 8, th + 6)
                cv2.rectangle(frame, (x1, ty - th - 6), (x1 + tw + 8, ty + 4), color, -1)
                cv2.putText(frame, label, (x1 + 4, ty - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 2)

            status_text = f"VEST DETECTED (max={best_conf:.2f})" if det_count > 0 else "NO VEST"
            status_color = (0, 220, 0) if best_conf >= 0.70 else ((0, 200, 255) if det_count > 0 else (180, 180, 180))
            cv2.rectangle(frame, (0, 0), (frame.shape[1], 36), (25, 25, 25), -1)
            cv2.putText(
                frame,
                f"{status_text} | FPS: {fps:.1f} | dev={device}",
                (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                status_color,
                2,
            )

            cv2.imshow(win_name, frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
