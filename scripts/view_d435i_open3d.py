#!/usr/bin/env python3
"""Live D435i + Open3D 3D grasp recognition viewer (supports mouse ROI drag & snapshot)."""

from __future__ import annotations

import argparse
import json
import time
from threading import Lock

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from store_vision.core.catalog_utils import find_config_dir
from store_vision.core.feature_pose import FeaturePoseEstimator
from store_vision.core.open3d_grasp import segment_all_clusters_open3d
from store_vision.nodes.perception_node import PerceptionNode


class D435iOpen3dViewer(Node):
    """D435i 컬러·정렬 깊이 영상에 Open3D 3D 파지점 인식을 실시간 오버레이한다."""

    def __init__(self, *, snapshot_path: str = '', show_window: bool = True) -> None:
        super().__init__('d435i_open3d_viewer')
        self._bridge = CvBridge()
        self._lock = Lock()
        self._color: np.ndarray | None = None
        self._depth: np.ndarray | None = None
        self._fx = 615.0
        self._yolo_dets: list[dict] = []
        self._yolo_ts = 0.0
        self._start_ts = time.monotonic()
        self._feature_pose = FeaturePoseEstimator(ref_dir=find_config_dir() / 'ref_images', min_inliers=10)
        self._snapshot_path = snapshot_path
        self._show_window = show_window
        self._snapshot_done = False

        # 기본 ROI: 화면 중앙 260x200 영역 (마우스 드래그로 변경 가능)
        self._roi: list[int] | None = None
        self._drag_start: tuple[int, int] | None = None
        self._drag_curr: tuple[int, int] | None = None

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic in ('/camera/camera/color/image_raw', '/camera/color/image_raw'):
            self.create_subscription(Image, topic, self._on_color, qos)
        for topic in (
            '/camera/camera/aligned_depth_to_color/image_raw',
            '/camera/aligned_depth_to_color/image_raw',
        ):
            self.create_subscription(Image, topic, self._on_depth, qos)
        for topic in ('/camera/camera/color/camera_info', '/camera/color/camera_info'):
            self.create_subscription(CameraInfo, topic, self._on_info, qos)
        self.create_subscription(String, '/store/yolo_detections', self._on_yolo, 10)

        if self._show_window:
            cv2.namedWindow('D435i Open3D Grasp Viewer', cv2.WINDOW_NORMAL)
            cv2.setMouseCallback('D435i Open3D Grasp Viewer', self._on_mouse)

        self.create_timer(0.05, self._on_tick)

    def _on_mouse(self, event: int, x: int, y: int, _flags: int, _param) -> None:
        if x >= 640:
            x -= 640
        if event == cv2.EVENT_LBUTTONDOWN:
            self._drag_start = (x, y)
            self._drag_curr = (x, y)
        elif event == cv2.EVENT_MOUSEMOVE and self._drag_start is not None:
            self._drag_curr = (x, y)
        elif event == cv2.EVENT_LBUTTONUP and self._drag_start is not None:
            x1, y1 = min(self._drag_start[0], x), min(self._drag_start[1], y)
            x2, y2 = max(self._drag_start[0], x), max(self._drag_start[1], y)
            self._drag_start = None
            self._drag_curr = None
            if x2 - x1 >= 30 and y2 - y1 >= 30:
                self._roi = [x1, y1, x2, y2]

    def _on_color(self, msg: Image) -> None:
        img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        with self._lock:
            self._color = img

    def _on_depth(self, msg: Image) -> None:
        arr = self._bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        with self._lock:
            self._depth = arr.astype(np.float32)

    def _on_info(self, msg: CameraInfo) -> None:
        if msg.k[0] > 0:
            self._fx = float(msg.k[0])

    def _on_yolo(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            dets = data.get('detections', data) if isinstance(data, dict) else data
            if isinstance(dets, list):
                with self._lock:
                    self._yolo_dets = dets
                    self._yolo_ts = time.monotonic()
        except Exception:
            pass

    def _on_tick(self) -> None:
        with self._lock:
            color = None if self._color is None else self._color.copy()
            depth = None if self._depth is None else self._depth.copy()
            fx = self._fx
            yolo_dets = list(self._yolo_dets) if (time.monotonic() - self._yolo_ts) < 5.0 else []

        if color is None or depth is None:
            return
        if self._snapshot_path and not self._snapshot_done and not yolo_dets and (time.monotonic() - self._start_ts) < 3.0:
            return

        h, w = depth.shape[:2]
        if self._roi is None:
            self._roi = [60, 45, w - 60, h - 45]

        x1, y1, x2, y2 = self._roi
        x1, y1 = max(10, x1), max(10, y1)
        x2, y2 = min(w - 10, x2), min(h - 10, y2)

        t0 = time.perf_counter()
        if yolo_dets:
            raw_color = color.copy()
            detected_count = 0
            for det in yolo_dets:
                bbox = det.get('bbox_px')
                if not bbox or len(bbox) < 4:
                    continue
                bx1, by1, bx2, by2 = [int(v) for v in bbox[:4]]
                u0, v0 = (bx1 + bx2) / 2.0, (by1 + by2) / 2.0
                if not (0 <= u0 < w and 0 <= v0 < h):
                    continue
                patch = depth[max(0, int(v0) - 2):int(v0) + 3, max(0, int(u0) - 2):int(u0) + 3]
                valid_p = patch[np.isfinite(patch) & (patch > 0)]
                if not valid_p.size:
                    continue
                d_mm = float(np.median(valid_p))
                meta: dict = {}
                cls_name = det.get('class_name', 'obj')
                cls_low = cls_name.lower()
                is_postick = 'postick' in cls_low
                is_pepero = 'pepero' in cls_low
                mode_arg = 'postick' if is_postick else ('pepero' if is_pepero else None)
                u, v, yaw = PerceptionNode._refine_pose_from_depth_silhouette(
                    depth, [bx1, by1, bx2, by2], d_mm, u0, v0,
                    float(det.get('yaw_deg', 0.0)),
                    color=color if is_postick else None,
                    mode=mode_arg,
                    fx=fx, debug_canvas=color, out_meta=meta,
                    rgb_edge_color=None if (is_postick or is_pepero) else color,
                )
                detected_count += 1
                cv2.rectangle(color, (bx1, by1), (bx2, by2), (255, 180, 0), 2)
                cv2.circle(color, (int(round(u)), int(round(v))), 5, (255, 0, 255), -1)
                rad = np.deg2rad(yaw)
                dx, dy = int(38 * np.cos(rad)), int(38 * np.sin(rad))
                cv2.line(color, (int(u - dx), int(v - dy)), (int(u + dx), int(v + dy)), (255, 0, 255), 2)
                rot_txt = ''
                if not det.get('is_backside', False):
                    crop_bgr = raw_color[max(0, by1):min(h, by2), max(0, bx1):min(w, bx2)]
                    f_res = self._feature_pose.estimate_from_crop(crop_bgr, cls_name)
                    if f_res.matched:
                        f_rad = np.deg2rad(f_res.rotation_deg)
                        fx_tip = int(round(u + 60 * np.sin(f_rad)))
                        fy_tip = int(round(v - 60 * np.cos(f_rad)))
                        f_col = (0, 255, 0) if f_res.is_upright else (0, 220, 255)
                        cv2.arrowedLine(
                            color, (int(round(u)), int(round(v))),
                            (fx_tip, fy_tip), f_col, 3, tipLength=0.28,
                        )
                        rot_txt = f' rot={f_res.rotation_deg:+.0f}'
                o3d_tag = 'O3D' if meta.get('o3d_used') else 'RGB'
                lbl = f'{cls_name} [{o3d_tag}] z={d_mm:.0f}mm yaw={yaw:.0f}{rot_txt}'
                cv2.putText(
                    color, lbl, (bx1, max(20, by1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 0), 2,
                )
            dt_ms = (time.perf_counter() - t0) * 1000.0
            cv2.putText(
                color, f'YOLO + Open3D: {detected_count} objects | {dt_ms:.1f}ms',
                (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2,
            )
            depth_vis = np.clip(depth, 0, 1500) / 1500.0 * 255.0
            depth_color = cv2.applyColorMap(depth_vis.astype(np.uint8), cv2.COLORMAP_TURBO)
            combined = np.hstack([color, depth_color])
            if self._snapshot_path and not self._snapshot_done:
                cv2.imwrite(self._snapshot_path, combined)
                self._snapshot_done = True
                self.get_logger().info(f'Snapshot saved: {self._snapshot_path} | yolo_count={detected_count}')
                if not self._show_window:
                    raise SystemExit(0)
            if self._show_window:
                cv2.imshow('D435i Open3D Grasp Viewer', combined)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord('q'), 27):
                    raise SystemExit(0)
            return

        valid_roi = np.isfinite(depth) & (depth > 0)
        inner = np.zeros((h, w), dtype=bool)
        inner[y1:y2, x1:x2] = True
        border = ~inner

        clusters = segment_all_clusters_open3d(
            depth, valid_roi, border, inner,
            fx, fx, w / 2.0, h / 2.0,
        )
        dt_ms = (time.perf_counter() - t0) * 1000.0

        cv2.rectangle(color, (x1, y1), (x2, y2), (255, 180, 0), 2)
        if self._drag_start is not None and self._drag_curr is not None:
            cv2.rectangle(color, self._drag_start, self._drag_curr, (0, 255, 255), 1)

        palette = [
            (0, 255, 0), (0, 220, 255), (255, 140, 0),
            (200, 100, 255), (100, 255, 200), (255, 255, 0),
        ]
        detected_count = 0
        for item in clusters:
            fg = item['mask']
            fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((3, 3), dtype=np.uint8))
            fg = cv2.morphologyEx(fg, cv2.MORPH_CLOSE, np.ones((9, 9), dtype=np.uint8))
            contours, _ = cv2.findContours(fg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue
            largest = max(contours, key=cv2.contourArea)
            if cv2.contourArea(largest) < 250:
                continue

            detected_count += 1
            col_bgr = palette[(detected_count - 1) % len(palette)]
            hull = cv2.convexHull(largest)
            (cx_r, cy_r), (rw_r, rh_r), ang_r = cv2.minAreaRect(hull)
            major_r = ang_r if rw_r > rh_r else ang_r + 90.0
            yaw = 90.0 - ((90.0 - (major_r + 90.0)) % 180.0)
            u, v = float(cx_r), float(cy_r)

            cv2.drawContours(color, [largest], -1, (255, 255, 0), 2)
            box_pts = cv2.boxPoints(((cx_r, cy_r), (rw_r, rh_r), ang_r)).astype(np.int32)
            cv2.drawContours(color, [box_pts], -1, col_bgr, 2)
            cv2.circle(color, (int(round(u)), int(round(v))), 5, (255, 0, 255), -1)
            rad = np.deg2rad(yaw)
            dx, dy = int(38 * np.cos(rad)), int(38 * np.sin(rad))
            cv2.line(color, (int(u - dx), int(v - dy)), (int(u + dx), int(v + dy)), (255, 0, 255), 2)

            lbl = (
                f'#{detected_count} z={item["depth_mm"]:.0f}mm '
                f'w={item.get("grasp_width_mm", 0):.0f}mm yaw={yaw:.0f}'
            )
            cv2.putText(
                color, lbl, (max(10, int(u) - 70), max(25, int(v) - 12)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.48, col_bgr, 2,
            )

        status_txt = f'Open3D Multi: {detected_count} objects | {dt_ms:.1f}ms'
        cv2.putText(color, status_txt, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)
        cv2.putText(
            color, 'Drag mouse | +/- resize | r reset | q/ESC quit',
            (12, h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (220, 220, 220), 1,
        )

        depth_vis = np.clip(depth, 0, 1500) / 1500.0 * 255.0
        depth_color = cv2.applyColorMap(depth_vis.astype(np.uint8), cv2.COLORMAP_TURBO)
        cv2.rectangle(depth_color, (x1, y1), (x2, y2), (255, 255, 255), 2)
        combined = np.hstack([color, depth_color])

        if self._snapshot_path and not self._snapshot_done:
            cv2.imwrite(self._snapshot_path, combined)
            self._snapshot_done = True
            self.get_logger().info(f'Snapshot saved: {self._snapshot_path} | count={detected_count}')
            if not self._show_window:
                raise SystemExit(0)

        if self._show_window:
            cv2.imshow('D435i Open3D Grasp Viewer', combined)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                raise SystemExit(0)
            elif key in (ord('+'), ord('=')):
                self._roi = [max(10, x1 - 20), max(10, y1 - 15), min(w - 10, x2 + 20), min(h - 10, y2 + 15)]
            elif key == ord('-') and (x2 - x1) > 80 and (y2 - y1) > 80:
                self._roi = [x1 + 20, y1 + 15, x2 - 20, y2 - 15]
            elif key == ord('r'):
                self._roi = [60, 45, w - 60, h - 45]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--snapshot', default='')
    parser.add_argument('--no-window', action='store_true')
    args = parser.parse_args()

    rclpy.init()
    node = D435iOpen3dViewer(snapshot_path=args.snapshot, show_window=not args.no_window)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        if not args.no_window:
            cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
