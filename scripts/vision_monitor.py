#!/usr/bin/env python3
"""Live Vision & 3D Grasp Orientation Monitor (RealSense + YOLO + Live OpenCV Arrows)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from store_vision.core.coordinate_math import closing_yaw_to_inbound_raw_rz, pose_6d_to_matrix
from store_vision.core.feature_pose import FeaturePoseEstimator
from store_vision.core.grasp_3d import extract_main_cluster, plan_3d_grasps_for_object

NPZ_PATH = Path("/home/ms-04/store_ws/data/scans/latest_world3d.npz")
META_PATH = Path("/home/ms-04/store_ws/data/scans/latest_world3d_meta.json")
REF_FWD_PATH = Path("/home/ms-04/store_ws/data/scans/latest_ref_fwd.json")
REF_DIR = Path("/home/ms-04/store_ws/config/ref_images")
T_G2C_PATH = Path("/home/ms-04/store_ws/config/calibration/T_gripper2camera.npy")

try:
    from dsr_msgs2.srv import GetCurrentPosx
except Exception:
    GetCurrentPosx = None


class VisionMonitorNode(Node):
    def __init__(self) -> None:
        super().__init__("vision_monitor")
        self.color_bgr: np.ndarray | None = None
        self.depth_mm: np.ndarray | None = None
        self.detections: list[dict] = []
        self.create_subscription(Image, "/camera/color/image_raw", self._on_image, 5)
        self.create_subscription(Image, "/camera/aligned_depth_to_color/image_raw", self._on_depth, 5)
        self.create_subscription(String, "/store/yolo_detections", self._on_yolo, 5)
        self._t_g2c = np.load(T_G2C_PATH) if T_G2C_PATH.is_file() else None
        self._current_posx: list[float] | None = None
        self._posx_cli = (
            self.create_client(GetCurrentPosx, "/dsr01/dsr_controller2/aux_control/get_current_posx")
            if GetCurrentPosx is not None else None
        )
        self._posx_pending = False
        if self._posx_cli is not None:
            self.create_timer(0.4, self._poll_posx)

    def _poll_posx(self) -> None:
        if self._posx_cli is None or self._posx_pending or not self._posx_cli.service_is_ready():
            return
        self._posx_pending = True
        req = GetCurrentPosx.Request()
        req.ref = 0
        fut = self._posx_cli.call_async(req)
        fut.add_done_callback(self._on_posx_done)

    def _on_posx_done(self, fut) -> None:
        self._posx_pending = False
        try:
            res = fut.result()
            if res is not None and getattr(res, "success", False) and res.task_pos_info:
                self._current_posx = [float(v) for v in res.task_pos_info[0].data[:6]]
        except Exception:
            pass

    def cam_vec_to_base_xy(self, dx_img: float, dy_img: float) -> tuple[float, float]:
        if self._t_g2c is not None and self._current_posx is not None:
            try:
                t_b2g = pose_6d_to_matrix(self._current_posx)
                r_b2c = (t_b2g @ self._t_g2c)[:3, :3]
                v_base = r_b2c @ np.array([float(dx_img), float(dy_img), 0.0], dtype=np.float64)
                n = float(math.hypot(v_base[0], v_base[1]))
                if n > 1e-4:
                    return (round(float(v_base[0] / n), 4), round(float(v_base[1] / n), 4))
            except Exception:
                pass
        return (round(float(dx_img), 4), round(-float(dy_img), 4))

    def _on_image(self, msg: Image) -> None:
        if msg.encoding not in ("rgb8", "bgr8"):
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        self.color_bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else arr.copy()

    def _on_depth(self, msg: Image) -> None:
        if msg.encoding in ("16UC1", "mono16"):
            self.depth_mm = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width).astype(np.float32)

    def _on_yolo(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            dets = payload.get("detections", [])
            if isinstance(dets, list):
                self.detections = dets
        except Exception:
            pass


def draw_live_bbox_arrow(
    vis: np.ndarray,
    depth_mm: np.ndarray | None,
    x1: int, y1: int, x2: int, y2: int,
    sx: float, sy: float,
) -> None:
    """Compute live OpenCV minAreaRect inside BBox depth foreground and draw forward & grasp arrows."""
    if depth_mm is None:
        return
    dh, dw = depth_mm.shape[:2]
    dx1, dy1 = max(0, int(x1 / sx)), max(0, int(y1 / sy))
    dx2, dy2 = min(dw, int(x2 / sx)), min(dh, int(y2 / sy))
    if dx2 - dx1 < 12 or dy2 - dy1 < 12:
        return

    roi = depth_mm[dy1:dy2, dx1:dx2]
    valid = roi[(roi > 120.0) & (roi < 1500.0)]
    if len(valid) < 40:
        return
    z_near = float(np.percentile(valid, 15.0))
    fg_mask = ((roi >= z_near - 15.0) & (roi <= z_near + 35.0)).astype(np.uint8) * 255
    contours, _ = cv2.findContours(fg_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return
    cnt = max(contours, key=cv2.contourArea)
    if cv2.contourArea(cnt) < 60:
        return

    rect = cv2.minAreaRect(cnt)
    box = cv2.boxPoints(rect)
    box_vis = np.array([[int((dx1 + p[0]) * sx), int((dy1 + p[1]) * sy)] for p in box], dtype=np.int32)
    cv2.polylines(vis, [box_vis], True, (0, 255, 255), 2)

    e0 = box_vis[1] - box_vis[0]
    e1 = box_vis[2] - box_vis[1]
    long_e = e0 if np.linalg.norm(e0) >= np.linalg.norm(e1) else e1
    short_e = e1 if np.linalg.norm(e0) >= np.linalg.norm(e1) else e0
    if long_e[1] > 0:
        long_e = -long_e
    lu = long_e / (np.linalg.norm(long_e) + 1e-6)
    su = short_e / (np.linalg.norm(short_e) + 1e-6)

    cx = int(round((dx1 + rect[0][0]) * sx))
    cy = int(round((dy1 + rect[0][1]) * sy))
    # Forward axis arrow (cyan-yellow) & Grasp axis line (magenta)
    p_fwd = (int(cx + lu[0] * 48), int(cy + lu[1] * 48))
    cv2.arrowedLine(vis, (cx, cy), p_fwd, (0, 255, 255), 3, tipLength=0.28)
    cv2.putText(vis, "FWD", (p_fwd[0] + 4, p_fwd[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 2, cv2.LINE_AA)
    p_g1 = (int(cx - su[0] * 28), int(cy - su[1] * 28))
    p_g2 = (int(cx + su[0] * 28), int(cy + su[1] * 28))
    cv2.line(vis, p_g1, p_g2, (255, 160, 0), 3)
    cv2.circle(vis, (cx, cy), 4, (0, 0, 255), -1)


def render_3d_grasp_panel(
    width: int = 540,
    height: int = 480,
    ref_fwd_xy: tuple[float, float] | None = None,
) -> np.ndarray:
    """Render latest 3D scan top-down object points, minAreaRect, forward arrow, and RG2 grasp."""
    panel = np.full((height, width, 3), 24, dtype=np.uint8)
    if not NPZ_PATH.is_file() or not META_PATH.is_file():
        cv2.putText(panel, "No 3D scan saved yet (run 1 -> 6)", (24, height // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (180, 180, 180), 1, cv2.LINE_AA)
        return panel

    try:
        meta = json.loads(META_PATH.read_text(encoding="utf-8"))
        inb_objs = [
            o for o in meta.get("objects", [])
            if isinstance(o.get("center"), (list, tuple)) and len(o["center"]) >= 3
            and 36.1 <= float(o["center"][0]) <= 425.7
            and -631.4 <= float(o["center"][1]) <= -341.3
        ]
        if not inb_objs:
            cv2.putText(panel, "No object inside inbound_box", (24, height // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (180, 180, 180), 1, cv2.LINE_AA)
            return panel

        o = max(inb_objs, key=lambda x: (int(x.get("depth_layer", 0)), float(x["max"][2]) if "max" in x else float(x["center"][2])))
        npz = np.load(NPZ_PATH)
        oid = o["id"]
        lbl = str(o.get("label", ""))
        all_pts = npz[f"obj_{oid}"] if f"obj_{oid}" in npz else npz["world_xyz"]
        cands = plan_3d_grasps_for_object(
            lbl, all_pts, npz["world_xyz"],
            depth_layer=int(o.get("depth_layer", 1)),
            forward_xy_hint=ref_fwd_xy,
        )
        if not cands:
            return panel
        best = cands[0]

        clean = extract_main_cluster(all_pts)
        z_span = float(np.max(clean[:, 2]) - np.min(clean[:, 2])) if len(clean) else 0.0
        if any(k in lbl.lower() for k in ("postick", "pepero")) or best.strategy.startswith(("bag_", "box_")):
            z_top85 = float(np.min(clean[:, 2])) - 1.0
            body = clean
        elif len(clean) >= 20 and z_span > 22.0:
            z_top85 = float(np.percentile(clean[:, 2], 85.0))
            body_mask = clean[:, 2] >= (z_top85 - 16.0)
            body = extract_main_cluster(clean[body_mask]) if int(np.count_nonzero(body_mask)) >= 12 else clean
        else:
            z_top85 = float(np.min(clean[:, 2])) - 1.0
            body = clean

        scale = 1.45
        cx0, cy0 = float(best.center_mm[0]), float(best.center_mm[1])

        def to_px(x: float, y: float) -> tuple[int, int]:
            return int(round(width * 0.5 + (x - cx0) * scale)), int(round(height * 0.58 - (y - cy0) * scale))

        for d in range(-150, 151, 50):
            cv2.line(panel, to_px(cx0 + d, cy0 - 150), to_px(cx0 + d, cy0 + 150), (42, 42, 42), 1)
            cv2.line(panel, to_px(cx0 - 150, cy0 + d), to_px(cx0 + 150, cy0 + d), (42, 42, 42), 1)

        floor_pts = all_pts[all_pts[:, 2] < z_top85 - 16.0] if z_span > 22.0 else np.empty((0, 3))
        for x, y, _ in floor_pts:
            px, py = to_px(x, y)
            if 0 <= px < width and 0 <= py < height:
                panel[py, px] = (85, 85, 85)
        for x, y, _ in body:
            px, py = to_px(x, y)
            if 0 <= px < width and 0 <= py < height:
                panel[py, px] = (80, 210, 120)

        rect = cv2.minAreaRect(body[:, :2].astype(np.float32))
        box = cv2.boxPoints(rect)
        box_px = np.array([to_px(p[0], p[1]) for p in box], dtype=np.int32)
        cv2.polylines(panel, [box_px], True, (0, 255, 255), 2)

        # Object forward (long-axis) arrow + RG2 closing axis line
        rad = math.radians(best.yaw_deg)
        dx, dy = math.cos(rad), math.sin(rad)
        if best.forward_xy is not None:
            fx, fy = best.forward_xy
        else:
            fx, fy = -dy, dx
            if ref_fwd_xy is not None:
                # Align 3D green arrow (base_link XY) with pink ref-match arrow (base_link XY)
                if fx * ref_fwd_xy[0] + fy * ref_fwd_xy[1] < 0.0:
                    fx, fy = -fx, -fy
            elif fy < 0:
                fx, fy = -fx, -fy
        p_fwd = to_px(cx0 + fx * 70.0, cy0 + fy * 70.0)
        cp = to_px(cx0, cy0)
        cv2.arrowedLine(panel, cp, p_fwd, (0, 255, 120), 3, tipLength=0.22)
        cv2.putText(panel, "LONG/FWD", (p_fwd[0] + 4, p_fwd[1] - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 120), 2, cv2.LINE_AA)

        half_open = best.open_width_mm * 0.5
        p1 = to_px(cx0 - dx * half_open, cy0 - dy * half_open)
        p2 = to_px(cx0 + dx * half_open, cy0 + dy * half_open)
        cv2.line(panel, p1, p2, (255, 180, 0), 3)
        nx, ny = -dy, dx
        for fp in (p1, p2):
            cv2.line(panel, (int(fp[0] - nx * 13), int(fp[1] + ny * 13)),
                     (int(fp[0] + nx * 13), int(fp[1] - ny * 13)), (0, 140, 255), 5)

        cv2.circle(panel, cp, 6, (0, 0, 255), -1)
        cv2.circle(panel, cp, 10, (255, 255, 255), 2)

        raw_rz = closing_yaw_to_inbound_raw_rz(best.yaw_deg, directed=(best.forward_xy is not None))
        final_rz = round(-raw_rz, 1)
        tcp_y = round(((90.0 - final_rz + 180.0) % 360.0) - 180.0, 1)
        cv2.rectangle(panel, (0, 0), (width, 76), (18, 18, 18), -1)
        header = [
            f"3D: {lbl} ({oid}) | {best.strategy} | tilt={best.tilt_deg:.1f}",
            f"Center: ({cx0:.1f}, {cy0:.1f}, {best.center_mm[2]:.1f}) mm",
            f"yaw={best.yaw_deg:.1f} | raw_rz={raw_rz:.1f} | final_rz={final_rz:.1f} | tcp_y={tcp_y:.1f}",
        ]
        for i, txt in enumerate(header):
            cv2.putText(panel, txt, (10, 22 + i * 22), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 240, 240), 1, cv2.LINE_AA)
    except Exception as exc:
        cv2.putText(panel, f"3D render err: {exc}", (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 100, 255), 1)
    return panel


def main() -> int:
    rclpy.init()
    node = VisionMonitorNode()
    feature_pose = FeaturePoseEstimator(ref_dir=REF_DIR)
    win_name = "StoreBot Vision & 3D Grasp Monitor (q to quit)"
    cv2.namedWindow(win_name, cv2.WINDOW_AUTOSIZE)

    cached_panel = render_3d_grasp_panel()
    last_mtime = NPZ_PATH.stat().st_mtime if NPZ_PATH.is_file() else 0.0
    last_det_t = 0.0
    last_match_t = 0.0
    last_valid_dets: list[dict[str, Any]] = []
    last_ref_fwd_xy: tuple[float, float] | None = None
    cached_ref_overlays: list[tuple[int, int, str, tuple[int, int] | None, tuple[int, int, int], float | None]] = []

    # Offload SIFT feature matching to a background thread so UI never stalls or flickers
    ref_lock = threading.Lock()
    ref_state: dict[str, Any] = {
        "overlays": [],
        "last_match_t": 0.0,
        "last_fwd_xy": None,
        "panel_dirty": False,
    }

    def _ref_worker() -> None:
        while rclpy.ok():
            img_snap = node.color_bgr
            dets_snap = list(node.detections)
            now_w = time.monotonic()
            if img_snap is None or not dets_snap:
                time.sleep(0.05)
                continue
            sx_w, sy_w = 640.0 / img_snap.shape[1], 480.0 / img_snap.shape[0]
            ih, iw = img_snap.shape[:2]
            new_overlays = []
            any_matched = False
            for d in dets_snap:
                bbox = d.get("bbox_px") or d.get("bbox")
                if not isinstance(bbox, (list, tuple)) or len(bbox) < 4:
                    continue
                bx1, by1, bx2, by2 = int(bbox[0]), int(bbox[1]), int(bbox[2]), int(bbox[3])
                pad = max(12, int(0.10 * max(bx2 - bx1, by2 - by1)))
                px1, py1 = max(0, bx1 - pad), max(0, by1 - pad)
                px2, py2 = min(iw, bx2 + pad), min(ih, by2 + pad)
                cls = str(d.get("class_name", d.get("label", "obj")))
                if py2 - py1 >= 20 and px2 - px1 >= 20:
                    res = feature_pose.estimate_from_crop(img_snap[py1:py2, px1:px2], cls)
                    cx = int(round(0.5 * (bx1 + bx2) * sx_w))
                    cy = int(round(0.5 * (by1 + by2) * sy_w))
                    if res.matched:
                        any_matched = True
                        rad = math.radians(res.rotation_deg - 90.0)
                        tip = (int(cx + math.cos(rad) * 58), int(cy + math.sin(rad) * 58))
                        new_overlays.append((cx, cy, f"REF:{res.rotation_deg:+.0f}deg(inl={res.inliers})", tip, (255, 0, 255), rad))
                    else:
                        new_overlays.append((cx, cy, f"REF:FAIL(inl={res.inliers})", None, (0, 120, 255), None))
            with ref_lock:
                if any_matched:
                    ref_state["overlays"] = new_overlays
                    ref_state["last_match_t"] = now_w
                    matched_fwds = [
                        node.cam_vec_to_base_xy(math.cos(ov[5]), math.sin(ov[5]))
                        for ov in new_overlays
                        if ov[5] is not None
                    ]
                    if matched_fwds and matched_fwds[0] != ref_state["last_fwd_xy"]:
                        ref_state["last_fwd_xy"] = matched_fwds[0]
                        ref_state["panel_dirty"] = True
                    if matched_fwds:
                        try:
                            REF_FWD_PATH.parent.mkdir(parents=True, exist_ok=True)
                            REF_FWD_PATH.write_text(
                                json.dumps({"fwd_base_xy": [matched_fwds[0][0], matched_fwds[0][1]]}),
                                encoding="utf-8",
                            )
                        except Exception:
                            pass
                elif (now_w - ref_state["last_match_t"]) > 3.0:
                    ref_state["overlays"] = new_overlays
            time.sleep(0.25)

    worker = threading.Thread(target=_ref_worker, daemon=True)
    worker.start()

    try:
        while rclpy.ok():
            for _ in range(4):
                rclpy.spin_once(node, timeout_sec=0.002)
            need_panel_refresh = False
            if NPZ_PATH.is_file():
                mt = NPZ_PATH.stat().st_mtime
                if mt != last_mtime:
                    last_mtime = mt
                    need_panel_refresh = True

            img = node.color_bgr
            raw_dets = node.detections
            now = time.monotonic()
            if raw_dets:
                last_valid_dets = raw_dets
                last_det_t = now
            dets = raw_dets if raw_dets else (last_valid_dets if (now - last_det_t) <= 3.0 else [])

            with ref_lock:
                cached_ref_overlays = list(ref_state["overlays"])
                last_ref_fwd_xy = ref_state["last_fwd_xy"]
                if ref_state["panel_dirty"]:
                    ref_state["panel_dirty"] = False
                    need_panel_refresh = True

            if need_panel_refresh:
                cached_panel = render_3d_grasp_panel(ref_fwd_xy=last_ref_fwd_xy)

            if img is None:
                left = np.full((480, 640, 3), 30, dtype=np.uint8)
                cv2.putText(left, "Waiting for /camera/color/image_raw ...", (60, 240),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 1, cv2.LINE_AA)
            else:
                left = cv2.resize(img, (640, 480))
                sx, sy = 640.0 / img.shape[1], 480.0 / img.shape[0]

                for d in dets:
                    bbox = d.get("bbox_px") or d.get("bbox")
                    if not isinstance(bbox, (list, tuple)) or len(bbox) < 4:
                        continue
                    x1, y1, x2, y2 = int(bbox[0] * sx), int(bbox[1] * sy), int(bbox[2] * sx), int(bbox[3] * sy)
                    cls = str(d.get("class_name", d.get("label", "obj")))
                    conf = float(d.get("confidence", d.get("conf", 0.0)))
                    cv2.rectangle(left, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    cv2.putText(left, f"{cls} {conf:.2f}", (x1, max(18, y1 - 6)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2, cv2.LINE_AA)
                for cx, cy, txt, tip, col, fwd_rad in cached_ref_overlays:
                    if tip is not None and fwd_rad is not None:
                        # 분홍색 정방향 화살표 기준 좌·우(수직) 파지선 및 핑거 패드 표시
                        g_rad = fwd_rad + math.pi * 0.5
                        gx, gy = math.cos(g_rad), math.sin(g_rad)
                        p1 = (int(cx - gx * 36), int(cy - gy * 36))
                        p2 = (int(cx + gx * 36), int(cy + gy * 36))
                        cv2.line(left, p1, p2, (255, 180, 0), 3)
                        fx, fy = math.cos(fwd_rad), math.sin(fwd_rad)
                        for fp in (p1, p2):
                            cv2.line(left, (int(fp[0] - fx * 10), int(fp[1] - fy * 10)),
                                     (int(fp[0] + fx * 10), int(fp[1] + fy * 10)), (0, 140, 255), 5)
                        cv2.arrowedLine(left, (cx, cy), tip, col, 3, tipLength=0.28)
                        cv2.circle(left, (cx, cy), 5, (0, 0, 255), -1)
                    cv2.putText(left, txt, (max(8, cx - 55), max(38, cy + 28)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.48, col, 2, cv2.LINE_AA)
                cv2.putText(left, "YOLO + RefMatch(Pink=UP, Orange=Gripper L/R)", (12, 24),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.53, (255, 255, 255), 2, cv2.LINE_AA)

            combined = np.hstack((left, cached_panel))
            cv2.imshow(win_name, combined)
            key = cv2.waitKey(30) & 0xFF
            if key in (ord("q"), 27):
                break
            time.sleep(0.01)
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
