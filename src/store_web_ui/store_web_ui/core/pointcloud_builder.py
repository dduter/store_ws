import base64
import json
import math
from pathlib import Path
from threading import RLock
from time import monotonic

import cv2
import numpy as np
import yaml


def _rpy_xyz_matrix(roll: float, pitch: float, yaw: float, x_mm: float, y_mm: float, z_mm: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )
    mat[:3, 3] = (x_mm, y_mm, z_mm)
    return mat


def _rotz_matrix(angle_rad: float) -> np.ndarray:
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    mat = np.eye(4, dtype=np.float64)
    mat[0, 0] = c
    mat[0, 1] = -s
    mat[1, 0] = s
    mat[1, 1] = c
    return mat


_HP = math.pi / 2.0
# Doosan M0609 URDF joint origins (mm, rad) + GripperDA_v1 TCP (+241.5mm along flange Z)
_M0609_JOINT_ORIGINS = (
    _rpy_xyz_matrix(0.0, 0.0, 0.0, 0.0, 0.0, 134.5),
    _rpy_xyz_matrix(0.0, -_HP, -_HP, 0.0, 6.2, 0.0),
    _rpy_xyz_matrix(0.0, 0.0, _HP, 411.0, 0.0, 0.0),
    _rpy_xyz_matrix(_HP, 0.0, 0.0, 0.0, -368.0, 0.0),
    _rpy_xyz_matrix(-_HP, 0.0, 0.0, 0.0, 0.0, 0.0),
    _rpy_xyz_matrix(_HP, 0.0, 0.0, 0.0, -121.0, 0.0),
)
_FLANGE_TO_TCP_MM = 241.5


def m0609_forward_kinematics(
    joints_rad: list[float] | tuple[float, ...],
) -> tuple[np.ndarray, list[list[float]], list[list[list[float]]]]:
    """M0609 6축 관절각(rad)으로 Base->TCP 행렬, 링크 체인 점, 각 링크(0..6) 4x4 행렬을 계산한다."""
    t_cur = np.eye(4, dtype=np.float64)
    links_mm: list[list[float]] = [[0.0, 0.0, 0.0]]
    link_frames: list[list[list[float]]] = [np.round(t_cur, 5).tolist()]
    for origin, q_rad in zip(_M0609_JOINT_ORIGINS, joints_rad[:6]):
        t_cur = t_cur @ origin @ _rotz_matrix(float(q_rad))
        links_mm.append([round(float(v), 1) for v in t_cur[:3, 3]])
        link_frames.append(np.round(t_cur, 5).tolist())
    t_tcp = t_cur.copy()
    t_tcp[:3, 3] = t_cur[:3, 3] + t_cur[:3, 2] * _FLANGE_TO_TCP_MM
    links_mm.append([round(float(v), 1) for v in t_tcp[:3, 3]])
    return t_tcp, links_mm, link_frames


def extract_joint_angles_rad(names: list[str] | tuple[str, ...], positions: list[float] | tuple[float, ...]) -> list[float] | None:
    """JointState 메시지에서 joint_1..joint_6 순서로 6개 라디안 각도를 정렬해 반환한다."""
    if len(positions) < 6:
        return None
    if names and len(names) == len(positions):
        by_idx: dict[int, float] = {}
        for name, pos in zip(names, positions):
            if not math.isfinite(pos):
                continue
            low = str(name).strip().lower()
            for idx in range(1, 7):
                if low.endswith((f"joint_{idx}", f"joint{idx}")):
                    by_idx[idx] = float(pos)
                    break
        if len(by_idx) == 6:
            return [by_idx[i] for i in range(1, 7)]
    vals = [float(v) for v in positions[:6]]
    return vals if all(map(math.isfinite, vals)) else None


def find_store_config_dir() -> Path | None:
    here = Path(__file__).resolve()
    for parent in here.parents:
        cand = parent / "config"
        if (cand / "workspace_zones.yaml").is_file():
            return cand
    ws_cand = Path("/home/yongsoo/store_ws/config")
    return ws_cand if (ws_cand / "workspace_zones.yaml").is_file() else None


def parse_grasp_markers(raw: str) -> list[dict]:
    try:
        payload = json.loads(raw)
    except (ValueError, TypeError, RecursionError):
        return []
    items = payload.get("markers") if isinstance(payload, dict) else None
    if not isinstance(items, list):
        return []
    cleaned = []
    for m in items[:24]:
        if not isinstance(m, dict):
            continue
        pose = m.get("pose_mm")
        dims = m.get("dims_mm")
        if (
            not isinstance(pose, list)
            or len(pose) < 4
            or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in pose[:4])
        ):
            continue
        if (
            not isinstance(dims, list)
            or len(dims) < 3
            or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in dims[:3])
        ):
            dims = [80.0, 140.0, 40.0]
        gp = m.get("grasp_point_mm")
        gp_clean = (
            [round(float(v), 1) for v in gp[:3]]
            if isinstance(gp, list) and len(gp) >= 3 and all(isinstance(v, (int, float)) and math.isfinite(v) for v in gp[:3])
            else None
        )
        cleaned.append({
            "track_id": str(m.get("track_id", "")),
            "label": str(m.get("label", m.get("yolo_class", "product"))),
            "yolo_class": str(m.get("yolo_class", "")),
            "is_backside": bool(m.get("is_backside", False)),
            "depth_layer": int(m.get("depth_layer", 1)) if isinstance(m.get("depth_layer"), int) else 1,
            "pose_mm": [round(float(v), 1) for v in pose[:4]],
            "dims_mm": [round(float(v), 1) for v in dims[:3]],
            "grasp_point_mm": gp_clean,
        })
    return cleaned


class PointCloudBuffer:
    """RealSense RGB-D + M0609 관절 상태를 베이스 좌표계 3D 포인트클라우드로 경량 변환한다."""

    STALE_SEC = 5.0

    def __init__(self, config_dir: Path | None = None):
        self._lock = RLock()
        cfg_dir = config_dir or find_store_config_dir()
        self._t_gripper2camera = np.eye(4, dtype=np.float64)
        # 기본 초기 자세: M0609 홈자세 (0, 0, 90, 0, 90, 0 deg)
        self._default_joints_rad = [math.radians(v) for v in (0.0, 0.0, 90.0, 0.0, 90.0, 0.0)]
        self._zones_summary: dict = {}
        if cfg_dir is not None:
            cal_file = cfg_dir / "calibration" / "T_gripper2camera.npy"
            if cal_file.is_file():
                try:
                    mat = np.load(cal_file).astype(np.float64)
                    if mat.shape == (4, 4) and np.isfinite(mat).all():
                        self._t_gripper2camera = mat
                except OSError:
                    pass
            zones_file = cfg_dir / "workspace_zones.yaml"
            if zones_file.is_file():
                try:
                    z_cfg = yaml.safe_load(zones_file.read_text(encoding="utf-8")) or {}
                    home_j = (z_cfg.get("poses") or {}).get("home_joint_deg")
                    if isinstance(home_j, list) and len(home_j) == 6:
                        self._default_joints_rad = [math.radians(float(v)) for v in home_j]
                    zones = z_cfg.get("zones") or {}
                    ib = zones.get("inbound_box") or {}
                    fz = zones.get("flip_zone")
                    tiers = zones.get("display_tiers") or {}
                    ib_x = ib.get("x_range", [36.1, 425.7])
                    ib_y = ib.get("y_range", [-631.4, -341.3])
                    ib_floor = float(ib.get("floor_z_mm", -115.0))
                    ib_w = float(ib_x[1]) - float(ib_x[0]) if len(ib_x) >= 2 else 389.6
                    disp_x0 = float(ib_x[1]) + 20.0 if len(ib_x) >= 2 else 445.7
                    self._zones_summary = {
                        "inbound_box": {
                            "x_range": ib_x,
                            "y_range": ib_y,
                            "floor_z_mm": ib_floor,
                        },
                        "disposal_box": {
                            "x_range": [round(disp_x0, 1), round(disp_x0 + ib_w, 1)],
                            "y_range": list(ib_y),
                            "floor_z_mm": ib_floor,
                            "top_z_mm": 0.0,
                        },
                        "checkout_bag": {
                            "x_range": [-150.0, 10.0],
                            "y_range": [-565.0, -390.0],
                            "floor_z_mm": -115.0,
                            "top_z_mm": -10.0,
                        },
                        "shelves": [
                            {"name": "1단 진열대", "x_range": [350.0, 505.0], "y_range": [-250.0, 90.0], "z_range": [-8.0, 0.0]},
                            {"name": "2단 진열대", "x_range": [505.0, 705.0], "y_range": [-215.0, 90.0], "z_range": [97.0, 105.0]},
                            {"name": "3단 진열대", "x_range": [450.0, 705.0], "y_range": [115.0, 255.0], "z_range": [166.0, 175.0]},
                        ],
                        "tier_slots": tiers,
                        "flip_zone": [float(v) for v in fz[:3]] if isinstance(fz, list) and len(fz) >= 3 else [275.1, 0.1, 15.0],
                        "remote_safety": (z_cfg.get("safety") or {}).get("remote_safety") or {
                            "x_min_mm": -160.0,
                            "x_max_mm": 525.0,
                            "y_min_mm": -580.0,
                            "y_max_mm": 95.0,
                            "min_radial_mm": 250.0,
                            "workbench_y_min_mm": -335.0,
                            "bag_corridor_x_max_mm": 60.0,
                        },
                    }
                except Exception:
                    pass

        self._rgb: np.ndarray | None = None
        self._rgb_at = 0.0
        self._depth_mm: np.ndarray | None = None
        self._depth_at = 0.0
        self._depth_seq = 0
        self._intrinsics: tuple[float, float, float, float] | None = None
        self._joints_rad: list[float] | None = None
        self._joints_at = 0.0
        self._finger_rad = 0.25
        self._markers: list[dict] = []
        self._markers_at = 0.0
        self._scan_pts_b64: str = ""
        self._scan_count: int = 0
        self._scan_zone: str = ""
        self._scan_views: int = 0
        self._scan_version: int = 0
        self._scan_markers: list[dict] = []
        self._cached_key: tuple | None = None
        self._cached_payload: dict | None = None

    @staticmethod
    def _pack_points_b64(pts_base: np.ndarray, rgb_u8: np.ndarray | None = None) -> tuple[str, int]:
        """베이스 좌표계 3D 점군과 RGB 색상을 RGB565 바이너리(base64)로 직렬화한다."""
        count = int(pts_base.shape[0])
        if count == 0:
            return "", 0
        if rgb_u8 is not None and rgb_u8.shape[0] == count:
            r5 = (rgb_u8[:, 0].astype(np.uint16) >> 3) & 0x1F
            g6 = (rgb_u8[:, 1].astype(np.uint16) >> 2) & 0x3F
            b5 = (rgb_u8[:, 2].astype(np.uint16) >> 3) & 0x1F
        else:
            # 컬러 미수신 시 높이(Z)에 따른 시안-그린 컬러맵 폴백
            zn = np.clip((pts_base[:, 2] + 130.0) / 380.0, 0.0, 1.0)
            r5 = (zn * 10.0).astype(np.uint16)
            g6 = (24.0 + zn * 36.0).astype(np.uint16)
            b5 = (30.0 - zn * 12.0).astype(np.uint16)
        rgb565 = (r5 << 11) | (g6 << 5) | b5
        packed = np.empty(count, dtype=[("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("c", "<u2")])
        packed["x"] = np.clip(np.rint(pts_base[:, 0]), -32000, 32000).astype("<i2")
        packed["y"] = np.clip(np.rint(pts_base[:, 1]), -32000, 32000).astype("<i2")
        packed["z"] = np.clip(np.rint(pts_base[:, 2]), -32000, 32000).astype("<i2")
        packed["c"] = rgb565
        return base64.b64encode(packed.tobytes()).decode("ascii"), count

    def update_color_ros(self, width: int, height: int, encoding: str, data, step: int = 0) -> None:
        channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}.get(encoding)
        if channels is None or width <= 0 or height <= 0:
            return
        row_bytes = width * channels
        stride = step if step >= row_bytes else row_bytes
        raw = memoryview(data)
        if len(raw) < stride * height:
            return
        rows = np.frombuffer(raw, dtype=np.uint8, count=stride * height).reshape((height, stride))
        img = rows[:, :row_bytes].reshape((height, width, channels))
        if encoding == "bgr8":
            rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        elif encoding == "rgba8":
            rgb = img[:, :, :3].copy()
        elif encoding == "bgra8":
            rgb = cv2.cvtColor(img, cv2.COLOR_BGRA2RGB)
        else:
            rgb = img.copy()
        with self._lock:
            self._rgb = rgb
            self._rgb_at = monotonic()

    def update_depth_ros(self, width: int, height: int, encoding: str, data, step: int = 0) -> None:
        if width <= 0 or height <= 0 or encoding not in ("16UC1", "32FC1"):
            return
        elem_size = 2 if encoding == "16UC1" else 4
        dtype = np.uint16 if encoding == "16UC1" else np.float32
        row_bytes = width * elem_size
        stride = step if step >= row_bytes else row_bytes
        raw = memoryview(data)
        if len(raw) < stride * height:
            return
        rows = np.frombuffer(raw, dtype=np.uint8, count=stride * height).reshape((height, stride))
        arr = rows[:, :row_bytes].view(dtype).reshape((height, width))
        depth_mm = arr.astype(np.float32) * (1000.0 if encoding == "32FC1" and float(np.nanmax(arr)) < 25.0 else 1.0)
        with self._lock:
            self._depth_mm = depth_mm
            self._depth_at = monotonic()
            self._depth_seq += 1

    def update_intrinsics(self, fx: float, fy: float, cx: float, cy: float) -> None:
        if fx > 0 and fy > 0 and all(map(math.isfinite, (fx, fy, cx, cy))):
            with self._lock:
                self._intrinsics = (float(fx), float(fy), float(cx), float(cy))

    def update_joints_rad(self, joints_rad: list[float]) -> None:
        if len(joints_rad) == 6 and all(map(math.isfinite, joints_rad)):
            with self._lock:
                self._joints_rad = list(joints_rad)
                self._joints_at = monotonic()

    def update_finger_rad(self, finger_rad: float) -> None:
        if math.isfinite(finger_rad):
            with self._lock:
                self._finger_rad = max(-0.56, min(0.79, float(finger_rad)))

    def update_markers(self, raw_json: str) -> None:
        markers = parse_grasp_markers(raw_json)
        with self._lock:
            self._markers = markers
            self._markers_at = monotonic()

    def update_scanned_world(self, raw_json: str) -> None:
        """스캔 누적 3D 월드 스냅샷(/store/world_3d_snapshot)을 파싱·캐싱한다."""
        try:
            payload = json.loads(raw_json)
        except (ValueError, TypeError, RecursionError):
            return
        if not isinstance(payload, dict):
            return
        raw_pts = payload.get("points")
        if not isinstance(raw_pts, list):
            return

        valid_pts = [
            p for p in raw_pts
            if isinstance(p, (list, tuple)) and len(p) >= 3 and all(isinstance(v, (int, float)) and math.isfinite(v) for v in p[:3])
        ]
        if valid_pts:
            arr = np.asarray([p[:3] for p in valid_pts], dtype=np.float32)
            has_rgb = all(len(p) >= 6 for p in valid_pts)
            rgb_u8 = (
                np.clip(np.asarray([p[3:6] for p in valid_pts], dtype=np.float32), 0.0, 255.0).astype(np.uint8)
                if has_rgb else None
            )
            pts_b64, count = self._pack_points_b64(arr, rgb_u8)
        else:
            pts_b64, count = "", 0

        scan_markers = []
        raw_objs = payload.get("objects")
        if isinstance(raw_objs, list):
            for obj in raw_objs[:24]:
                if not isinstance(obj, dict):
                    continue
                ctr = obj.get("center")
                dims = obj.get("dims")
                if not (isinstance(ctr, list) and len(ctr) >= 3 and all(isinstance(v, (int, float)) and math.isfinite(v) for v in ctr[:3])):
                    continue
                dims_clean = (
                    [round(float(v), 1) for v in dims[:3]]
                    if isinstance(dims, list) and len(dims) >= 3 and all(isinstance(v, (int, float)) and math.isfinite(v) for v in dims[:3])
                    else [80.0, 140.0, 40.0]
                )
                yaw = float(obj.get("yaw_deg", 0.0)) if isinstance(obj.get("yaw_deg"), (int, float)) else 0.0
                z_top = float(ctr[2]) + dims_clean[2] * 0.5
                scan_markers.append({
                    "track_id": str(obj.get("id", "")),
                    "label": str(obj.get("label", obj.get("class_name", "object"))),
                    "yolo_class": str(obj.get("class_name", "")),
                    "is_backside": bool(obj.get("is_backside", False)),
                    "depth_layer": int(obj.get("depth_layer", 1)) if isinstance(obj.get("depth_layer"), int) else 1,
                    "pose_mm": [round(float(ctr[0]), 1), round(float(ctr[1]), 1), round(z_top, 1), round(yaw, 1)],
                    "dims_mm": dims_clean,
                    "grasp_point_mm": [round(float(v), 1) for v in ctr[:3]],
                })

        zone = str(payload.get("zone", "") or "")
        view_count = int(payload.get("view_count", 0)) if isinstance(payload.get("view_count"), (int, float)) else 0
        with self._lock:
            self._scan_pts_b64 = pts_b64
            self._scan_count = count
            self._scan_zone = zone
            self._scan_views = view_count
            self._scan_version += 1
            self._scan_markers = scan_markers
            self._cached_key = None
            self._cached_payload = None

    def build_payload(self, max_points: int = 7200, source: str = "live") -> dict:
        now = monotonic()
        mode = source if source in ("live", "scan", "auto") else "live"
        with self._lock:
            depth = self._depth_mm
            depth_live = depth is not None and (now - self._depth_at) <= self.STALE_SEC
            rgb = self._rgb if (self._rgb is not None and (now - self._rgb_at) <= self.STALE_SEC) else None
            intr = self._intrinsics
            joints_live = self._joints_rad is not None and (now - self._joints_at) <= self.STALE_SEC
            joints = list(self._joints_rad) if joints_live else list(self._default_joints_rad)
            finger_rad = float(self._finger_rad)
            live_markers = list(self._markers) if (now - self._markers_at) <= 60.0 else []
            scan_count = self._scan_count
            scan_b64 = self._scan_pts_b64
            scan_zone = self._scan_zone
            scan_views = self._scan_views
            scan_ver = self._scan_version
            scan_markers = list(self._scan_markers)

            use_scan = (mode == "scan" and scan_count > 0) or (mode == "auto" and scan_count > 0)
            markers = live_markers or (scan_markers if use_scan else [])
            seq = self._depth_seq
            j_sig = (*tuple(round(v, 3) for v in joints), round(finger_rad, 3))
            m_sig = tuple(
                (
                    str(m.get("track_id", "")),
                    tuple(round(float(v), 1) for v in (m.get("pose_mm") or ())),
                    tuple(round(float(v), 1) for v in (m.get("grasp_point_mm") or ())),
                )
                for m in markers
            )
            cache_key = (
                mode,
                scan_ver if use_scan else (seq if depth_live else -1),
                j_sig,
                m_sig,
                rgb is not None if not use_scan else False,
            )
            if self._cached_key == cache_key and self._cached_payload is not None:
                return self._cached_payload

        t_base2tcp, links_mm, link_frames = m0609_forward_kinematics(joints)
        tcp_axes = [[round(float(v), 3) for v in t_base2tcp[:3, col]] for col in range(3)]

        base_meta = {
            "ok": True,
            "live_joints": joints_live,
            "seq": seq,
            "links_mm": links_mm,
            "link_frames": link_frames,
            "finger_rad": round(finger_rad, 4),
            "tcp_axes": tcp_axes,
            "markers": markers,
            "zones": self._zones_summary,
            "has_scan": scan_count > 0,
            "scan_count": scan_count,
            "scan_zone": scan_zone,
            "scan_views": scan_views,
        }

        if use_scan:
            payload = {
                **base_meta,
                "live_depth": True,
                "point_source": "scan",
                "count": scan_count,
                "pts_b64": scan_b64,
            }
            with self._lock:
                self._cached_key = cache_key
                self._cached_payload = payload
            return payload

        if not depth_live or depth is None:
            payload = {
                **base_meta,
                "live_depth": False,
                "point_source": "none",
                "count": 0,
                "pts_b64": "",
            }
            with self._lock:
                self._cached_key = cache_key
                self._cached_payload = payload
            return payload

        h, w = depth.shape[:2]
        if intr is None:
            fx = fy = 910.0 if w >= 1000 else 615.0
            cx, cy = w / 2.0, h / 2.0
        else:
            fx, fy, cx, cy = intr

        step_px = max(4, int(math.sqrt((h * w) / max(1000, max_points))))
        d_sub = depth[::step_px, ::step_px]
        vv_i, uu_i = np.nonzero(np.isfinite(d_sub) & (d_sub >= 150.0) & (d_sub <= 1450.0))
        if vv_i.size == 0:
            pts_b64, count = "", 0
        else:
            uu = (uu_i * step_px).astype(np.float32)
            vv = (vv_i * step_px).astype(np.float32)
            zz = d_sub[vv_i, uu_i].astype(np.float32)
            xx = (uu - float(cx)) * zz / float(fx)
            yy = (vv - float(cy)) * zz / float(fy)
            t_base2cam = t_base2tcp @ self._t_gripper2camera
            rot = t_base2cam[:3, :3].astype(np.float32)
            trans = t_base2cam[:3, 3].astype(np.float32)
            pts_base = np.column_stack((xx, yy, zz)) @ rot.T + trans

            keep = (
                (pts_base[:, 0] >= -260.0)
                & (pts_base[:, 0] <= 840.0)
                & (pts_base[:, 1] >= -720.0)
                & (pts_base[:, 1] <= 480.0)
                & (pts_base[:, 2] >= -165.0)
                & (pts_base[:, 2] <= 460.0)
            )
            pts_base = pts_base[keep]
            uu_k = uu_i[keep] * step_px
            vv_k = vv_i[keep] * step_px
            c_rgb = rgb[vv_k, uu_k] if (rgb is not None and rgb.shape[0] == h and rgb.shape[1] == w) else None
            pts_b64, count = self._pack_points_b64(pts_base, c_rgb)

        payload = {
            **base_meta,
            "live_depth": True,
            "point_source": "live",
            "count": count,
            "pts_b64": pts_b64,
        }
        with self._lock:
            self._cached_key = cache_key
            self._cached_payload = payload
        return payload
