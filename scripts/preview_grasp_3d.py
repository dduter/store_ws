#!/usr/bin/env python3
"""저장된 실물 3D 스캔(data/scans/latest_world3d.npz) 위에서 가상 M0609+RG2 파지를 RViz2로 검증하는 스크립트.

사용 예:
  source /opt/ros/jazzy/setup.bash
  source /home/ms-04/cobot2_ws/install/setup.bash
  source /home/ms-04/store_ws/install/setup.bash
  python3 /home/ms-04/store_ws/scripts/preview_grasp_3d.py
  python3 /home/ms-04/store_ws/scripts/preview_grasp_3d.py --inbound-only
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import subprocess
import tempfile
import threading
import time
import urllib.request
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState, PointCloud2, PointField
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray

from store_vision.core.grasp_3d import build_virtual_wall_points, plan_3d_grasps_for_object

ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
# 나머지 RG2 링크는 URDF <mimic> 태그로 자동 계산되므로 finger_joint 1개만 발행한다.
RG2_JOINTS = ["rg2_finger_joint"]

DEFAULT_XACRO = Path("/home/ms-04/cobot2_ws/src/m0609_rg2_bringup/urdf/m0609_with_rg2_camera.urdf.xacro")
DEFAULT_RVIZ = Path("/home/ms-04/cobot2_ws/src/m0609_rg2_bringup/rviz/default.rviz")
DEFAULT_ZONES = Path("/home/ms-04/store_ws/config/workspace_zones.yaml")
DEFAULT_NPZ = Path("/home/ms-04/store_ws/data/scans/latest_world3d.npz")
DEFAULT_META = Path("/home/ms-04/store_ws/data/scans/latest_world3d_meta.json")


def _pt(x: float, y: float, z: float) -> Point:
    return Point(x=float(x), y=float(y), z=float(z))


def _urdf_tf(xyz: list[float], rpy: list[float]) -> np.ndarray:
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    t[:3, 3] = xyz
    return t


_FIXED_LINKS = [
    _urdf_tf([0.0, 0.0, 0.1345], [0.0, 0.0, 0.0]),
    _urdf_tf([0.0, 0.0062, 0.0], [0.0, -1.571, -1.571]),
    _urdf_tf([0.411, 0.0, 0.0], [0.0, 0.0, 1.571]),
    _urdf_tf([0.0, -0.368, 0.0], [1.571, 0.0, 0.0]),
    _urdf_tf([0.0, 0.0, 0.0], [-1.571, 0.0, 0.0]),
    _urdf_tf([0.0, -0.121, 0.0], [1.571, 0.0, 0.0]),
]
_T_6_TOOL0 = _urdf_tf([0.0, 0.0, 0.0], [3.1415926535, -1.570796327, 0.0])
# tool0 -> rg2_base_link (URDF joint0) -> RG2 fingertip TCP (242mm)
_T_TOOL0_TCP = (
    _urdf_tf([0.004, 0.0, 0.0], [1.5708, 0.0, 1.5708])
    @ _urdf_tf([0.0, 0.0, 0.242], [0.0, 0.0, 0.0])
)


def fk_tcp(joints_deg: list[float]) -> np.ndarray:
    t = np.eye(4, dtype=np.float64)
    for fi, q_rad in zip(_FIXED_LINKS, np.deg2rad(joints_deg)):
        rz = np.eye(4, dtype=np.float64)
        c, s = math.cos(q_rad), math.sin(q_rad)
        rz[0, 0], rz[0, 1], rz[1, 0], rz[1, 1] = c, -s, s, c
        t = t @ fi @ rz
    return t @ _T_6_TOOL0 @ _T_TOOL0_TCP


def solve_grasp_ik(
    target_mm: tuple[float, float, float],
    yaw_deg: float,
    q_init_deg: list[float] | None = None,
    approach_vec: tuple[float, float, float] = (0.0, 0.0, -1.0),
) -> list[float]:
    """Solve 6-DOF Elbow-Up IK for RG2 TCP at target_mm along approach_vec with closing yaw_deg."""
    target_m = np.array(target_mm, dtype=np.float64) / 1000.0
    rad = math.radians(yaw_deg)
    desired_z = np.array(approach_vec, dtype=np.float64)
    desired_z /= np.linalg.norm(desired_z) + 1e-9
    y_hint = np.array([math.cos(rad), math.sin(rad), 0.0], dtype=np.float64)
    desired_y = y_hint - np.dot(y_hint, desired_z) * desired_z
    if np.linalg.norm(desired_y) < 1e-6:
        desired_y = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    desired_y /= np.linalg.norm(desired_y) + 1e-9

    if q_init_deg is None:
        j1_init = math.degrees(math.atan2(target_m[1], target_m[0]))
        q_init_deg = [j1_init, 15.0, 80.0, 0.0, 85.0, 0.0]

    def res(q):
        t = fk_tcp(q)
        pos_err = (t[:3, 3] - target_m) * 12.0
        z_err = (t[:3, 2] - desired_z) * 15.0
        y_err = (t[:3, 1] - desired_y) * 3.0
        # Elbow-Up & wrist posture regularization (J4≈0 keeps wrist clean)
        reg = np.array([(q[1] - 15.0) * 0.01, (q[3]) * 0.03])
        return np.concatenate([pos_err, z_err, y_err, reg])

    sol = least_squares(
        res,
        q_init_deg,
        bounds=([-170.0, -45.0, 35.0, -90.0, 35.0, -168.0], [170.0, 75.0, 135.0, 90.0, 145.0, 168.0]),
        max_nfev=200,
    )
    return [float(v) for v in sol.x]


def query_graspnet_server(
    points_mm: np.ndarray,
    url: str = "http://127.0.0.1:8091/predict",
    top_k: int = 30,
) -> list[dict]:
    """Transform base-frame points to a virtual top-down camera frame, query GraspNet, and convert back."""
    if len(points_mm) < 100:
        return []
    # GraspNet weights (checkpoint-rs) expect RealSense camera coordinates (+Z away from camera).
    # Construct a virtual top-down camera 550 mm above the cloud center (R_b2c = diag(1, -1, -1)).
    xy_center = np.mean(points_mm[:, :2], axis=0)
    cam_origin_mm = np.array([float(xy_center[0]), float(xy_center[1]), 550.0], dtype=np.float64)
    r_b2c = np.diag([1.0, -1.0, -1.0])
    r_c2b = r_b2c.T
    pts_cam_m = (((points_mm.astype(np.float64) - cam_origin_mm) @ r_b2c.T) / 1000.0).tolist()

    payload = json.dumps({
        "points_m": pts_cam_m,
        "voxel_size_m": 0.01,
        "collision_thresh": 0.0,
        "max_width_m": 0.108,
        "top_k": top_k,
    }).encode("utf-8")
    req = urllib.request.Request(url, data=payload, headers={"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(req, timeout=15) as resp:
        data = json.loads(resp.read().decode("utf-8"))

    grasps_base: list[dict] = []
    for g in data.get("grasps", []):
        t_cam_m = np.asarray(g["translation_m"], dtype=np.float64)
        rot_cam = np.asarray(g["rotation_matrix"], dtype=np.float64)
        t_base_m = (cam_origin_mm / 1000.0) + (r_c2b @ t_cam_m)
        rot_base = r_c2b @ rot_cam
        grasps_base.append({
            **g,
            "translation_m": t_base_m.tolist(),
            "rotation_matrix": rot_base.tolist(),
        })
    return grasps_base


def select_best_graspnet_candidates(
    raw_grasps: list[dict],
    world_xyz: np.ndarray,
    walls_xyz: np.ndarray,
    max_tilt_deg: float = 35.0,
    floor_z_mm: float = -115.0,
    target_center_mm: tuple[float, float, float] | None = None,
    target_label: str = "",
) -> tuple[list[dict], dict | None]:
    """Score & filter GraspNet 6-DoF candidates by tilt (<=35 deg), RG2 wall collision, center proximity, and height."""
    from store_vision.core.grasp_3d import evaluate_rg2_collision

    # 바닥면(floor_z + 8mm 이하)은 물체 옆면 파지 시 핑거 끝이 스칠 수 있으므로 장애물에서 제외하고 높이 하한으로 방어
    non_floor = world_xyz[world_xyz[:, 2] > floor_z_mm + 8.0] if len(world_xyz) else world_xyz
    obstacles = np.vstack((non_floor, walls_xyz)) if len(walls_xyz) else non_floor
    z_min = float(np.min(world_xyz[:, 2])) if len(world_xyz) else -120.0
    evaluated: list[dict] = []

    for g in raw_grasps:
        t_mm = np.asarray(g["translation_m"], dtype=np.float64) * 1000.0
        rot = np.asarray(g["rotation_matrix"], dtype=np.float64)
        # GraspNet gripper frame: X = approach direction, Y = closing axis
        app = rot[:, 0]
        app /= np.linalg.norm(app) + 1e-9
        closing = rot[:, 1]
        yaw_deg = math.degrees(math.atan2(closing[1], closing[0]))
        tilt_deg = math.degrees(math.acos(np.clip(-app[2], -1.0, 1.0)))
        width_mm = float(g["width_m"]) * 1000.0

        cols = evaluate_rg2_collision(
            t_mm, yaw_deg, min(width_mm + 15.0, 108.0), obstacles,
            approach_vec=(float(app[0]), float(app[1]), float(app[2])),
        )
        near_pts = int(np.count_nonzero(np.linalg.norm(world_xyz - t_mm, axis=1) <= 45.0))
        feasible = (
            (tilt_deg <= max_tilt_deg)
            and (cols == 0)
            and (width_mm <= 108.0)
            and (near_pts >= 5)
            and (t_mm[2] >= floor_z_mm + 5.0)
        )

        z_bonus = (t_mm[2] - z_min) * 0.003
        tilt_pen = tilt_deg * 0.015
        domain_adj = 0.0
        lbl = target_label.lower()
        if target_center_mm is not None:
            dist_xy = math.hypot(t_mm[0] - float(target_center_mm[0]), t_mm[1] - float(target_center_mm[1]))
            if "postick" in lbl or "snack" in lbl or "pouch" in lbl:
                # 포스틱 등 과자 봉지: 볼록한 중앙보다 외곽 모서리 비닐(25~70mm) + 얇은 폭(<=45mm) 선호
                edge_bonus = 0.6 if (25.0 <= dist_xy <= 75.0) else -0.3
                thin_bonus = 0.5 if width_mm <= 45.0 else -0.2
                domain_adj = edge_bonus + thin_bonus
            else:
                # 빼빼로 / 토마토주스 등: 객체 무게중심(중앙)에 가까울수록 보너스
                domain_adj = -dist_xy * 0.025
        final_score = float(g["score"]) + z_bonus - tilt_pen + domain_adj - (cols * 0.5)
        evaluated.append({
            **g,
            "center_mm": tuple(float(v) for v in t_mm),
            "approach_vec": tuple(float(v) for v in app),
            "yaw_deg": yaw_deg,
            "tilt_deg": round(tilt_deg, 1),
            "width_mm": round(width_mm, 1),
            "cols": cols,
            "feasible": feasible,
            "final_score": round(final_score, 3),
        })

    evaluated.sort(key=lambda e: -e["final_score"])
    feasible_list = [e for e in evaluated if e["feasible"]]
    # 수직 허용 각도(max_tilt_deg) 이내의 충돌 없는 후보가 없으면 None 반환 -> 탐지 객체 기반 수직 중앙 파지로 안전 폴백
    best = feasible_list[0] if feasible_list else None
    return evaluated, best


def make_pointcloud2(xyz_mm: np.ndarray, rgb: np.ndarray, stamp) -> PointCloud2:
    """Build sensor_msgs/PointCloud2 (XYZRGB) in base_link (meters)."""
    n = len(xyz_mm)
    if n > 45000:
        step = max(1, n // 45000)
        xyz_mm = xyz_mm[::step]
        rgb = rgb[::step]
        n = len(xyz_mm)

    xyz_m = (xyz_mm / 1000.0).astype(np.float32)
    rgb_u8 = rgb.astype(np.uint32)
    packed_rgb = (rgb_u8[:, 0] << 16) | (rgb_u8[:, 1] << 8) | rgb_u8[:, 2]
    rgb_f32 = packed_rgb.view(np.float32)

    buf = bytearray(n * 16)
    for i in range(n):
        struct.pack_into("<ffff", buf, i * 16, float(xyz_m[i, 0]), float(xyz_m[i, 1]), float(xyz_m[i, 2]), float(rgb_f32[i]))

    msg = PointCloud2()
    msg.header = Header(frame_id="base_link", stamp=stamp)
    msg.height = 1
    msg.width = n
    msg.is_dense = True
    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = 16 * n
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    msg.data = bytes(buf)
    return msg


def build_rviz_config(base_rviz: Path) -> str:
    data = yaml.safe_load(base_rviz.read_text(encoding="utf-8")) if base_rviz.is_file() else {}
    displays = data.setdefault("Visualization Manager", {}).setdefault("Displays", [])
    for d in displays:
        if isinstance(d, dict) and d.get("Class") == "rviz_default_plugins/PointCloud2":
            d["Topic"]["Value"] = "/world_3d_cloud"
            d["Topic"]["Reliability Policy"] = "Reliable"
            d["Topic"]["Durability Policy"] = "Transient Local"
            d["Size (Pixels)"] = 3
            d["Enabled"] = True
            d["Use rainbow"] = False
    if not any(isinstance(d, dict) and d.get("Name") == "Grasp3DMarkers" for d in displays):
        displays.append({
            "Class": "rviz_default_plugins/MarkerArray",
            "Enabled": True,
            "Name": "Grasp3DMarkers",
            "Topic": {
                "Depth": 5,
                "Durability Policy": "Volatile",
                "History Policy": "Keep Last",
                "Reliability Policy": "Reliable",
                "Value": "/grasp_3d_markers",
            },
            "Value": True,
        })
    with tempfile.NamedTemporaryFile("w", suffix=".rviz", delete=False, encoding="utf-8") as tmp:
        yaml.safe_dump(data, tmp, allow_unicode=True, sort_keys=False)
        return tmp.name


def plan_all_saved_grasps(npz_path: Path, meta_path: Path, zones_path: Path, inbound_only: bool):
    zones = yaml.safe_load(zones_path.read_text(encoding="utf-8"))
    home_q = [float(v) for v in zones["poses"]["home_joint_deg"]]
    ib = zones.get("zones", {}).get("inbound_box", {})
    walls = build_virtual_wall_points(ib)

    npz = np.load(npz_path) if npz_path.is_file() else {}
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {"objects": []}
    use_backup_json = not meta.get("objects")
    if use_backup_json:
        backups = sorted(npz_path.parent.glob("world3d_backup_*.json"))
        if backups:
            bdata = json.loads(backups[-1].read_text(encoding="utf-8"))
            pts_arr = np.asarray(bdata.get("points", []), dtype=np.float64)
            world_xyz = pts_arr[:, :3] if len(pts_arr) else np.empty((0, 3), dtype=np.float64)
            world_rgb = pts_arr[:, 3:6].astype(np.uint8) if len(pts_arr) else np.empty((0, 3), dtype=np.uint8)
            objects_list = bdata.get("objects", [])
        else:
            world_xyz = np.empty((0, 3), dtype=np.float64)
            world_rgb = np.empty((0, 3), dtype=np.uint8)
            objects_list = []
    else:
        world_xyz = npz["world_xyz"]
        world_rgb = npz["world_rgb"]
        objects_list = meta.get("objects", [])

    xr = ib.get("x_range", [36.1, 425.7])
    yr = ib.get("y_range", [-631.4, -341.3])

    tasks = []
    for obj in objects_list:
        oid = obj["id"]
        key = f"obj_{oid}"
        if not use_backup_json and key in npz:
            obj_xyz = npz[key]
        else:
            mn, mx = obj["min"], obj["max"]
            mask = (
                (world_xyz[:, 0] >= mn[0]) & (world_xyz[:, 0] <= mx[0])
                & (world_xyz[:, 1] >= mn[1]) & (world_xyz[:, 1] <= mx[1])
                & (world_xyz[:, 2] >= mn[2]) & (world_xyz[:, 2] <= mx[2])
            )
            obj_xyz = world_xyz[mask]
        if len(obj_xyz) < 6:
            continue
        cx, cy, _ = obj["center"]
        if inbound_only and not (xr[0] <= cx <= xr[1] and yr[0] <= cy <= yr[1]):
            continue
        cands = plan_3d_grasps_for_object(
            obj["label"], obj_xyz, world_xyz,
            virtual_walls_xyz=walls, depth_layer=obj.get("depth_layer", 1),
        )
        if not cands:
            continue
        best = cands[0]
        gx, gy, gz = best.center_mm
        grasp_z = max(float(obj["max"][2]) - 25.0, gz + 15.0)
        app = np.array(best.approach_vec, dtype=np.float64)
        app /= np.linalg.norm(app) + 1e-9
        pre_pt = np.array([gx, gy, grasp_z]) - app * 130.0
        grasp_pt = np.array([gx, gy, grasp_z])

        q_above = solve_grasp_ik(tuple(pre_pt), best.yaw_deg, approach_vec=best.approach_vec)

        # 잡으려는 접근 방향(approach_vec)을 따라 직선(movel) 궤적 12구간 사전 계산
        descend_traj: list[list[float]] = []
        q_prev = q_above
        for step_i in range(1, 13):
            frac = step_i / 12.0
            pi = pre_pt + (grasp_pt - pre_pt) * frac
            q_i = solve_grasp_ik(tuple(pi), best.yaw_deg, q_prev, approach_vec=best.approach_vec)
            descend_traj.append(q_i)
            q_prev = q_i

        # 무더기에서 '가장 위/가장 노출된 객체' 판별용 상단 백분위(85%) 높이 및 상단 가림 점 수 계산
        z_top85 = float(np.percentile(obj_xyz[:, 2], 85))
        above_mask = (
            (np.hypot(world_xyz[:, 0] - cx, world_xyz[:, 1] - cy) <= 45.0)
            & (world_xyz[:, 2] > z_top85 + 15.0)
        )
        occluding_pts = int(np.count_nonzero(above_mask))

        tasks.append({
            "obj": obj,
            "obj_xyz": obj_xyz,
            "z_top85": z_top85,
            "occluding_pts": occluding_pts,
            "best": best,
            "q_above": q_above,
            "q_grasp": descend_traj[-1],
            "descend_traj": descend_traj,
        })
    # 무충돌 -> 상단 가림 없음 -> 가장 높은 상단면(z_top85) -> 파지 점수 순으로 최상단 노출 객체 우선 정렬
    tasks.sort(key=lambda t: (
        t["best"].collision_points == 0,
        t["occluding_pts"] < 15,
        t["z_top85"],
        t["best"].score,
    ), reverse=True)
    return world_xyz, world_rgb, home_q, tasks


class Grasp3DPreviewNode(Node):
    def __init__(self, world_xyz: np.ndarray, world_rgb: np.ndarray, home_q: list[float], tasks: list[dict]) -> None:
        super().__init__("grasp_3d_preview")
        self._home_q = home_q
        self._tasks = tasks
        self._task_idx = 0
        self._stage = 0  # 0: home, 1: above, 2: descend, 3: close, 4: lift
        self._stage_started = time.monotonic()
        self._lock = threading.Lock()

        cloud_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._cloud_pub = self.create_publisher(PointCloud2, "/world_3d_cloud", cloud_qos)
        self._joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self._marker_pub = self.create_publisher(MarkerArray, "/grasp_3d_markers", 10)

        self._cloud_pub.publish(make_pointcloud2(world_xyz, world_rgb, self.get_clock().now().to_msg()))
        self._all_candidates: list[dict] = []
        self._log_current()
        self.create_timer(0.05, self._tick)
        self.create_timer(0.25, self._publish_markers)

    def _log_current(self) -> None:
        if not self._tasks:
            self.get_logger().warning("파지 후보 객체가 없습니다.")
            return
        t = self._tasks[self._task_idx]
        o, b = t["obj"], t["best"]
        self.get_logger().info(
            f"[파지 테스트 {self._task_idx + 1}/{len(self._tasks)}] {o['label']} ({o['id']}) | "
            f"strategy={b.strategy} | center={b.center_mm} | yaw={b.yaw_deg}° | "
            f"open={b.open_width_mm}mm -> grasp={b.grasp_width_mm}mm | col={b.collision_points} | score={b.score}"
        )

    def _publish_markers(self) -> None:
        now = self.get_clock().now().to_msg()
        markers: list[Marker] = []
        for idx, t in enumerate(self._tasks):
            o, b = t["obj"], t["best"]
            active = idx == self._task_idx
            if not active:
                continue
            mx = o["max"]

            txt = Marker()
            txt.header.frame_id = "base_link"
            txt.header.stamp = now
            txt.ns = "labels"
            txt.id = 0
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = b.center_mm[0] / 1000.0
            txt.pose.position.y = b.center_mm[1] / 1000.0
            txt.pose.position.z = (mx[2] + 45.0) / 1000.0
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.038
            txt.color = ColorRGBA(r=0.2, g=1.0, b=0.4, a=1.0)
            txt.text = f"{o['label']} ({b.strategy}, col={b.collision_points})"
            markers.append(txt)

            rad = math.radians(b.yaw_deg)
            half = (b.open_width_mm * 0.5) / 1000.0
            cx, cy, cz = [v / 1000.0 for v in b.center_mm]
            dx, dy = math.cos(rad) * half, math.sin(rad) * half

            grip = Marker()
            grip.header.frame_id = "base_link"
            grip.header.stamp = now
            grip.ns = "grasp_pose"
            grip.id = 0
            grip.type = Marker.LINE_LIST
            grip.action = Marker.ADD
            grip.pose.orientation.w = 1.0
            grip.scale.x = 0.008
            grip.color = ColorRGBA(r=1.0, g=0.9, b=0.1, a=1.0) if b.collision_points == 0 else ColorRGBA(r=1.0, g=0.2, b=0.2, a=1.0)
            p_l = Point(x=cx - dx, y=cy - dy, z=cz)
            p_r = Point(x=cx + dx, y=cy + dy, z=cz)
            p_lt = Point(x=cx - dx, y=cy - dy, z=cz + 0.06)
            p_rt = Point(x=cx + dx, y=cy + dy, z=cz + 0.06)
            p_top = Point(x=cx, y=cy, z=cz + 0.12)
            grip.points = [p_l, p_r, p_l, p_lt, p_r, p_rt, Point(x=cx, y=cy, z=cz), p_top]
            markers.append(grip)

        for idx, cand in enumerate(getattr(self, "_all_candidates", [])):
            cx, cy, cz = [v / 1000.0 for v in cand["center_mm"]]
            app = np.array(cand["approach_vec"], dtype=np.float64)
            rad = math.radians(cand["yaw_deg"])
            closing = np.array([math.cos(rad), math.sin(rad), 0.0], dtype=np.float64)
            closing -= np.dot(closing, app) * app
            closing /= np.linalg.norm(closing) + 1e-9
            half = min(cand["width_mm"], 108.0) * 0.5 / 1000.0

            gm = Marker()
            gm.header.frame_id = "base_link"
            gm.header.stamp = now
            gm.ns = "graspnet_all"
            gm.id = idx
            gm.type = Marker.LINE_LIST
            gm.action = Marker.ADD
            gm.pose.orientation.w = 1.0
            gm.scale.x = 0.004 if cand["feasible"] else 0.0025
            gm.color = (
                ColorRGBA(r=0.1, g=0.9, b=0.45, a=0.75)
                if cand["feasible"]
                else ColorRGBA(r=0.9, g=0.25, b=0.25, a=0.35)
            )
            p_c = np.array([cx, cy, cz])
            p_l = p_c - closing * half
            p_r = p_c + closing * half
            p_lt = p_l - app * 0.045
            p_rt = p_r - app * 0.045
            p_top = p_c - app * 0.08
            gm.points = [
                _pt(*p_l), _pt(*p_r), _pt(*p_l), _pt(*p_lt), _pt(*p_r), _pt(*p_rt),
                _pt(*p_c), _pt(*p_top),
            ]
            markers.append(gm)

        self._marker_pub.publish(MarkerArray(markers=markers))

    def _tick(self) -> None:
        if not self._tasks:
            q_deg, finger_rad = self._home_q, 0.0
        else:
            t = self._tasks[self._task_idx]
            elapsed = time.monotonic() - self._stage_started
            durations = (0.7, 1.0, 0.9, 0.7, 0.9)
            dur = durations[self._stage]
            s = min(1.0, elapsed / dur)
            s = s * s * (3.0 - 2.0 * s)

            q_home, q_above, q_grasp = self._home_q, t["q_above"], t["q_grasp"]
            traj = t.get("descend_traj") or [q_grasp]
            if self._stage == 0:
                q_deg, finger_rad = q_home, -0.45
            elif self._stage == 1:
                q_deg = [a + (b - a) * s for a, b in zip(q_home, q_above)]
                finger_rad = -0.45
            elif self._stage == 2:
                f_idx = min(len(traj) - 1, int(s * (len(traj) - 1)))
                q_deg = traj[f_idx]
                finger_rad = -0.45
            elif self._stage == 3:
                q_deg = q_grasp
                finger_rad = -0.45 + 0.75 * s
            else:
                f_idx = max(0, len(traj) - 1 - int(s * (len(traj) - 1)))
                q_deg = traj[f_idx]
                finger_rad = 0.30

            if elapsed >= dur:
                self._stage = (self._stage + 1) % 5
                self._stage_started = time.monotonic()
                if self._stage == 0:
                    self._task_idx = (self._task_idx + 1) % len(self._tasks)
                    self._log_current()

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ARM_JOINTS + RG2_JOINTS
        msg.position = [math.radians(d) for d in q_deg] + [finger_rad] * len(RG2_JOINTS)
        self._joint_pub.publish(msg)


def main() -> int:
    parser = argparse.ArgumentParser(description="실물 3D 스캔 기반 RViz2 가상 파지 테스트")
    parser.add_argument("--npz", type=Path, default=DEFAULT_NPZ)
    parser.add_argument("--meta", type=Path, default=DEFAULT_META)
    parser.add_argument("--zones", type=Path, default=DEFAULT_ZONES)
    parser.add_argument("--xacro", type=Path, default=DEFAULT_XACRO)
    parser.add_argument("--rviz-config", type=Path, default=DEFAULT_RVIZ)
    parser.add_argument("--inbound-only", action="store_true", help="입고박스 주변 객체만 테스트")
    parser.add_argument("--graspnet", action="store_true", help="GraspNet 도커 서버(8091)로 다방향 6-DoF 파지 추론·시각화")
    parser.add_argument("--no-rviz", action="store_true")
    args = parser.parse_args()

    world_xyz, world_rgb, home_q, tasks = plan_all_saved_grasps(args.npz, args.meta, args.zones, args.inbound_only)
    all_candidates: list[dict] = []
    if args.graspnet:
        zones_cfg = yaml.safe_load(args.zones.read_text(encoding="utf-8"))
        ib = zones_cfg.get("zones", {}).get("inbound_box", {})
        xr, yr = ib.get("x_range", [36.1, 425.7]), ib.get("y_range", [-631.4, -341.3])
        floor_z = float(ib.get("floor_z_mm", -115.0))
        primary_task = tasks[0] if tasks else None
        primary_obj = primary_task["obj"] if primary_task else None
        target_center = tuple(float(v) for v in primary_obj["center"][:3]) if primary_obj else None
        target_label = str(primary_obj.get("label", "")) if primary_obj else ""

        # 박스 테두리/벽면(+15mm 안쪽)과 바닥(+10mm 위)을 제거하고, 탐지된 최상단 객체 클라우드가 있으면 우선 사용
        inb_mask = (
            (world_xyz[:, 0] >= xr[0] + 15.0) & (world_xyz[:, 0] <= xr[1] - 15.0)
            & (world_xyz[:, 1] >= yr[0] + 15.0) & (world_xyz[:, 1] <= yr[1] - 15.0)
            & (world_xyz[:, 2] >= floor_z + 10.0) & (world_xyz[:, 2] <= floor_z + 200.0)
        )
        if primary_task is not None and len(primary_task.get("obj_xyz", [])) >= 150:
            pts_for_net = primary_task["obj_xyz"]
        elif target_center is not None:
            obj_mask = inb_mask & (
                np.hypot(world_xyz[:, 0] - target_center[0], world_xyz[:, 1] - target_center[1]) <= 180.0
            )
            pts_for_net = world_xyz[obj_mask] if np.count_nonzero(obj_mask) >= 100 else (
                world_xyz[inb_mask] if np.count_nonzero(inb_mask) >= 100 else world_xyz
            )
        else:
            pts_for_net = world_xyz[inb_mask] if np.count_nonzero(inb_mask) >= 100 else world_xyz
        raw_grasps = query_graspnet_server(pts_for_net)
        all_candidates, best_g = select_best_graspnet_candidates(
            raw_grasps, world_xyz, build_virtual_wall_points(ib),
            max_tilt_deg=35.0, floor_z_mm=floor_z, target_center_mm=target_center,
            target_label=target_label,
        )
        # 빼빼로 등 납작한 박스는 GraspNet이 누운 후보만 낼 수 있으므로, 수직(<=35°) 후보가 없으면 탐지 객체 수직 중앙 파지 유지
        use_graspnet_best = (best_g is not None) and ("pepero" not in target_label.lower())
        print(
            f"[GraspNet] target={target_label or 'unknown'} center={target_center} "
            f"pts={len(pts_for_net)} raw={len(raw_grasps)} "
            f"feasible={sum(1 for c in all_candidates if c['feasible'])} "
            f"selected={'GraspNet' if use_graspnet_best else 'DetectedObject_VerticalCenter'}",
            flush=True,
        )
        if use_graspnet_best and best_g is not None:
            app = np.array(best_g["approach_vec"], dtype=np.float64)
            grasp_pt = np.array(best_g["center_mm"], dtype=np.float64)
            pre_pt = grasp_pt - app * 130.0
            q_above = solve_grasp_ik(tuple(pre_pt), best_g["yaw_deg"], approach_vec=best_g["approach_vec"])
            descend_traj, q_prev = [], q_above
            for step_i in range(1, 13):
                pi = pre_pt + (grasp_pt - pre_pt) * (step_i / 12.0)
                q_i = solve_grasp_ik(tuple(pi), best_g["yaw_deg"], q_prev, approach_vec=best_g["approach_vec"])
                descend_traj.append(q_i)
                q_prev = q_i
            from store_vision.core.grasp_3d import GraspCandidate3D
            best_cand = GraspCandidate3D(
                center_mm=tuple(round(v, 1) for v in best_g["center_mm"]),
                yaw_deg=round(best_g["yaw_deg"], 1),
                tilt_deg=best_g["tilt_deg"],
                approach_vec=tuple(round(v, 3) for v in best_g["approach_vec"]),
                open_width_mm=min(best_g["width_mm"] + 15.0, 108.0),
                grasp_width_mm=max(0.0, best_g["width_mm"] - 5.0),
                grasp_force_n=18.0,
                collision_points=best_g["cols"],
                strategy=f"GraspNet(raw={best_g['score']})",
                score=best_g["final_score"],
            )
            tasks = [{
                "obj": {
                    "id": "graspnet_best",
                    "label": "GraspNet_Best",
                    "min": [best_g["center_mm"][0] - 30, best_g["center_mm"][1] - 30, best_g["center_mm"][2] - 30],
                    "max": [best_g["center_mm"][0] + 30, best_g["center_mm"][1] + 30, best_g["center_mm"][2] + 30],
                },
                "best": best_cand,
                "q_above": q_above,
                "q_grasp": descend_traj[-1],
                "descend_traj": descend_traj,
            }]
    urdf_xml = subprocess.check_output(["xacro", str(args.xacro)], text=True)

    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False, encoding="utf-8") as tmp:
        yaml.safe_dump({"robot_state_publisher": {"ros__parameters": {"robot_description": urdf_xml}}}, tmp, allow_unicode=True)
        params_path = tmp.name
    rviz_cfg_path = build_rviz_config(args.rviz_config)

    procs: list[subprocess.Popen] = []
    try:
        procs.append(subprocess.Popen(["ros2", "run", "robot_state_publisher", "robot_state_publisher", "--ros-args", "--params-file", params_path]))
        if not args.no_rviz:
            import os
            rviz_env = os.environ.copy()
            # OpenCV(cv2) import 시 설정되는 QT_QPA_PLATFORM_PLUGIN_PATH가 rviz2 Qt와 충돌하는 것을 방지
            rviz_env.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)
            rviz_env.pop("QT_QPA_FONTDIR", None)
            procs.append(subprocess.Popen(["rviz2", "-d", rviz_cfg_path], env=rviz_env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))

        rclpy.init()
        node = Grasp3DPreviewNode(world_xyz, world_rgb, home_q, tasks)
        node._all_candidates = all_candidates
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    finally:
        for p in procs:
            p.terminate()
        Path(params_path).unlink(missing_ok=True)
        Path(rviz_cfg_path).unlink(missing_ok=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
