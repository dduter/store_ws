#!/usr/bin/env python3
"""RViz2에서 다각도(3-View) scan_pose 로봇팔 자세와 매장 구역·카메라 시야를 검토하기 위한 프리뷰 스크립트.

사용 예:
  source /opt/ros/jazzy/setup.bash
  source /home/ms-04/cobot2_ws/install/setup.bash
  python3 /home/ms-04/store_ws/scripts/preview_scan_poses.py
  python3 /home/ms-04/store_ws/scripts/preview_scan_poses.py --interactive
"""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
RG2_JOINTS = [
    "rg2_finger_joint",
    "rg2_left_inner_knuckle_joint",
    "rg2_left_inner_finger_joint",
    "rg2_right_outer_knuckle_joint",
    "rg2_right_inner_knuckle_joint",
    "rg2_right_inner_finger_joint",
]

DEFAULT_XACRO = Path("/home/ms-04/cobot2_ws/src/m0609_rg2_bringup/urdf/m0609_with_rg2_camera.urdf.xacro")
DEFAULT_RVIZ = Path("/home/ms-04/cobot2_ws/src/m0609_rg2_bringup/rviz/default.rviz")
DEFAULT_ZONES = Path("/home/ms-04/store_ws/config/workspace_zones.yaml")

_MARKER_DISPLAY_BLOCK = """    - Class: rviz_default_plugins/MarkerArray
      Enabled: true
      Name: StoreZonesAndFOV
      Namespaces:
        camera_fov: true
        zones: true
      Topic:
        Depth: 5
        Durability Policy: Volatile
        History Policy: Keep Last
        Reliability Policy: Reliable
        Value: /visualization_marker_array
      Value: true
"""


def build_rviz_config(base_rviz: Path) -> str:
    """default.rviz에 StoreZonesAndFOV MarkerArray 디스플레이를 추가한 임시 설정을 만든다."""
    data = yaml.safe_load(base_rviz.read_text(encoding="utf-8")) if base_rviz.is_file() else {}
    displays = data.setdefault("Visualization Manager", {}).setdefault("Displays", [])
    if not any(isinstance(d, dict) and d.get("Name") == "StoreZonesAndFOV" for d in displays):
        displays.append({
            "Class": "rviz_default_plugins/MarkerArray",
            "Enabled": True,
            "Name": "StoreZonesAndFOV",
            "Namespaces": {"camera_fov": True, "zones": True},
            "Topic": {
                "Depth": 5,
                "Durability Policy": "Volatile",
                "History Policy": "Keep Last",
                "Reliability Policy": "Reliable",
                "Value": "/visualization_marker_array",
            },
            "Value": True,
        })
    with tempfile.NamedTemporaryFile("w", suffix=".rviz", delete=False, encoding="utf-8") as tmp:
        yaml.safe_dump(data, tmp, allow_unicode=True, sort_keys=False)
        return tmp.name


def load_zones_and_views(zones_path: Path, zone_mode: str = "inbound") -> tuple[dict, list[tuple[str, list[float]]]]:
    """workspace_zones.yaml에서 구역 정보와 3-View 스캔 포즈 목록을 반환한다."""
    data = yaml.safe_load(zones_path.read_text(encoding="utf-8"))
    poses = data["poses"]
    safety = data.get("safety", {})
    j6_min = max(-175.0, float(safety.get("j6_min_deg", -170.0)))
    j6_max = min(175.0, float(safety.get("j6_max_deg", 170.0)))

    if zone_mode == "global":
        raw_views = poses.get("scan_global_multiview_joint_deg") or [poses["scan_pose_joint_deg"]]
        zone_label = "전체스윕"
    elif zone_mode == "inbound":
        raw_views = poses.get("scan_inbound_multiview_joint_deg") or [poses["scan_inbound_pose_joint_deg"]]
        zone_label = "입고박스"
    else:
        raw_views = poses.get("scan_multiview_joint_deg") or [poses["scan_pose_joint_deg"]]
        zone_label = "진열대"

    views: list[tuple[str, list[float]]] = []
    max_n = 15 if zone_mode == "global" else 3
    global_names = ["결제", "입고", "폐기", "뒤집기", "진열"]
    for idx, q in enumerate(raw_views[:max_n], start=1):
        joints = [float(v) for v in q]
        joints[5] = max(j6_min, min(j6_max, joints[5]))
        if zone_mode == "global" and len(raw_views) >= 15:
            z_name = global_names[(idx - 1) // 3]
            sub_idx = ((idx - 1) % 3) + 1
            views.append((f"[전체 {idx}/{min(max_n, len(raw_views))} · {z_name} {sub_idx}/3]", joints))
        else:
            views.append((f"[{zone_label} {idx}/{min(max_n, len(raw_views))}]", joints))
    return data.get("zones", {}), views


def _rgba(r: float, g: float, b: float, a: float) -> ColorRGBA:
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def _pt(x_m: float, y_m: float, z_m: float) -> Point:
    return Point(x=float(x_m), y=float(y_m), z=float(z_m))


def _box_marker(
    mid: int, ns: str, frame: str,
    cx_mm: float, cy_mm: float, cz_mm: float,
    sx_mm: float, sy_mm: float, sz_mm: float,
    color: ColorRGBA, mtype: int = Marker.CUBE,
) -> Marker:
    m = Marker()
    m.header.frame_id = frame
    m.ns = ns
    m.id = mid
    m.type = mtype
    m.action = Marker.ADD
    m.pose.position.x = cx_mm / 1000.0
    m.pose.position.y = cy_mm / 1000.0
    m.pose.position.z = cz_mm / 1000.0
    m.pose.orientation.w = 1.0
    m.scale.x = sx_mm / 1000.0
    m.scale.y = sy_mm / 1000.0
    m.scale.z = sz_mm / 1000.0
    m.color = color
    return m


def _text_marker(mid: int, ns: str, frame: str, x_mm: float, y_mm: float, z_mm: float, text: str, color: ColorRGBA) -> Marker:
    m = Marker()
    m.header.frame_id = frame
    m.ns = ns
    m.id = mid
    m.type = Marker.TEXT_VIEW_FACING
    m.action = Marker.ADD
    m.pose.position.x = x_mm / 1000.0
    m.pose.position.y = y_mm / 1000.0
    m.pose.position.z = z_mm / 1000.0
    m.pose.orientation.w = 1.0
    m.scale.z = 0.045
    m.color = color
    m.text = text
    return m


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
_T_TOOL0_CAM = (
    _urdf_tf([-0.002, 0.0, -0.01], [0.0, -1.5708, 1.5708])
    @ _urdf_tf([0.0, -0.015, 0.05], [3.1416, 3.1416, 1.5708])
    @ _urdf_tf([0.0106, 0.0175, 0.0125], [0.0, 0.0, 0.0])
    @ _urdf_tf([0.0, 0.0, 0.0], [-1.5707963268, 0.0, -1.5707963268])
)


def fk_camera_base(joints_deg: list[float]) -> np.ndarray:
    """현재 관절각(deg)으로부터 base_link -> camera_depth_optical_frame(m) 변환을 계산한다."""
    t = np.eye(4, dtype=np.float64)
    for fi, q_rad in zip(_FIXED_LINKS, np.deg2rad(joints_deg)):
        rz = np.eye(4, dtype=np.float64)
        c, s = math.cos(q_rad), math.sin(q_rad)
        rz[0, 0], rz[0, 1], rz[1, 0], rz[1, 1] = c, -s, s, c
        t = t @ fi @ rz
    return t @ _T_6_TOOL0 @ _T_TOOL0_CAM


def build_fov_footprint_markers(joints_deg: list[float]) -> list[Marker]:
    """카메라 FOV가 작업대 바닥(z=0.005m)에 투영하는 촬영 영역 마커를 생성한다."""
    t_b2c = fk_camera_base(joints_deg)
    cam_pos = t_b2c[:3, 3]
    rot = t_b2c[:3, :3]
    hx = math.tan(math.radians(34.5))
    hy = math.tan(math.radians(21.0))
    rays_cam = [
        np.array([-hx, -hy, 1.0]),
        np.array([hx, -hy, 1.0]),
        np.array([hx, hy, 1.0]),
        np.array([-hx, hy, 1.0]),
    ]
    hits: list[Point] = []
    z_plane = 0.008
    for rc in rays_cam:
        rw = rot @ rc
        if rw[2] < -0.05:
            scale = (z_plane - cam_pos[2]) / rw[2]
            if 0.05 < scale < 2.5:
                hp = cam_pos + scale * rw
                hits.append(_pt(hp[0], hp[1], z_plane))

    out: list[Marker] = []
    if len(hits) == 4:
        poly = Marker()
        poly.header.frame_id = "base_link"
        poly.ns = "camera_fov"
        poly.id = 10
        poly.type = Marker.LINE_STRIP
        poly.action = Marker.ADD
        poly.pose.orientation.w = 1.0
        poly.scale.x = 0.012
        poly.color = _rgba(1.0, 0.95, 0.1, 1.0)
        poly.points = [*hits, hits[0]]
        out.append(poly)

        fill = Marker()
        fill.header.frame_id = "base_link"
        fill.ns = "camera_fov"
        fill.id = 11
        fill.type = Marker.TRIANGLE_LIST
        fill.action = Marker.ADD
        fill.pose.orientation.w = 1.0
        fill.scale.x = fill.scale.y = fill.scale.z = 1.0
        fill.color = _rgba(1.0, 0.92, 0.15, 0.22)
        fill.points = [hits[0], hits[1], hits[2], hits[0], hits[2], hits[3]]
        out.append(fill)
    return out


def build_zone_markers(zones: dict) -> list[Marker]:
    """매장 구역(입고·폐기·결제·뒤집기·진열대·버퍼)과 카메라 FOV 마커를 생성한다."""
    markers: list[Marker] = []
    mid = 1

    # 1) 입고박스 (inbound_box)
    ib = zones.get("inbound_box", {})
    xr, yr = ib.get("x_range", [36.1, 425.7]), ib.get("y_range", [-631.4, -341.3])
    fz = float(ib.get("floor_z_mm", -115.0))
    markers.append(_box_marker(
        mid, "zones", "base_link",
        (xr[0] + xr[1]) / 2, (yr[0] + yr[1]) / 2, fz / 2,
        xr[1] - xr[0], yr[1] - yr[0], max(abs(fz), 40.0),
        _rgba(0.1, 0.85, 0.45, 0.30),
    ))
    mid += 1
    markers.append(_text_marker(mid, "zones", "base_link", (xr[0] + xr[1]) / 2, (yr[0] + yr[1]) / 2, 45.0, "Inbound Box", _rgba(0.3, 1.0, 0.6, 1.0)))
    mid += 1

    # 2) 폐기박스 (disposal: 입고박스와 동일 크기 389.6 x 290.1 mm, 중심 [520, -430] 인근)
    ib_w, ib_h, ib_z = xr[1] - xr[0], yr[1] - yr[0], max(abs(fz), 40.0)
    markers.append(_box_marker(mid, "zones", "base_link", 620.0, -486.0, fz / 2, ib_w, ib_h, ib_z, _rgba(0.95, 0.25, 0.25, 0.35)))
    mid += 1
    markers.append(_text_marker(mid, "zones", "base_link", 620.0, -486.0, 50.0, "Disposal", _rgba(1.0, 0.4, 0.4, 1.0)))
    mid += 1

    # 3) 결제박스 (checkout: 기본 [-69.8, -477.4, -40])
    markers.append(_box_marker(mid, "zones", "base_link", -69.8, -477.4, -40.0, 180.0, 240.0, 100.0, _rgba(0.7, 0.35, 0.95, 0.35)))
    mid += 1
    markers.append(_text_marker(mid, "zones", "base_link", -69.8, -477.4, 45.0, "Checkout", _rgba(0.85, 0.55, 1.0, 1.0)))
    mid += 1

    # 4) 물체 뒤집는 곳 (flip_zone)
    fz_pose = zones.get("flip_zone", [275.1, 0.1, 15.0, 0.0])
    markers.append(_box_marker(mid, "zones", "base_link", fz_pose[0], fz_pose[1], fz_pose[2], 110.0, 110.0, 20.0, _rgba(0.1, 0.9, 0.95, 0.45), Marker.CYLINDER))
    mid += 1
    markers.append(_text_marker(mid, "zones", "base_link", fz_pose[0], fz_pose[1], fz_pose[2] + 50.0, "Flip Zone", _rgba(0.2, 0.95, 1.0, 1.0)))
    mid += 1

    # 5) 진열대 전체 (display_area) + 1~3단 슬롯
    da = zones.get("display_area", {})
    dxr, dyr = da.get("x_range", [340.0, 720.0]), da.get("y_range", [-230.0, 250.0])
    markers.append(_box_marker(mid, "zones", "base_link", (dxr[0] + dxr[1]) / 2, (dyr[0] + dyr[1]) / 2, 2.0, dxr[1] - dxr[0], dyr[1] - dyr[0], 6.0, _rgba(0.2, 0.55, 1.0, 0.22)))
    mid += 1
    markers.append(_text_marker(mid, "zones", "base_link", (dxr[0] + dxr[1]) / 2, dyr[1] + 35.0, 25.0, "Display Area", _rgba(0.4, 0.75, 1.0, 1.0)))
    mid += 1

    tiers = zones.get("display_tiers", {})
    tier_colors = {"tier_1": (1.0, 0.85, 0.2), "tier_2": (1.0, 0.55, 0.15), "tier_3": (1.0, 0.3, 0.55)}
    for tname, slots in tiers.items():
        r, g, b = tier_colors.get(tname, (1.0, 0.8, 0.2))
        for idx, pose in enumerate(slots):
            markers.append(_box_marker(mid, "zones", "base_link", pose[0], pose[1], pose[2], 55.0, 55.0, 24.0, _rgba(r, g, b, 0.75)))
            mid += 1
            if idx == 0:
                markers.append(_text_marker(mid, "zones", "base_link", pose[0], pose[1], pose[2] + 45.0, tname.upper(), _rgba(r, g, b, 1.0)))
                mid += 1

    # 6) 버퍼 슬롯
    for pose in zones.get("buffer_slots", []):
        markers.append(_box_marker(mid, "zones", "base_link", pose[0], pose[1], pose[2], 50.0, 50.0, 15.0, _rgba(0.65, 0.7, 0.8, 0.5), Marker.CYLINDER))
        mid += 1

    # 7) 카메라 D435 시선 및 FOV 프러스텀 (camera_depth_optical_frame 기준 +Z 전방)
    fov_m = Marker()
    fov_m.header.frame_id = "camera_depth_optical_frame"
    fov_m.ns = "camera_fov"
    fov_m.id = 1
    fov_m.type = Marker.LINE_LIST
    fov_m.action = Marker.ADD
    fov_m.pose.orientation.w = 1.0
    fov_m.scale.x = 0.008
    fov_m.color = _rgba(1.0, 0.92, 0.15, 0.95)
    dist = 0.65
    hx = dist * math.tan(math.radians(34.5))  # ~69° HFOV
    hy = dist * math.tan(math.radians(21.0))  # ~42° VFOV
    o = _pt(0, 0, 0)
    c1, c2, c3, c4 = _pt(-hx, -hy, dist), _pt(hx, -hy, dist), _pt(hx, hy, dist), _pt(-hx, hy, dist)
    fov_m.points = [o, c1, o, c2, o, c3, o, c4, c1, c2, c2, c3, c3, c4, c4, c1, o, _pt(0, 0, dist)]
    markers.append(fov_m)

    fov_cone = Marker()
    fov_cone.header.frame_id = "camera_depth_optical_frame"
    fov_cone.ns = "camera_fov"
    fov_cone.id = 2
    fov_cone.type = Marker.TRIANGLE_LIST
    fov_cone.action = Marker.ADD
    fov_cone.pose.orientation.w = 1.0
    fov_cone.scale.x = fov_cone.scale.y = fov_cone.scale.z = 1.0
    fov_cone.color = _rgba(1.0, 0.92, 0.15, 0.12)
    fov_cone.points = [o, c1, c2, o, c2, c3, o, c3, c4, o, c4, c1]
    markers.append(fov_cone)

    return markers


class ScanPosePreviewNode(Node):
    def __init__(
        self,
        zones: dict,
        views: list[tuple[str, list[float]]],
        interval_sec: float,
        interactive: bool,
        speed_deg_s: float = 45.0,
    ) -> None:
        super().__init__("scan_pose_preview")
        self._views = views
        self._hold_sec = max(0.3, float(interval_sec))
        self._speed_deg_s = max(5.0, float(speed_deg_s))
        self._move_sec = 0.85
        self._interactive = interactive
        self._idx = 0
        self._prev_idx = 0
        self._phase = "hold"
        self._phase_started = time.monotonic()
        self._lock = threading.Lock()
        self._pub = self.create_publisher(JointState, "/joint_states", 10)
        self._marker_pub = self.create_publisher(MarkerArray, "/visualization_marker_array", 10)
        self._zone_markers = build_zone_markers(zones)
        self._print_current()
        self.create_timer(0.05, self._tick)
        self.create_timer(0.1, self._publish_markers)

    def _print_current(self) -> None:
        label, degs = self._views[self._idx]
        formatted = [round(v, 2) for v in degs]
        self.get_logger().info(f"스냅 정지: {label} | joints_deg={formatted}")

    def set_view(self, idx: int) -> None:
        with self._lock:
            self._prev_idx = self._idx
            self._idx = idx % len(self._views)
            self._phase = "hold"
            self._phase_started = time.monotonic()
            self._print_current()

    def next_view(self) -> None:
        with self._lock:
            self._prev_idx = self._idx
            self._idx = (self._idx + 1) % len(self._views)
            self._phase = "hold"
            self._phase_started = time.monotonic()
            self._print_current()

    def _publish_markers(self) -> None:
        now = self.get_clock().now().to_msg()
        with self._lock:
            degs = list(getattr(self, "_current_degs", self._views[self._idx][1]))
        all_markers = list(self._zone_markers) + build_fov_footprint_markers(degs)
        for m in all_markers:
            m.header.stamp = now
        self._marker_pub.publish(MarkerArray(markers=all_markers))

    def _tick(self) -> None:
        now = time.monotonic()
        with self._lock:
            if not self._interactive and len(self._views) > 1:
                elapsed = now - self._phase_started
                if self._phase == "hold" and elapsed >= self._hold_sec:
                    self._prev_idx = self._idx
                    self._idx = (self._idx + 1) % len(self._views)
                    q0 = self._views[self._prev_idx][1]
                    q1 = self._views[self._idx][1]
                    max_delta = max(abs(b - a) for a, b in zip(q0, q1))
                    # 실기 조인트 속도(deg/s) + 가감속 여유(1.2x) 반영
                    self._move_sec = max(0.35, (max_delta / self._speed_deg_s) * 1.2)
                    self._phase = "move"
                    self._phase_started = now
                    elapsed = 0.0
                if self._phase == "move":
                    t = min(1.0, elapsed / self._move_sec)
                    # smoothstep 보간으로 가감속 표현
                    s = t * t * (3.0 - 2.0 * t)
                    q0 = self._views[self._prev_idx][1]
                    q1 = self._views[self._idx][1]
                    degs = [a + (b - a) * s for a, b in zip(q0, q1)]
                    if t >= 1.0:
                        self._phase = "hold"
                        self._phase_started = now
                        self._print_current()
                else:
                    degs = self._views[self._idx][1]
            else:
                degs = self._views[self._idx][1]
            self._current_degs = list(degs)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ARM_JOINTS + RG2_JOINTS
        msg.position = [math.radians(d) for d in degs] + [0.0] * len(RG2_JOINTS)
        self._pub.publish(msg)


def main() -> int:
    parser = argparse.ArgumentParser(description="RViz2 다각도 scan_pose 및 구역 프리뷰")
    parser.add_argument("--zones", type=Path, default=DEFAULT_ZONES)
    parser.add_argument("--xacro", type=Path, default=DEFAULT_XACRO)
    parser.add_argument("--rviz-config", type=Path, default=DEFAULT_RVIZ)
    parser.add_argument("--zone", choices=["global", "inbound", "display"], default="global", help="미리 볼 스캔 구역")
    parser.add_argument("--interval", type=float, default=0.5, help="스냅 정지 대기(초)")
    parser.add_argument("--speed", type=float, default=45.0, help="시뮬레이션 조인트 속도(deg/s)")
    parser.add_argument("--interactive", action="store_true", help="터미널 입력(1/2/3/Enter)으로 수동 전환")
    parser.add_argument("--no-rviz", action="store_true", help="RViz2 프로세스 없이 joint_states만 퍼블리시")
    args = parser.parse_args()

    zones, views = load_zones_and_views(args.zones, args.zone)
    urdf_xml = subprocess.check_output(["xacro", str(args.xacro)], text=True)

    procs: list[subprocess.Popen] = []
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False, encoding="utf-8") as tmp:
        yaml.safe_dump(
            {"robot_state_publisher": {"ros__parameters": {"robot_description": urdf_xml}}},
            tmp,
            allow_unicode=True,
        )
        params_path = tmp.name
    rviz_cfg_path = build_rviz_config(args.rviz_config)

    try:
        rsp_cmd = [
            "ros2", "run", "robot_state_publisher", "robot_state_publisher",
            "--ros-args", "--params-file", params_path,
        ]
        procs.append(subprocess.Popen(rsp_cmd))

        if not args.no_rviz:
            procs.append(subprocess.Popen(["rviz2", "-d", rviz_cfg_path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))

        rclpy.init()
        node = ScanPosePreviewNode(zones, views, args.interval, args.interactive, speed_deg_s=args.speed)

        if args.interactive:
            def _input_loop():
                print("명령: [1/2/3] 뷰 선택, [Enter] 다음 뷰, [q] 종료", flush=True)
                while rclpy.ok():
                    line = sys.stdin.readline()
                    if not line:
                        break
                    cmd = line.strip().lower()
                    if cmd == "q":
                        rclpy.shutdown()
                        break
                    if cmd in ("1", "2", "3") and int(cmd) <= len(views):
                        node.set_view(int(cmd) - 1)
                    else:
                        node.next_view()

            threading.Thread(target=_input_loop, daemon=True).start()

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
