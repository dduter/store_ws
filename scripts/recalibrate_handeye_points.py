#!/usr/bin/env python3
"""실측 기준점(4~6개 이상)으로 T_gripper2camera.npy를 6자유도(SVD/Kabsch) 재보정하는 대화형 스크립트.

특징:
  - 로봇을 자동으로 이동시키지 않으며(읽기 전용), 카메라 영상과 GetCurrentPosx만 조회합니다.
  - 여러 스캔 자세(예: scan_flip_pose, scan_inbound_pose, scan_pose)에서 찍은 점을 한꺼번에 결합해
    그리퍼 좌표계 기준 p_gripper_true = T_gripper2camera @ p_cam 6자유도 변환을 1회 계산합니다.
  - 기존 T_gripper2camera.npy와 신규(6-DOF R+t / 평행이동 t-only) 오차를 점별로 비교 표시하고,
    저장 시 기존 파일을 자동으로 .bak.<timestamp>로 백업합니다.

실행 예:
  source /opt/ros/jazzy/setup.bash
  source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
  source /home/yongsoo/store_ws/install/setup.bash
  ROS_DOMAIN_ID=40 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    python3 /home/yongsoo/store_ws/scripts/recalibrate_handeye_points.py
"""

from __future__ import annotations

import json
import shutil
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

CALIB_PATH = Path('/home/yongsoo/store_ws/config/calibration/T_gripper2camera.npy')
POINTS_DUMP_PATH = Path('/tmp/handeye_calib_points.json')


def pose_6d_to_matrix(pose_6d) -> np.ndarray:
    pose = np.asarray(pose_6d, dtype=np.float64)
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = Rotation.from_euler('ZYZ', pose[3:], degrees=True).as_matrix()
    mat[:3, 3] = pose[:3]
    return mat


def solve_rigid_kabsch(src_pts: np.ndarray, dst_pts: np.ndarray) -> np.ndarray:
    """src_pts (N,3) -> dst_pts (N,3) 최소자승 강체 변환(det(R)=+1) 4x4 행렬을 구한다."""
    src_mean = src_pts.mean(axis=0)
    dst_mean = dst_pts.mean(axis=0)
    src_c = src_pts - src_mean
    dst_c = dst_pts - dst_mean
    H = src_c.T @ dst_c
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1.0
        R = Vt.T @ U.T
    t = dst_mean - R @ src_mean
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def solve_translation_only(src_pts: np.ndarray, dst_pts: np.ndarray, R_fixed: np.ndarray) -> np.ndarray:
    """회전 행렬 R_fixed를 유지하고 최적 평행이동 t만 구한다."""
    rotated = (R_fixed @ src_pts.T).T
    t = (dst_pts - rotated).mean(axis=0)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R_fixed
    T[:3, 3] = t
    return T


def eval_transform(records: list[dict], T_g2c: np.ndarray) -> tuple[float, float, list[np.ndarray]]:
    """각 기준점의 베이스 좌표 예측 오차(pred - true, mm)와 RMS/최대 오차를 계산한다."""
    errs = []
    for rec in records:
        T_b2g = pose_6d_to_matrix(rec['scan_pose_6d'])
        p_cam = np.array([*rec['p_cam_mm'], 1.0], dtype=np.float64)
        p_pred = (T_b2g @ T_g2c @ p_cam)[:3]
        p_true = np.asarray(rec['p_base_true_mm'], dtype=np.float64)
        errs.append(p_pred - p_true)
    norms = [float(np.linalg.norm(e)) for e in errs]
    rms = float(np.sqrt(np.mean([n * n for n in norms]))) if norms else 0.0
    max_e = max(norms) if norms else 0.0
    return rms, max_e, errs


def image_msg_to_numpy(msg) -> np.ndarray:
    h, w = int(msg.height), int(msg.width)
    enc = msg.encoding.lower()
    if enc in ('bgr8', 'rgb8'):
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(h, w, 3)
        return arr[:, :, ::-1].copy() if enc == 'rgb8' else arr.copy()
    if enc in ('16uc1', 'mono16'):
        return np.frombuffer(msg.data, dtype=np.uint16).reshape(h, w).copy()
    if enc == '32fc1':
        arr = np.frombuffer(msg.data, dtype=np.float32).reshape(h, w)
        return (arr * 1000.0).copy()
    raise ValueError(f'지원하지 않는 이미지 인코딩: {msg.encoding}')


class HandEyeCollector:
    def __init__(self, robot_id: str = 'dsr01') -> None:
        import rclpy
        from dsr_msgs2.srv import GetCurrentPosx
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image

        self._rclpy = rclpy
        self._GetCurrentPosx = GetCurrentPosx
        self._lock = threading.Lock()
        self._color: np.ndarray | None = None
        self._depth: np.ndarray | None = None
        self._intrinsics: tuple[float, float, float, float] | None = None

        rclpy.init()
        self.node = Node('handeye_point_recalibrator')
        self.node.create_subscription(
            Image, '/camera/color/image_raw', self._on_color, qos_profile_sensor_data,
        )
        self.node.create_subscription(
            Image, '/camera/aligned_depth_to_color/image_raw', self._on_depth, qos_profile_sensor_data,
        )
        self.node.create_subscription(
            CameraInfo, '/camera/color/camera_info', self._on_info, qos_profile_sensor_data,
        )

        self._pose_clients = [
            self.node.create_client(
                GetCurrentPosx, f'/{robot_id}/dsr_controller2/aux_control/get_current_posx',
            ),
            self.node.create_client(
                GetCurrentPosx, f'/{robot_id}/aux_control/get_current_posx',
            ),
        ]

        self._executor = MultiThreadedExecutor(num_threads=2)
        self._executor.add_node(self.node)
        self._spin_thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin_thread.start()

    def _on_color(self, msg) -> None:
        try:
            img = image_msg_to_numpy(msg)
        except Exception:
            return
        with self._lock:
            self._color = img

    def _on_depth(self, msg) -> None:
        try:
            img = image_msg_to_numpy(msg)
        except Exception:
            return
        with self._lock:
            self._depth = img

    def _on_info(self, msg) -> None:
        fx, fy, cx, cy = float(msg.k[0]), float(msg.k[4]), float(msg.k[2]), float(msg.k[5])
        if fx > 0 and fy > 0:
            with self._lock:
                self._intrinsics = (fx, fy, cx, cy)

    def wait_camera_ready(self, timeout_sec: float = 10.0) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            with self._lock:
                if self._color is not None and self._depth is not None and self._intrinsics is not None:
                    return True
            time.sleep(0.05)
        return False

    def snapshot_camera(self) -> tuple[np.ndarray, np.ndarray, tuple[float, float, float, float]]:
        with self._lock:
            assert self._color is not None and self._depth is not None and self._intrinsics is not None
            return self._color.copy(), self._depth.copy(), self._intrinsics

    def get_robot_pose_6d(self, timeout_sec: float = 3.0) -> list[float]:
        client = None
        for cand in self._pose_clients:
            if cand.wait_for_service(timeout_sec=1.0):
                client = cand
                break
        if client is None:
            raise RuntimeError('두산 GetCurrentPosx 서비스를 찾을 수 없습니다. (dsr_bringup2 실행 여부 확인)')
        event = threading.Event()
        future = client.call_async(self._GetCurrentPosx.Request(ref=0))
        future.add_done_callback(lambda _: event.set())
        if not event.wait(timeout_sec):
            raise RuntimeError('GetCurrentPosx 응답 시간 초과')
        res = future.result()
        if not res.success or not res.task_pos_info:
            raise RuntimeError('GetCurrentPosx 호출 실패')
        return [float(v) for v in res.task_pos_info[0].data[:6]]

    def close(self) -> None:
        try:
            self._executor.shutdown()
            self.node.destroy_node()
            self._rclpy.shutdown()
        except Exception:
            pass


def sample_depth_mm(depth: np.ndarray, u: int, v: int, half: int = 3) -> float | None:
    h, w = depth.shape[:2]
    patch = depth[max(0, v - half):min(h, v + half + 1), max(0, u - half):min(w, u + half + 1)]
    valid = patch[np.isfinite(patch) & (patch > 0)]
    if not valid.size:
        return None
    return float(np.median(valid))


CORNER_LABELS = ['좌상', '우상', '우하', '좌하']
CORNER_ASCII = ['TL', 'TR', 'BR', 'BL']
PLANNED_VIEWS = [
    ('flip_zone', '플립존 (4점)'),
    ('inbound_box', '입고상자 (4점)'),
    ('tier_2', '2단 진열대 (4점)'),
    ('tier_3', '3단 진열대 (4점)'),
]


def live_preview_and_capture(
    collector: HandEyeCollector,
    view_name: str,
    view_label: str,
) -> tuple[np.ndarray, np.ndarray, tuple[float, float, float, float], list[float]] | None:
    """실시간 RealSense 화면을 보면서 로봇 촬영 자세를 맞춘 뒤 Space/Enter로 정지 촬영한다."""
    win = f'LIVE Preview - {view_name} (Space/Enter: capture, s/Esc: skip)'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1120, 630)
    print(f'  [실시간 미리보기] "{view_label}" 화면을 보며 로봇을 맞춘 뒤, 창에서 Space/Enter를 누르세요 (건너뛰기: s/Esc).')
    captured = None
    while True:
        color, depth, intrinsics = collector.snapshot_camera()
        canvas = color.copy()
        cv2.putText(
            canvas,
            f'LIVE {view_name} | Move robot so all 4 marks fit | Space/Enter: CAPTURE | s: skip',
            (16, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 255, 0), 2, cv2.LINE_AA,
        )
        cv2.imshow(win, canvas)
        key = cv2.waitKey(30) & 0xFF
        if key in (13, 32):  # Enter or Space -> freeze current frame + robot pose
            scan_pose = collector.get_robot_pose_6d()
            color, depth, intrinsics = collector.snapshot_camera()
            captured = (color, depth, intrinsics, scan_pose)
            break
        if key in (ord('s'), 27, ord('q')):
            break
    cv2.destroyWindow(win)
    return captured


def click_points_on_image(
    color: np.ndarray,
    depth: np.ndarray,
    intrinsics: tuple[float, float, float, float],
    start_id: int,
    view_name: str,
    view_label: str,
    target_count: int = 4,
) -> tuple[list[dict], np.ndarray, bool]:
    fx, fy, cx, cy = intrinsics
    picked: list[dict] = []
    recapture = False
    win = f'HandEye Calib - {view_name} (LeftClick: add, RightClick/u: undo, r: recapture, Enter/Space: done)'

    def render() -> np.ndarray:
        canvas = color.copy()
        next_idx = len(picked)
        if next_idx < target_count:
            next_corner = CORNER_ASCII[next_idx] if next_idx < len(CORNER_ASCII) else f'P{next_idx + 1}'
            guide = f'{view_name} | Next: {next_corner} ({next_idx + 1}/{target_count}) | r: recapture | RightClick/u: undo'
        else:
            guide = f'{view_name} | {len(picked)}/{target_count} DONE -> Enter/Space! (r: recapture, u: undo)'
        cv2.putText(
            canvas, guide,
            (16, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 255, 255), 2, cv2.LINE_AA,
        )
        for item in picked:
            u, v = item['uv']
            pid = item['id']
            cv2.drawMarker(canvas, (u, v), (0, 255, 0), cv2.MARKER_CROSS, 24, 2)
            cv2.circle(canvas, (u, v), 14, (0, 255, 255), 2)
            cv2.putText(
                canvas, f'#{pid} ({item["depth_mm"]:.0f}mm)', (u + 16, max(24, v - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2, cv2.LINE_AA,
            )
        return canvas

    def on_mouse(event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN:
            if len(picked) >= target_count:
                print(f'  [안내] 이미 {target_count}점을 모두 찍었습니다. Enter/Space로 넘어가거나 우클릭으로 취소하세요.')
                return
            d = sample_depth_mm(depth, x, y)
            if d is None:
                print(f'  [경고] ({x}, {y}) 주변 유효 깊이가 없습니다. 다시 클릭하세요.')
                return
            idx_in_view = len(picked)
            corner = CORNER_LABELS[idx_in_view] if idx_in_view < len(CORNER_LABELS) else f'점{idx_in_view + 1}'
            pid = start_id + idx_in_view
            p_cam = [(x - cx) * d / fx, (y - cy) * d / fy, d]
            picked.append({
                'id': pid,
                'view': view_name,
                'view_label': view_label,
                'corner': corner,
                'uv': [int(x), int(y)],
                'depth_mm': round(d, 2),
                'p_cam_mm': [round(v, 3) for v in p_cam],
            })
            print(f'  [#{pid} {view_label} {corner}] uv=({x},{y}) depth={d:.1f}mm -> p_cam={[round(v, 1) for v in p_cam]}')
            if len(picked) == target_count:
                print(f'  -> {view_label} {target_count}점 완료! 창에서 Enter 또는 Space를 누르세요.')
        elif event == cv2.EVENT_RBUTTONDOWN and picked:
            removed = picked.pop()
            print(f'  [취소] #{removed["id"]} ({removed["corner"]}) 삭제됨')

    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1120, 630)
    cv2.setMouseCallback(win, on_mouse)
    while True:
        canvas = render()
        cv2.imshow(win, canvas)
        key = cv2.waitKey(30) & 0xFF
        if key in (13, 32, ord('q'), 27):  # Enter, Space, q, Esc
            break
        if key == ord('r'):
            recapture = True
            print('  [재촬영] 실시간 미리보기로 돌아갑니다...')
            break
        if key == ord('u') and picked:
            removed = picked.pop()
            print(f'  [취소] #{removed["id"]} ({removed["corner"]}) 삭제됨')
    final_img = render()
    cv2.destroyWindow(win)
    return picked, final_img, recapture


def main() -> int:
    print('=' * 72)
    print('  Hand-Eye (T_gripper2camera.npy) 16점(4구역 × 시계방향 4점) 재보정 도구')
    print('  순서: 플립존(4) → 입고상자(4) → 2단 진열대(4) → 3단 진열대(4)')
    print('  클릭: 왼쪽 위(좌상) → 오른쪽 위(우상) → 오른쪽 아래(우하) → 왼쪽 아래(좌하)')
    print('  * 로봇을 자동으로 움직이지 않습니다 (카메라/자세 읽기 전용)')
    print('=' * 72)

    collector = HandEyeCollector()
    try:
        print('\n[초기화] RealSense 컬러/깊이/CameraInfo 수신 대기 중...')
        if not collector.wait_camera_ready(timeout_sec=10.0):
            print('[오류] RealSense 토픽을 받지 못했습니다. realsense2_camera가 실행 중인지 확인하세요.')
            return 1
        pose0 = collector.get_robot_pose_6d()
        print(f'[초기화] 카메라 & 두산 로봇 연결 OK (현재 TCP: {[round(v, 1) for v in pose0]})')

        # ── 1단계: 4개 구역별 촬영 + 시계방향 4점 클릭 ───────────────────────
        print('\n[1단계] 4개 구역 촬영 & 시계방향 4점 클릭 (총 16점)')
        records: list[dict] = []

        for v_idx, (view_name, view_label) in enumerate(PLANNED_VIEWS, 1):
            print(f'\n>> [{v_idx}/4] {view_label}')
            while True:
                cap = live_preview_and_capture(collector, view_name, view_label)
                if cap is None:
                    print(f'  -> {view_label} 건너뜀')
                    picked, annotated, scan_pose = [], None, []
                    break
                color, depth, intrinsics, scan_pose = cap
                print(f'  촬영 자세({view_name}): {[round(v, 2) for v in scan_pose]}')
                print('  열린 창에서 [좌상 → 우상 → 우하 → 좌하] 4점 클릭 후 Enter/Space (다시 찍기: r).')
                picked, annotated, recapture = click_points_on_image(
                    color, depth, intrinsics,
                    start_id=len(records) + 1,
                    view_name=view_name,
                    view_label=view_label,
                    target_count=4,
                )
                if not recapture:
                    break
            if not picked or annotated is None:
                continue
            img_path = f'/tmp/handeye_{view_name}.jpg'
            cv2.imwrite(img_path, annotated)
            for item in picked:
                item['scan_pose_6d'] = [round(v, 4) for v in scan_pose]
                item['view_img'] = img_path
                records.append(item)
            print(f'  현재 누적 기준점: {len(records)}개 (참고 이미지: {img_path})')

        if len(records) < 4:
            print(f'\n[중단] 최소 4개 이상의 기준점이 필요합니다 (현재 {len(records)}개).')
            return 1

        # ── 2단계: 닫힌 그리퍼 끝으로 각 기준점 실측 ──────────────────────────
        print('\n' + '=' * 72)
        print(f'[2단계] 닫힌 그리퍼 끝(width=0mm)으로 총 {len(records)}개 기준점 실측')
        print('  * 그리퍼를 완전히 오므린 뒤, 화면에 빨간 원으로 표시되는 #번호 중심에')
        print('    손가락 끝을 수직으로 살짝 대고 Enter를 누르세요. (건너뛰기: s)')
        print('=' * 72)

        valid_records: list[dict] = []
        win_ref = 'Target Point Reference'
        cv2.namedWindow(win_ref, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(win_ref, 960, 540)
        for rec in records:
            img = cv2.imread(rec['view_img'])
            if img is not None:
                u, v = rec['uv']
                cv2.circle(img, (u, v), 26, (0, 0, 255), 4)
                cv2.putText(
                    img, f'TOUCH #{rec["id"]} ({rec["view"]})', (20, 74),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 3, cv2.LINE_AA,
                )
                cv2.imshow(win_ref, img)
                cv2.waitKey(50)
            cmd = input(
                f'  [#{rec["id"]}/{len(records)} {rec["view_label"]} {rec["corner"]}] '
                f'그리퍼 끝을 #{rec["id"]}에 대고 Enter (건너뛰기: s): ',
            ).strip().lower()
            if cmd == 's':
                print(f'    -> #{rec["id"]} 건너뜀')
                continue
            touch_pose = collector.get_robot_pose_6d()
            rec['touch_pose_6d'] = [round(v, 4) for v in touch_pose]
            rec['p_base_true_mm'] = [round(v, 3) for v in touch_pose[:3]]
            valid_records.append(rec)
            print(f'    -> 기록됨: P_base = {[round(v, 2) for v in touch_pose[:3]]} mm')
        cv2.destroyAllWindows()

        if len(valid_records) < 4:
            print(f'\n[중단] 실측 완료 점이 4개 미만입니다 ({len(valid_records)}개).')
            return 1

        # 원본 실측 데이터 백업 저장
        POINTS_DUMP_PATH.write_text(json.dumps(valid_records, indent=2, ensure_ascii=False))
        print(f'\n[백업] 실측 데이터 저장 완료: {POINTS_DUMP_PATH}')

        # ── 3단계: SVD 6-DOF 강체 변환 계산 및 오차 비교 ────────────────────
        src_cam = []
        dst_grip = []
        for rec in valid_records:
            T_b2g = pose_6d_to_matrix(rec['scan_pose_6d'])
            T_g2b = np.linalg.inv(T_b2g)
            p_b = np.array([*rec['p_base_true_mm'], 1.0], dtype=np.float64)
            p_g = (T_g2b @ p_b)[:3]
            src_cam.append(rec['p_cam_mm'])
            dst_grip.append(p_g)
        src_cam_arr = np.asarray(src_cam, dtype=np.float64)
        dst_grip_arr = np.asarray(dst_grip, dtype=np.float64)

        T_old = np.load(CALIB_PATH)
        T_new_6dof = solve_rigid_kabsch(src_cam_arr, dst_grip_arr)
        T_new_tonly = solve_translation_only(src_cam_arr, dst_grip_arr, T_old[:3, :3])

        rms_old, max_old, errs_old = eval_transform(valid_records, T_old)
        rms_6d, max_6d, errs_6d = eval_transform(valid_records, T_new_6dof)
        rms_to, max_to, errs_to = eval_transform(valid_records, T_new_tonly)

        d_rot = Rotation.from_matrix(T_new_6dof[:3, :3] @ T_old[:3, :3].T).magnitude() * 180.0 / np.pi

        print('\n' + '=' * 72)
        print('  [3단계] 캘리브레이션 결과 비교 (Base 좌표계 예측 - 실측 오차, mm)')
        print('=' * 72)
        print(f'  기존 T_g2c         : RMS = {rms_old:5.2f} mm | Max = {max_old:5.2f} mm | t = {np.round(T_old[:3, 3], 2)}')
        print(f'  신규 6-DOF (R+t)   : RMS = {rms_6d:5.2f} mm | Max = {max_6d:5.2f} mm | t = {np.round(T_new_6dof[:3, 3], 2)} (회전 변화 {d_rot:.2f}°)')
        print(f'  평행이동만 (t-only): RMS = {rms_to:5.2f} mm | Max = {max_to:5.2f} mm | t = {np.round(T_new_tonly[:3, 3], 2)}')
        print('-' * 72)
        for rec, eo, e6, et in zip(valid_records, errs_old, errs_6d, errs_to):
            print(
                f'  #{rec["id"]} ({rec["view"]:13s}) | '
                f'기존: {np.round(eo, 1)} ({np.linalg.norm(eo):.1f}mm) -> '
                f'6-DOF: {np.round(e6, 1)} ({np.linalg.norm(e6):.1f}mm) | '
                f't-only: ({np.linalg.norm(et):.1f}mm)'
            )
        print('=' * 72)

        choice = input(
            '\n새 T_gripper2camera.npy를 저장하시겠습니까?\n'
            '  [1] 6-DOF (R+t) 저장 (추천)\n'
            '  [2] 평행이동만 (t-only) 저장\n'
            '  [n] 저장 안 함 (취소)\n'
            '선택 [1/2/n]: ',
        ).strip().lower()
        if choice not in ('1', '2'):
            print('저장하지 않고 종료합니다. (실측 데이터는 /tmp/handeye_calib_points.json에 보관됨)')
            return 0

        chosen_T = T_new_6dof if choice == '1' else T_new_tonly
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        bak_path = CALIB_PATH.with_name(f'{CALIB_PATH.name}.bak.{ts}')
        shutil.copy2(CALIB_PATH, bak_path)
        np.save(CALIB_PATH, chosen_T)
        print(f'\n[완료] 기존 백업: {bak_path}')
        print(f'[완료] 새 행렬 저장: {CALIB_PATH}')
        print('다음 단계: Antigravity에 결과를 알려주시면 executor_node.py의 구역별 땜질 오프셋을 정리해 드립니다!')
        return 0
    finally:
        collector.close()


if __name__ == '__main__':
    sys.exit(main())
