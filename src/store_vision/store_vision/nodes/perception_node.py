import json
import os
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from pathlib import Path
from threading import Condition, Event, Lock

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from store_interfaces.msg import ContainerPose, DetectedProduct, NodeHealth
from store_interfaces.srv import ScanWorkspace

from store_vision.core.catalog_utils import (
    find_config_dir,
    load_catalog_index,
    load_default_containers,
    load_inbound_bounds,
    estimate_bbox_dimensions_mm,
    infer_drink_posture,
    infer_product_from_dimensions,
    load_scan_front_pose_6d,
    load_scan_pose_6d,
    lookup_catalog,
)
from store_vision.core.coordinate_math import (
    camera_to_base_3d,
    camera_yaw_to_base_rz,
    is_valid_se3_matrix,
    normalize_rz_360_deg,
    normalize_rz_deg,
    pixel_to_camera_3d,
    pose_6d_to_matrix,
)
from store_vision.core.contamination_detector import ContaminationDetector
from store_vision.core.depth_layer import assign_depth_layers, filter_overwhelmingly_highest
from store_vision.core.expiration_ocr import ExpirationOcrReader, build_vlm_composite
from store_vision.core.feature_pose import FeaturePoseEstimator, FeaturePoseResult
from store_vision.core.grasp_3d import (
    _estimate_surface_normal,
    _fit_box_front_plane,
    _pca_3d,
    compute_clamped_approach,
    estimate_bottle_cap_direction,
    extract_main_cluster,
)
from store_vision.core.vision_vlm import VlmInspector, crop_roi_bgr, resolve_vlm_status
from store_vision.core.world_3d import World3DModel
from store_vision.nodes.image_utils import image_msg_to_numpy


class PerceptionNode(Node):
    """YOLO 검출과 정렬 깊이를 로봇 베이스 기준의 상품 표면 좌표로 변환한다."""

    def __init__(self) -> None:
        super().__init__('perception_node')
        self.declare_parameters('', [
            ('config_dir', ''), ('catalog_path', ''), ('calibration_path', ''), ('zones_path', ''),
            ('robot_id', 'dsr01'), ('use_live_robot_pose', True), ('robot_pose_timeout_sec', 0.8),
            ('color_topic', '/camera/color/image_raw'),
            ('depth_topic', '/camera/aligned_depth_to_color/image_raw'),
            ('camera_info_topic', '/camera/color/camera_info'),
            ('vlm_enabled', True), ('vlm_model', 'gpt-4o'), ('vlm_timeout_sec', 12.0),
            ('vlm_max_workers', 4), ('vlm_roi_pad_ratio', 0.05),
            ('contam_window_sec', 1.0), ('contam_min_hits', 2),
            ('layer_gap_mm', 25.0), ('heartbeat_period_sec', 2.0),
            ('filter_overwhelming_height', True),
            ('overwhelming_gap_mm', 40.0), ('height_similar_tolerance_mm', 25.0),
            ('fx', 615.0), ('fy', 615.0), ('cx', 320.0), ('cy', 240.0),
        ])
        param = self.get_parameter
        config_dir = Path(param('config_dir').value or find_config_dir()).expanduser()
        catalog_path = Path(param('catalog_path').value or config_dir / 'products_catalog.yaml').expanduser()
        zones_path = Path(param('zones_path').value or config_dir / 'workspace_zones.yaml').expanduser()
        calibration_path = Path(
            param('calibration_path').value or config_dir / 'calibration' / 'T_gripper2camera.npy'
        ).expanduser()

        self._catalog = load_catalog_index(catalog_path)
        self._containers = load_default_containers(zones_path)
        self._inbound_bounds = load_inbound_bounds(zones_path)
        self._zone_bounds = self._load_zone_bounds(zones_path)
        self._scan_transform = pose_6d_to_matrix(load_scan_pose_6d(zones_path))
        self._scan_front_transform = pose_6d_to_matrix(load_scan_front_pose_6d(zones_path))
        self._t_gripper2camera = self._load_calibration(calibration_path)
        self._vlm_enabled = param('vlm_enabled').value
        self._vlm_model = param('vlm_model').value
        self._vlm_timeout = param('vlm_timeout_sec').value
        self._vlm_max_workers = param('vlm_max_workers').value
        self._vlm_roi_pad_ratio = param('vlm_roi_pad_ratio').value
        self._contam_window_sec = float(param('contam_window_sec').value)
        self._contam_min_hits = int(param('contam_min_hits').value)
        self.vlm_inspector = VlmInspector(
            model=self._vlm_model, timeout_sec=self._vlm_timeout
        )
        self.contam_detector = ContaminationDetector(ref_dir=config_dir / 'ref_images')
        self.feature_pose = FeaturePoseEstimator(ref_dir=config_dir / 'ref_images')
        self.ocr_reader = ExpirationOcrReader()
        self._layer_gap_mm = param('layer_gap_mm').value
        self._filter_overwhelming_height = bool(param('filter_overwhelming_height').value)
        self._overwhelming_gap_mm = float(param('overwhelming_gap_mm').value)
        self._height_similar_tolerance_mm = float(param('height_similar_tolerance_mm').value)
        self._pose_timeout = param('robot_pose_timeout_sec').value
        self._intrinsics = tuple(param(name).value for name in ('fx', 'fy', 'cx', 'cy'))
        tilted_default = False
        ctrl_path = config_dir / 'control_params.yaml'
        if ctrl_path.is_file():
            try:
                import yaml
                ctrl_cfg = yaml.safe_load(ctrl_path.read_text(encoding='utf-8')) or {}
                tilted_default = bool((ctrl_cfg.get('motion') or {}).get('enable_tilted_grasp', False))
            except Exception:
                tilted_default = False
        self._enable_tilted_grasp = bool(
            self.declare_parameter('enable_tilted_grasp', tilted_default).value
        )

        self._lock = Lock()
        self._frame_ready = Condition(self._lock)
        self._detection_stamp_ns = 0
        self._depth_frames: deque[tuple[int, np.ndarray]] = deque(maxlen=150)
        self._latest_detections: list[dict] = []
        self._latest_depth: np.ndarray | None = None
        self._latest_color: np.ndarray | None = None
        self._color_frames: deque[tuple[float, np.ndarray]] = deque(maxlen=60)
        self._color_seq = 0
        self._has_camera_info = False
        self._last_global_scan_products: list[DetectedProduct] | None = None
        self._global_zone_observations: dict[str, list[DetectedProduct]] = {}
        self._io_group = ReentrantCallbackGroup()
        # 스캔을 직렬화해 자세 서비스 응답에 필요한 실행기 스레드를 확보한다.
        self._scan_group = MutuallyExclusiveCallbackGroup()
        self._pose_client = None
        if param('use_live_robot_pose').value:
            try:
                from dsr_msgs2.srv import GetCurrentPosx
            except ImportError:
                self.get_logger().info('dsr_msgs2를 찾지 못해 설정된 스캔 자세를 사용합니다.')
            else:
                robot_id = param('robot_id').value.strip('/')
                self._pose_request_type = GetCurrentPosx.Request
                self._pose_client = self.create_client(
                    GetCurrentPosx, f'/{robot_id}/dsr_controller2/aux_control/get_current_posx',
                    callback_group=self._io_group,
                )

        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for msg_type, name, callback in (
            (Image, 'color_topic', self.on_color),
            (Image, 'depth_topic', self.on_depth),
            (CameraInfo, 'camera_info_topic', self.on_camera_info),
        ):
            self.create_subscription(
                msg_type, param(name).value, callback, sensor_qos, callback_group=self._io_group
            )
        self.create_subscription(
            String, '/store/yolo_detections', self.on_yolo, 10, callback_group=self._io_group
        )
        self._health_pub = self.create_publisher(NodeHealth, '/store/node_health', 10)
        self.vlm_debug_pub = self.create_publisher(String, '/store/vlm_inspection_debug', 10)
        self._markers_pub = self.create_publisher(String, '/store/vision/grasp_3d_markers', 10)
        world_3d_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._world_3d = World3DModel(max_views=16, voxel_size_mm=6.0)
        self._world_3d_pub = self.create_publisher(String, '/store/world_3d_snapshot', world_3d_qos)
        self.create_subscription(
            String, '/store/node_health_raw', self.on_health_raw, 10, callback_group=self._io_group
        )
        self.create_timer(
            param('heartbeat_period_sec').value, self.publish_heartbeat, callback_group=self._io_group
        )
        self.scan_srv = self.create_service(
            ScanWorkspace, '/store/scan_workspace', self.handle_scan, callback_group=self._scan_group
        )

    def _load_calibration(self, path: Path) -> np.ndarray | None:
        try:
            matrix = np.load(path).astype(np.float64)
            if not is_valid_se3_matrix(matrix):
                raise ValueError('유효한 4×4 SE(3) 강체 변환 행렬이 필요합니다.')
            return matrix
        except (OSError, ValueError) as exc:
            self.get_logger().error(f'카메라 보정 행렬을 읽지 못했습니다 ({path}). {exc}')
            return None

    @staticmethod
    def _fuse_depth_frames(
        frames: list[np.ndarray], *, fill_holes: bool = False, min_depth_mm: float = 50.0,
    ) -> np.ndarray:
        """정지 상태에서 수집된 다중 Depth 프레임의 유효 픽셀별 시간축 중앙값을 계산하고(필요 시 평탄부 소형 구멍 보간) 반환한다."""
        if not frames:
            return np.zeros((0, 0), dtype=np.float32)
        if len(frames) == 1:
            fused = frames[0].astype(np.float32, copy=True)
            fused[~(np.isfinite(fused) & (fused > min_depth_mm) & (fused < 2000.0))] = 0.0
        else:
            ref_shape = frames[-1].shape
            same_frames = [f.astype(np.float32, copy=False) for f in frames if f.shape == ref_shape]
            if len(same_frames) == 1:
                fused = same_frames[0].copy()
                fused[~(np.isfinite(fused) & (fused > min_depth_mm) & (fused < 2000.0))] = 0.0
            else:
                arr = np.stack(same_frames, axis=0)
                valid = np.isfinite(arr) & (arr > min_depth_mm) & (arr < 2000.0)
                count = np.count_nonzero(valid, axis=0)
                filled = np.where(valid, arr, np.float32(np.inf))
                filled.sort(axis=0)
                mid_idx = np.maximum(0, (count - 1) // 2)
                yy, xx = np.ogrid[:arr.shape[1], :arr.shape[2]]
                fused = np.where(count > 0, filled[mid_idx, yy, xx], np.float32(0.0)).astype(np.float32)
        if fill_holes and fused.size > 0:
            # 입고상자 1순위 강화: 주변 5x5 유효 깊이 편차가 25mm 이하인 평탄 표면(비닐 광택 등)의 소형 구멍만 보간하고,
            # 물체 경계 단차(>25mm) 구멍은 그대로 두어 3D 단차 장벽(cliff_barrier)을 보존한다.
            holes = fused <= 0.0
            if np.any(holes):
                k5 = np.ones((5, 5), dtype=np.uint8)
                d_hi = cv2.dilate(fused, k5)
                d_lo = cv2.erode(np.where(fused > 0.0, fused, np.float32(99999.0)), k5)
                flat_hole = holes & (d_hi > min_depth_mm) & (d_lo < 2000.0) & ((d_hi - d_lo) <= 25.0)
                fused = np.where(flat_hole, np.float32(0.5) * (d_lo + d_hi), fused)
        return fused

    def _base_to_gripper(self, zone='all') -> np.ndarray | None:
        client = self._pose_client
        if client is not None and client.service_is_ready():
            try:
                event = Event()
                future = client.call_async(self._pose_request_type(ref=0))
                future.add_done_callback(lambda _: event.set())
                if event.wait(self._pose_timeout):
                    result = future.result()
                    if result.success and result.task_pos_info:
                        return pose_6d_to_matrix(result.task_pos_info[0].data[:6])
                else:
                    client.remove_pending_request(future)
                    future.cancel()
            except (RuntimeError, ValueError) as exc:
                self.get_logger().warning(f'로봇 자세 조회 실패. {exc}')
        if zone in ('inbound_trial', 'inbound', 'flip_zone'):
            return None
        if client is not None:
            self.get_logger().warning('로봇 자세를 받지 못해 설정된 스캔 자세를 사용합니다.')
        if zone in ('shelf_front', 'front'):
            return self._scan_front_transform
        return self._scan_transform

    def on_yolo(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            detections = payload['detections']
            if not isinstance(detections, list):
                raise ValueError('검출 목록이 배열이어야 합니다.')
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f'YOLO 검출 메시지 오류. {exc}')
            return
        with self._lock:
            self._latest_detections = detections
            sec = payload.get('stamp_sec', 0)
            nanosec = payload.get('stamp_nanosec', 0)
            self._detection_stamp_ns = (
                sec * 1_000_000_000 + nanosec if type(sec) is int and type(nanosec) is int else 0
            )
            if hasattr(self, '_frame_ready'):
                self._frame_ready.notify_all()

    def on_color(self, msg: Image) -> None:
        try:
            if msg.encoding not in ('bgr8', 'rgb8'):
                raise ValueError(msg.encoding)
            color = image_msg_to_numpy(msg)
            if msg.encoding == 'rgb8':
                color = color[:, :, ::-1]
        except (ValueError, KeyError) as exc:
            self.get_logger().warning(f'컬러 프레임 변환 실패. {exc}')
            return
        now_mono = time.monotonic()
        with self._lock:
            self._latest_color = color
            if hasattr(self, '_color_frames'):
                self._color_frames.append((now_mono, color))
            self._color_seq = getattr(self, '_color_seq', 0) + 1
            if hasattr(self, '_frame_ready'):
                self._frame_ready.notify_all()

    def on_depth(self, msg: Image) -> None:
        try:
            if msg.encoding not in ('16UC1', '32FC1'):
                raise ValueError(msg.encoding)
            depth = image_msg_to_numpy(msg)
        except (ValueError, KeyError) as exc:
            self.get_logger().warning(f'깊이 프레임 변환 실패. {exc}')
            return
        with self._lock:
            self._latest_depth = depth
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            self._depth_frames.append((stamp_ns, depth))
            self._frame_ready.notify_all()

    def on_camera_info(self, msg: CameraInfo) -> None:
        fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        if fx > 0 and fy > 0 and np.isfinite([fx, fy, cx, cy]).all():
            with self._lock:
                self._intrinsics = (fx, fy, cx, cy)
                self._has_camera_info = True

    def on_health_raw(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            name, alive, state = payload['node_name'], payload['alive'], payload['state']
            message = payload.get('message', '')
            if not (isinstance(name, str) and name and isinstance(alive, bool)
                    and isinstance(state, str) and isinstance(message, str)):
                raise ValueError('상태 필드 형식이 올바르지 않습니다.')
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f'노드 상태 메시지 변환 실패. {exc}')
            return
        self._publish_health(name, alive, state, message)

    def _publish_health(self, name, alive, state, message) -> None:
        self._health_pub.publish(NodeHealth(
            node_name=name, alive=alive, state=state, message=message,
            stamp=self.get_clock().now().to_msg(),
        ))

    def publish_heartbeat(self) -> None:
        with self._lock:
            has_depth = self._latest_depth is not None
        if self._t_gripper2camera is None:
            state, message = 'ERROR', '카메라 보정 행렬을 읽지 못했습니다.'
        elif not has_depth:
            state, message = 'WAITING', '정렬 깊이 프레임을 기다리는 중입니다.'
        else:
            state, message = 'OK', '작업공간 스캔을 받을 수 있습니다.'
        self._publish_health(self.get_name(), True, state, message)

    @staticmethod
    def _measure_object_dimensions_mm(
        bbox,
        ref_depth_mm: float,
        fx: float,
        fy: float,
        refine_meta: dict,
        det: dict,
    ) -> tuple[float, float]:
        """3D/회전 OBB 치수를 우선 사용해 객체의 단축·장축(mm)을 계산한다."""
        dims_3d = refine_meta.get('top_3d_dims_mm')
        if isinstance(dims_3d, (list, tuple)) and len(dims_3d) == 2:
            return float(min(dims_3d)), float(max(dims_3d))
        x1, y1, x2, y2 = bbox
        rot_wh = det.get('rotated_wh_px') or refine_meta.get('rotated_wh_px')
        bbox_long_px = float(max(x2 - x1, y2 - y1))
        rot_wh_valid = (
            isinstance(rot_wh, (list, tuple))
            and len(rot_wh) == 2
            and fx > 0
            and fy > 0
            and float(max(rot_wh)) >= 0.70 * bbox_long_px
        )
        if rot_wh_valid:
            return (
                float(min(rot_wh)) * ref_depth_mm / float(fx),
                float(max(rot_wh)) * ref_depth_mm / float(fy),
            )
        return estimate_bbox_dimensions_mm(bbox, ref_depth_mm, fx, fy)

    def handle_scan(
        self, request: ScanWorkspace.Request, response: ScanWorkspace.Response
    ) -> ScanWorkspace.Response:
        response.containers = [ContainerPose(**entry) for entry in self._containers]
        if request.zone == 'global_cached':
            cached = getattr(self, '_last_global_scan_products', None)
            if cached is not None:
                response.products = [deepcopy(p) for p in cached]
                response.success = True
                response.error_code = 'OK'
                return response
            request = ScanWorkspace.Request(zone='display', run_vlm_inspection=request.run_vlm_inspection)
        if request.zone.startswith(('multiview_begin', 'multiview_add', 'multiview_finalize', 'closeup_3d')):
            return PerceptionNode._handle_multiview_scan(self, request, response)
        if request.zone == 'closeup' or request.zone.startswith('closeup:'):
            return PerceptionNode._handle_closeup_scan(self, request, response)
        inbound_scan = request.zone in ('inbound_trial', 'inbound')
        # 실기 스캔(inbound/flip_zone/display/inspect/all)은 로봇 도착 이후 촬영된 최신 YOLO+깊이 쌍만 사용한다.
        live_inspect = request.zone in ('inspect', 'all') and self._pose_client is not None
        fresh_scan = inbound_scan or live_inspect or request.zone in ('flip_zone', 'display')
        with self._lock:
            depth = self._latest_depth
            if fresh_scan:
                scan_started_ns = self.get_clock().now().nanoseconds
                color_seq_start = getattr(self, '_color_seq', 0)

                def matched_depth():
                    stamp = self._detection_stamp_ns
                    if stamp <= scan_started_ns:
                        return None
                    # 로봇이 정지한 뒤(scan_started_ns 이후) 도착한 깊이 프레임 중 검출 시각과 가장 가까운 프레임을 선택한다.
                    # CPU YOLO 추론이 1.6초 이상 지연되어 100ms 매칭 창을 넘겨도 정지 상태의 최신 스캔 후 깊이를 허용한다.
                    closest = min(
                        ((abs(ts - stamp), ts, frame)
                         for ts, frame in self._depth_frames if ts > scan_started_ns),
                        key=lambda item: item[:2], default=None,
                    )
                    return closest

                depth_match = self._frame_ready.wait_for(matched_depth, timeout=8.0)
                if depth_match is None:
                    response.error_code = 'NO_FRESH_SCAN_FRAMES'
                    return response
                # 1순위 입고상자(9프레임+평탄 구멍 보간) · 2순위 Flip Zone(5프레임) 정지 깊이 다중 프레임 융합
                fuse_target = 9 if inbound_scan else (5 if request.zone == 'flip_zone' else 1)
                if fuse_target > 1:
                    self._frame_ready.wait_for(
                        lambda: sum(1 for ts, _ in self._depth_frames if ts > scan_started_ns) >= fuse_target,
                        timeout=0.35 if inbound_scan else 0.25,
                    )
                    post_frames = [
                        frame.copy()
                        for ts, frame in self._depth_frames
                        if ts > scan_started_ns
                    ][-fuse_target:]
                    depth = (
                        PerceptionNode._fuse_depth_frames(
                            post_frames,
                            fill_holes=inbound_scan,
                            min_depth_mm=340.0 if inbound_scan else 50.0,
                        )
                        if post_frames else depth_match[2]
                    )
                    if hasattr(self, 'get_logger'):
                        self.get_logger().info(
                            f'[DEPTH_FUSE] zone={request.zone} frames={len(post_frames)}/{fuse_target} '
                            f'hole_fill={inbound_scan}'
                        )
                else:
                    depth = depth_match[2]
                if color_seq_start > 0 and getattr(self, '_color_seq', 0) == color_seq_start:
                    self._frame_ready.wait_for(
                        lambda: getattr(self, '_color_seq', 0) > color_seq_start,
                        timeout=0.5,
                    )
            detections = self._latest_detections.copy()
            depth = None if depth is None else depth.copy()
            color = None if self._latest_color is None else self._latest_color.copy()
            fx, fy, cx, cy = self._intrinsics
            has_camera_info = self._has_camera_info

        if depth is None or not depth.size:
            response.error_code = 'NO_DEPTH_FRAME'
            return response
        if self._t_gripper2camera is None:
            response.error_code = 'NO_CAMERA_CALIBRATION'
            return response

        if fresh_scan and not has_camera_info:
            response.error_code = 'NO_CAMERA_INFO'
            return response
        height, width = depth.shape
        if not has_camera_info:
            cx, cy = width / 2.0, height / 2.0
        t_base2gripper = self._base_to_gripper(request.zone)
        if t_base2gripper is None:
            response.error_code = 'NO_LIVE_ROBOT_POSE'
            return response
        products = PerceptionNode._extract_products_from_frame(
            self,
            request.zone,
            depth,
            color,
            (fx, fy, cx, cy),
            has_camera_info,
            t_base2gripper,
            detections,
            run_vlm_inspection=bool(request.run_vlm_inspection),
            write_debug=True,
        )
        PerceptionNode._publish_markers_for_products(self, request.zone, products)

        world_3d = getattr(self, '_world_3d', None)
        if world_3d is not None:
            try:
                world_3d.update_single_view(
                    depth, color, (fx, fy, cx, cy), t_base2gripper, self._t_gripper2camera,
                    detections=detections, zone=request.zone or 'all',
                )
                self._publish_world_3d()
            except Exception as exc:
                if hasattr(self, 'get_logger'):
                    self.get_logger().warning(f'3D 월드 스냅샷 갱신 실패: {exc}')

        response.products = products
        response.success = True
        response.error_code = 'OK'
        return response

    def _extract_products_from_frame(
        self,
        zone_name: str,
        depth: np.ndarray,
        color: np.ndarray | None,
        intrinsics: tuple[float, float, float, float],
        has_camera_info: bool,
        t_base2gripper: np.ndarray,
        detections: list[dict],
        *,
        run_vlm_inspection: bool = False,
        write_debug: bool = True,
    ) -> list[DetectedProduct]:
        height, width = depth.shape[:2]
        fx, fy, cx, cy = intrinsics
        inbound_scan = zone_name in ('inbound_trial', 'inbound')
        detections = list(detections)
        items = []
        flip_live_zone = zone_name == 'flip_zone' and color is not None and color.size > 0
        display_live_zone = zone_name in ('display', 'inspect', 'all') and color is not None and color.size > 0
        debug_img = (
            color.copy()
            if (write_debug and (inbound_scan or flip_live_zone or display_live_zone) and color is not None and color.size)
            else None
        )
        t_cam2base = None
        if debug_img is not None:
            try:
                t_cam2base = np.linalg.inv(t_base2gripper @ self._t_gripper2camera)
            except np.linalg.LinAlgError:
                t_cam2base = None
        if len(detections) > 1:
            # 동일 상품에 서로 다른 클래스(예: product_back 0.92 + postick_front 0.89)가 IoU>=0.65로
            # 중복 검출된 경우 높은 신뢰도 1개만 유지한다.
            deduped: list[dict] = []
            for det in sorted(
                (d for d in detections if isinstance(d, dict)),
                key=lambda d: float(d.get('conf', 0.0)),
                reverse=True,
            ):
                b = det.get('bbox_px')
                if not isinstance(b, list) or len(b) != 4:
                    deduped.append(det)
                    continue
                x1, y1, x2, y2 = (float(v) for v in b)
                area = max(1.0, (x2 - x1) * (y2 - y1))
                dup = False
                for kept in deduped:
                    kb = kept.get('bbox_px')
                    if not isinstance(kb, list) or len(kb) != 4:
                        continue
                    kx1, ky1, kx2, ky2 = (float(v) for v in kb)
                    inter = max(0.0, min(x2, kx2) - max(x1, kx1)) * max(0.0, min(y2, ky2) - max(y1, ky1))
                    union = max(1.0, area + max(1.0, (kx2 - kx1) * (ky2 - ky1)) - inter)
                    if inter / union >= 0.65:
                        dup = True
                        break
                if not dup:
                    deduped.append(det)
            detections = deduped
        if (inbound_scan or flip_live_zone) and color is not None and color.shape[0] >= 480 and color.shape[1] >= 640:
            existing_boxes = [
                [int(v) for v in d['bbox_px']]
                for d in detections
                if isinstance(d, dict) and isinstance(d.get('bbox_px'), list) and len(d['bbox_px']) == 4
            ]
            fallback_dets = self._detect_unmatched_inbound_back_boxes(
                color, existing_boxes, zone=zone_name,
            )
            if fallback_dets:
                detections = [*detections, *fallback_dets]
        if zone_name in ('display', 'inspect', 'all') and color is not None and color.shape[0] >= 480 and color.shape[1] >= 1000:
            existing_boxes = [
                [int(v) for v in d['bbox_px']]
                for d in detections
                if isinstance(d, dict) and isinstance(d.get('bbox_px'), list) and len(d['bbox_px']) == 4
            ]
            tier2_drinks = PerceptionNode._detect_unmatched_tier2_drinks(color, existing_boxes)
            if tier2_drinks:
                detections = [*detections, *tier2_drinks]
        min_valid_d = 340.0 if (inbound_scan and has_camera_info and fx > 0) else 0.0
        preliminary_depth = {}
        preliminary_xy = {}
        for det_idx, detection in enumerate(detections):
            if not isinstance(detection, dict):
                continue
            cls = str(detection.get('class_name', '')).strip().lower()
            if cls in ('', 'vest', 'fluorescent_vest'):
                continue
            try:
                x1, y1, x2, y2 = map(int, detection['bbox_px'])
                confidence = float(detection.get('conf', 0.0))
            except (TypeError, ValueError, KeyError, OverflowError):
                continue
            u, v = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            if x1 >= x2 or y1 >= y2 or not (0 <= u < width and 0 <= v < height) or not np.isfinite(confidence):
                continue
            row, col = int(v), int(u)
            patch = depth[max(0, row - 2):row + 3, max(0, col - 2):col + 3]
            valid = patch[np.isfinite(patch) & (patch > min_valid_d)]
            if not valid.size:
                # 반사로 중앙 깊이를 읽지 못하면 검출 상자 안쪽 50%를 샘플링한다.
                du, dv = (x2 - x1) // 4, (y2 - y1) // 4
                patch = depth[max(0, y1 + dv):min(height, y2 - dv), max(0, x1 + du):min(width, x2 - du)]
                valid = patch[np.isfinite(patch) & (patch > min_valid_d)]
            if not valid.size:
                continue
            measured_depth = float(np.median(valid))
            preliminary_depth[det_idx] = (u, v, measured_depth)
            if fx > 0 and fy > 0:
                cam = pixel_to_camera_3d(u, v, measured_depth, fx, fy, cx, cy)
                base = camera_to_base_3d(cam, t_base2gripper, self._t_gripper2camera)
                preliminary_xy[det_idx] = (float(base[0]), float(base[1]))

        for idx, det in enumerate(detections):
            if idx not in preliminary_depth:
                continue
            yolo_cls = str(det.get('class_name', '')).strip()
            mode = None
            if inbound_scan or flip_live_zone:
                if yolo_cls.lower() in ('drink', 'drink_lying', 'drink_front'):
                    mode = 'bottle'
                elif yolo_cls.lower() in ('postick', 'postick_front'):
                    mode = 'postick'
                elif yolo_cls.lower() in ('pepero_almond', 'pepero_almond_front'):
                    mode = 'pepero'
            elif zone_name in ('display', 'inspect', 'all') and yolo_cls.lower() in ('postick', 'postick_front'):
                # 진열대 1단 포스틱도 입고·Flip Zone과 동일한 정면 특징점(SIFT)+90° 축 복원 파이프라인을 적용한다.
                mode = 'postick'
            normalize_yaw = normalize_rz_360_deg if mode is not None else normalize_rz_deg
            try:
                x1, y1, x2, y2 = bbox = [int(value) for value in det['bbox_px']]
                yaw = normalize_yaw(det.get('yaw_deg', 0.0))
                confidence = float(det.get('conf', 0.0))
            except (TypeError, ValueError, KeyError, OverflowError):
                continue
            if x1 >= x2 or y1 >= y2 or not np.isfinite(confidence):
                continue
            forced_pepero_back = False
            forced_postick_back = False
            if (
                color is not None
                and yolo_cls.lower() in ('pepero_almond', 'pepero_almond_front')
                and PerceptionNode._is_pepero_backside_by_color(color, bbox)
            ):
                forced_pepero_back = True
                yolo_cls = 'product_back'
                mode = None
                yaw = normalize_rz_deg(det.get('yaw_deg', 0.0))
                _lg = self.get_logger() if hasattr(self, 'get_logger') else None
                if _lg is not None and hasattr(_lg, 'info'):
                    _lg.info(
                        f'[BACK_GUARD] zone={zone_name} pepero_almond_front(conf={confidence:.2f}) '
                        f'-> product_back(pepero_almond) 색상 교정 bbox={bbox}'
                    )
            elif (
                color is not None
                and yolo_cls.lower() in ('postick', 'postick_front')
                and PerceptionNode._is_postick_backside_by_color(color, bbox)
            ):
                forced_postick_back = True
                yolo_cls = 'product_back'
                mode = None
                yaw = normalize_rz_deg(det.get('yaw_deg', 0.0))
                _lg = self.get_logger() if hasattr(self, 'get_logger') else None
                if _lg is not None and hasattr(_lg, 'info'):
                    _lg.info(
                        f'[BACK_GUARD] zone={zone_name} postick_front(conf={confidence:.2f}) '
                        f'-> product_back(postick) 하늘색 뒷면 교정 bbox={bbox}'
                    )
            elif (
                color is not None
                and getattr(self, 'feature_pose', None) is not None
                and hasattr(self.feature_pose, 'estimate_front_or_back')
                and yolo_cls.lower() in ('pepero_almond', 'pepero_almond_front', 'postick', 'postick_front')
            ):
                h_img, w_img = color.shape[:2]
                pad = max(12, int(0.10 * max(x2 - x1, y2 - y1)))
                rx1, ry1 = max(0, x1 - pad), max(0, y1 - pad)
                rx2, ry2 = min(w_img, x2 + pad), min(h_img, y2 + pad)
                if ry2 - ry1 >= 20 and rx2 - rx1 >= 20:
                    resolved_cls, s_res = self.feature_pose.estimate_front_or_back(color[ry1:ry2, rx1:rx2], yolo_cls)
                    if resolved_cls == 'product_back':
                        if 'pepero' in yolo_cls.lower():
                            forced_pepero_back = True
                        else:
                            forced_postick_back = True
                        yolo_cls = 'product_back'
                        mode = None
                        yaw = normalize_rz_deg(det.get('yaw_deg', 0.0))
                        _lg = self.get_logger() if hasattr(self, 'get_logger') else None
                        if _lg is not None and hasattr(_lg, 'info'):
                            _lg.info(
                                f'[BACK_GUARD_SIFT] zone={zone_name} ref={s_res.matched_ref} '
                                f'inliers={s_res.inliers} -> product_back bbox={bbox}'
                            )
            u, v, depth_mm = preliminary_depth[idx]
            flip_live_scan = zone_name == 'flip_zone' and color is not None
            display_color_scan = (
                zone_name in ('display', 'inspect', 'all')
                and color is not None
                and yolo_cls.lower() in (
                    'pepero_almond', 'pepero_almond_front', 'pepero',
                    'postick', 'postick_front',
                    'drink', 'drink_lying', 'drink_front', 'drink_back',
                    'product_back',
                )
            )
            display_align_scan = flip_live_scan or display_color_scan or (
                zone_name == 'display'
                and yolo_cls.lower() in (
                    'drink', 'drink_lying', 'drink_front', 'drink_back',
                    'pepero_almond', 'pepero_almond_front', 'pepero', 'product_back',
                )
            )
            u0, v0 = u, v
            refine_meta: dict = {}
            feat_res: FeaturePoseResult | None = None
            is_back_det = bool(det.get('is_backside', False)) or yolo_cls.lower() == 'product_back'
            stacked_top_info: dict | None = None
            if inbound_scan and fx > 0 and fy > 0 and not (mode == 'bottle' and not is_back_det):
                stacked_top_info = PerceptionNode._extract_inbound_top_layer_3d(
                    depth,
                    bbox,
                    t_base2gripper @ self._t_gripper2camera,
                    fx,
                    fy,
                    cx,
                    cy,
                    color=color,
                    debug_canvas=debug_img,
                )
            if stacked_top_info is not None:
                u = stacked_top_info['u']
                v = stacked_top_info['v']
                ref_depth_mm = stacked_top_info['depth_mm']
                depth_mm = ref_depth_mm
                p_base = stacked_top_info['p_base']
                refine_meta['rotated_wh_px'] = stacked_top_info['rotated_wh_px']
                refine_meta['box_pts_img'] = stacked_top_info['box_pts_img']
                if 'contour_pts_img' in stacked_top_info:
                    refine_meta['contour_pts_img'] = stacked_top_info['contour_pts_img']
                refine_meta['top_3d_dims_mm'] = stacked_top_info['dims_mm']
                # 바닥층 누운 음료(Ø63mm, 상면 Z≈-52~-60mm)는 곡면 단차로 적층(layer 2) 오인되지 않도록 -42mm 이상일 때만 적층 표기한다.
                if not (mode == 'bottle' and float(p_base[2]) < -42.0):
                    det['_stacked_layer'] = 2
                top_inferred = stacked_top_info.get('inferred_product')
                _lg_top = self.get_logger() if hasattr(self, 'get_logger') else None
                if _lg_top is not None and hasattr(_lg_top, 'info'):
                    _lg_top.info(
                        f'[INBOUND_TOP3D] inferred={top_inferred} '
                        f'dims_mm={[round(float(x), 1) for x in stacked_top_info["dims_mm"]]} '
                        f'tilt={stacked_top_info.get("tilt_deg", 0.0):.1f}deg '
                        f'roll_dz={stacked_top_info.get("roll_dz_mm", 0.0):.1f}mm '
                        f'base={[round(float(x), 1) for x in p_base.tolist()]} '
                        f'rz={stacked_top_info["base_rz"]}'
                    )
                # 포스틱 위에 빼빼로·주스 뒷면이 겹쳐 YOLO가 아래 포스틱(postick_front)만 잡은 경우,
                # 맨 위 적층 상품을 먼저 안전하게 들어 올리도록 상층 객체로 전환한다.
                if top_inferred in ('pepero_almond', 'drink_lying') and mode == 'postick':
                    yolo_cls = 'product_back'
                    det['is_backside'] = True
                    is_back_det = True
                    forced_postick_back = False
                    mode = None
                if (
                    not is_back_det
                    and mode in ('pepero', 'postick', 'bottle')
                    and color is not None
                    and getattr(self, 'feature_pose', None) is not None
                ):
                    _, _, _, feat_res = PerceptionNode._refine_pose_from_feature_matching(
                        self, stacked_top_info.get('masked_color', color),
                        stacked_top_info['top_bbox_px'], ref_depth_mm, u, v, yolo_cls,
                        mode=mode, fx=fx,
                    )
                # 적층 시 아래 포스틱 빨간 글씨가 섞여 전체 bbox 뒷면 가드를 통과한 빼빼로 뒷면 오탐을
                # 분리된 최상층 top_bbox_px 단독 색상 검사 + 저신뢰 SIFT 미매칭으로 2중 차단한다.
                if (
                    not is_back_det
                    and mode == 'pepero'
                    and (
                        (color is not None and PerceptionNode._is_pepero_backside_by_color(color, stacked_top_info['top_bbox_px']))
                        or (confidence < 0.78 and getattr(self, 'feature_pose', None) is not None and (feat_res is None or not feat_res.matched))
                    )
                ):
                    forced_pepero_back = True
                    yolo_cls = 'product_back'
                    det['is_backside'] = True
                    is_back_det = True
                    mode = None
                    if _lg_top is not None and hasattr(_lg_top, 'info'):
                        _lg_top.info(
                            f'[BACK_GUARD_TOP3D] stacked pepero_almond_front(conf={confidence:.2f}, '
                            f'feat_matched={bool(feat_res and feat_res.matched)}) -> product_back(pepero_almond) 교정'
                        )
                yaw = stacked_top_info['yaw_img']
                if feat_res is not None and feat_res.matched and mode is not None:
                    pref_yaw = normalize_rz_360_deg(180.0 + feat_res.rotation_deg)
                    if abs(normalize_rz_360_deg(pref_yaw - yaw)) > 90.0:
                        yaw = normalize_rz_360_deg(yaw + 180.0)
            elif inbound_scan or display_align_scan:
                # 입고·진열대(1/2/3단)·Flip Zone은 LAB 컬러 실루엣으로 중심·회전각·3D 파지점을 정밀 추출한다.
                use_color = color if (inbound_scan or display_color_scan or flip_live_scan) else None
                refine_kwargs: dict = {'color': use_color, 'mode': mode, 'fx': fx, 'out_meta': refine_meta}
                if inbound_scan and mode == 'bottle':
                    # 입고박스 토마토주스는 뚜껑 방향으로 ~2cm 더 이동해 병 정중앙(0mm 오프셋)을 파지한다.
                    refine_kwargs['bottle_shift_mm'] = 0.0
                if (
                    not is_back_det
                    and mode in ('pepero', 'postick', 'bottle')
                    and use_color is not None
                    and getattr(self, 'feature_pose', None) is not None
                ):
                    # 정면 레퍼런스 특징점 매칭은 실루엣/3D 파지점(box_pts_img·GRASP_PC)을 유지한 채
                    # 180° 상·하 방향 판별 보정기로만 사용한다.
                    _, _, _, feat_res = PerceptionNode._refine_pose_from_feature_matching(
                        self, use_color, bbox, depth_mm, u0, v0, yolo_cls,
                        mode=mode, fx=fx,
                    )
                    if feat_res is not None and feat_res.matched:
                        refine_kwargs['preferred_major_angle_deg'] = 90.0 + feat_res.rotation_deg
                if debug_img is not None:
                    refine_kwargs['debug_canvas'] = debug_img
                refine_fn = getattr(
                    self, '_refine_pose_from_depth_silhouette',
                    PerceptionNode._refine_pose_from_depth_silhouette,
                )
                if flip_live_scan and color is not None and color.shape[0] >= 480 and color.shape[1] >= 1000:
                    # scan_flip_pose(+75mm 전방 시야) 고정 우상단(3단 진열대 파란 다리/선반 모서리)이 포스틱 실루엣과 병합되지 않도록 제외한다.
                    masked_depth = depth.copy()
                    masked_depth[:220, 940:] = 0
                else:
                    masked_depth = depth
                u, v, yaw = refine_fn(
                    masked_depth, bbox, depth_mm, u, v, yaw,
                    **refine_kwargs,
                )
                if (
                    flip_live_scan
                    and mode == 'pepero'
                    and y1 <= 8
                    and (y2 - y1) < (x2 - x1) * 1.35
                    and fx > 0 and fy > 0
                ):
                    # 상단 경계(y1<=8)에 잘려 장축이 단축보다 짧아진 빼빼로의 90° 각도 역전·중심 치우침을 2중 방어한다.
                    half_long_px = 81.0 * float(fy) / max(depth_mm, 200.0)
                    v = float(y2) - half_long_px
                    if abs(abs(yaw) - 90.0) <= 35.0:
                        yaw = normalize_yaw(yaw + 90.0 if yaw < 0 else yaw - 90.0)
            if stacked_top_info is None:
                ref_depth_mm = depth_mm
                if (inbound_scan and (mode in ('pepero', 'postick') or yolo_cls.lower().endswith('_back'))) or flip_live_scan:
                    r_col, r_row = int(round(u)), int(round(v))
                    r_patch = depth[max(0, r_row - 2):r_row + 3, max(0, r_col - 2):r_col + 3]
                    r_valid = r_patch[np.isfinite(r_patch) & (r_patch > 0)]
                    if r_valid.size:
                        cand_depth = float(np.median(r_valid))
                        if abs(cand_depth - depth_mm) <= 35.0:
                            ref_depth_mm = cand_depth
                p_cam = pixel_to_camera_3d(u, v, ref_depth_mm, fx, fy, cx, cy)
                p_base = camera_to_base_3d(p_cam, t_base2gripper, self._t_gripper2camera)
            ib_b = getattr(self, '_inbound_bounds', None)
            if inbound_scan and ib_b:
                # 입고상자 스캔은 입고상자 내부 상품만 인식하고, 옆 폐기통(+X>445)·쇼핑백(-X<20) 물품은 원천 제외한다.
                ix_lo, ix_hi = ib_b.get('x_range', [36.1, 425.7])
                iy_lo, iy_hi = ib_b.get('y_range', [-631.4, -341.3])
                if not (
                    (float(ix_lo) - 20.0) <= float(p_base[0]) <= (float(ix_hi) + 20.0)
                    and (float(iy_lo) - 20.0) <= float(p_base[1]) <= (float(iy_hi) + 20.0)
                ):
                    continue
            elif zone_name == 'display' and not flip_live_scan and ib_b:
                # 진열대 스캔은 진열대 구역(1·2·3단) 상품만 인식하고, 입고상자·폐기통·쇼핑백(Y<=-300)은 제외한다.
                if float(p_base[1]) <= -300.0 or float(p_base[0]) < 280.0 or float(p_base[0]) > 760.0:
                    continue
            if flip_live_scan and float(p_base[0]) < 145.0:
                # 로봇 베이스 본체·플랜지(X < 145mm)가 Flip Zone 상품으로 오검출되는 것을 차단한다.
                continue
            if flip_live_scan and det.get('_fallback_back') and (float(p_base[2]) <= 8.0 or float(p_base[0]) > 355.0):
                # 나무 작업대 빈 바닥면(Z<=-1~+8mm)이나 1단 진열대(X>355mm) 모서리가 Flip Zone 폴백으로 오탐되는 것을 차단한다.
                continue
            if inbound_scan and det.get('_fallback_back') and float(p_base[2]) <= -105.0:
                # 빈 골판지 입고상자 바닥(floor_z=-115mm)이 LAB 보완 실루엣으로 오탐되는 것을 물리 높이로 차단한다.
                _lg = self.get_logger() if hasattr(self, 'get_logger') else None
                if _lg is not None and hasattr(_lg, 'info'):
                    _lg.info(
                        f'[INBOUND_SKIP_FLOOR] fallback product_back base={[round(x, 1) for x in p_base.tolist()]} '
                        f'bbox={bbox} (Z<=-105mm 빈 상자 바닥 제외)'
                    )
                continue
            if stacked_top_info is not None:
                base_rz = float(stacked_top_info['base_rz'])
                if mode is not None and feat_res is not None and feat_res.matched:
                    cam_rz = camera_yaw_to_base_rz(
                        yaw, t_base2gripper, self._t_gripper2camera, directed=True,
                    )
                    if abs(normalize_rz_360_deg(cam_rz - base_rz)) > 90.0:
                        base_rz = round(normalize_rz_360_deg(base_rz + 180.0), 2)
                        if base_rz == -180.0:
                            base_rz = 180.0
            else:
                base_rz = camera_yaw_to_base_rz(
                    yaw, t_base2gripper, self._t_gripper2camera, directed=(mode is not None),
                )
            tilt_meta: dict = {}
            tilted_grasp_enabled = bool(getattr(self, '_enable_tilted_grasp', False))
            if stacked_top_info is None and tilted_grasp_enabled and (
                inbound_scan
                and fx > 0 and fy > 0
                and mode == 'bottle'
            ):
                bottle_body = PerceptionNode._refine_inbound_bottle_body_3d(
                    depth,
                    bbox,
                    p_base,
                    base_rz,
                    t_base2gripper @ self._t_gripper2camera,
                    fx,
                    fy,
                    cx,
                    cy,
                    color=color,
                    feat_res=feat_res,
                )
                if bottle_body is not None:
                    p_base = bottle_body['p_base']
                    u = bottle_body['u']
                    v = bottle_body['v']
                    ref_depth_mm = bottle_body['depth_mm']
                    depth_mm = ref_depth_mm
                    if bottle_body.get('normal') is not None:
                        tilt_meta['normal'] = bottle_body['normal']
                        tilt_meta['tilt_deg'] = bottle_body.get('tilt_deg', 0.0)
            elif stacked_top_info is None and (
                inbound_scan
                and fx > 0 and fy > 0
                and mode != 'postick'
                and not forced_postick_back
                and float(p_base[2]) <= 40.0
            ):
                tilt_z = PerceptionNode._estimate_single_layer_tilt_z_3d(
                    depth,
                    bbox,
                    p_base,
                    base_rz,
                    t_base2gripper @ self._t_gripper2camera,
                    fx,
                    fy,
                    cx,
                    cy,
                    out_meta=tilt_meta if tilted_grasp_enabled else None,
                )
                if tilt_z is not None:
                    p_base = np.array([float(p_base[0]), float(p_base[1]), float(tilt_z[0])], dtype=np.float64)
            approach_vec = [0.0, 0.0, 0.0]
            if tilted_grasp_enabled and inbound_scan and fx > 0 and fy > 0:
                is_postick_item = (
                    mode == 'postick'
                    or forced_postick_back
                    or 'postick' in yolo_cls.lower()
                )
                approach_vec = PerceptionNode._estimate_inbound_approach_vec_3d(
                    depth,
                    bbox,
                    t_base2gripper @ self._t_gripper2camera,
                    fx,
                    fy,
                    cx,
                    cy,
                    p_base,
                    mode=mode,
                    is_postick=is_postick_item,
                    stacked_top_info=stacked_top_info,
                    tilt_meta=tilt_meta,
                )
            logger = self.get_logger() if hasattr(self, 'get_logger') else None
            if (inbound_scan or flip_live_scan) and logger is not None and hasattr(logger, 'info'):
                tag = 'FLIP_DET' if flip_live_scan else 'INBOUND_DET'
                feat_note = (
                    f' feat=({feat_res.matched_ref},rot={feat_res.rotation_deg:.1f},'
                    f'inliers={feat_res.inliers},upright={feat_res.is_upright})'
                    if (feat_res is not None and feat_res.matched)
                    else ''
                )
                app_note = (
                    f' app=({approach_vec[0]:+.3f},{approach_vec[1]:+.3f},{approach_vec[2]:+.3f})'
                    if any(abs(v) > 1e-3 for v in approach_vec)
                    else ''
                )
                logger.info(
                    f'[{tag}] cls={yolo_cls} conf={confidence:.2f} bbox={bbox} '
                    f'uv=({u0:.1f},{v0:.1f})->({u:.1f},{v:.1f}) depth={depth_mm:.1f}mm '
                    f'ref_depth={ref_depth_mm:.1f}mm yaw={yaw:.1f} -> '
                    f'base={[round(x, 1) for x in p_base.tolist()]} rz={base_rz}{feat_note}{app_note}'
                )
            if debug_img is not None:
                cv2.rectangle(debug_img, (x1, y1), (x2, y2), (255, 180, 0), 2)
                cv2.circle(debug_img, (int(round(u0)), int(round(v0))), 5, (0, 255, 255), -1)
                cv2.line(
                    debug_img,
                    (int(round(u0)), int(round(v0))),
                    (int(round(u)), int(round(v))),
                    (0, 255, 255), 2,
                )
                cv2.drawMarker(
                    debug_img, (int(round(u)), int(round(v))),
                    (0, 0, 255), cv2.MARKER_CROSS, 22, 2,
                )
                # 2D 파지 방향(자홍색) + 실제 3D Doosan ZYZ(0,180,-base_rz) 두 핑거 착지점(빨간선·점)
                yr = np.deg2rad(yaw)
                cv2.line(
                    debug_img,
                    (int(round(u - 35 * np.cos(yr))), int(round(v - 35 * np.sin(yr)))),
                    (int(round(u + 35 * np.cos(yr))), int(round(v + 35 * np.sin(yr)))),
                    (255, 0, 255), 2,
                )
                if t_cam2base is not None and fx > 0 and fy > 0:
                    open_w = float(lookup_catalog(self._catalog, yolo_cls).get('open_width_mm', 100.0))
                    if yolo_cls.lower() in ('drink', 'drink_lying', 'drink_front'):
                        open_w = 95.0
                    PerceptionNode._draw_gripper_3d_overlay(
                        debug_img, p_base, base_rz, open_w, t_cam2base, fx, fy, cx, cy,
                    )
                label = f'{yolo_cls} yaw={yaw:.1f} rz={base_rz:.1f} z={p_base[2]:.0f} xy=({p_base[0]:.0f},{p_base[1]:.0f})'
                cv2.putText(
                    debug_img, label, (x1, max(20, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2, cv2.LINE_AA,
                )
            backside = bool(det.get('is_backside', False)) or yolo_cls.lower() == 'product_back'
            info = lookup_catalog(self._catalog, yolo_cls)
            unknown_backside = backside and (not info or yolo_cls.lower() == 'product_back')
            product_name = info.get('name') or info.get('display_name') or yolo_cls
            if forced_pepero_back:
                product_name = 'pepero_almond'
                info = lookup_catalog(self._catalog, product_name)
                yolo_cls = 'product_back'
            elif forced_postick_back:
                product_name = 'postick'
                info = lookup_catalog(self._catalog, product_name)
                yolo_cls = 'product_back'
            elif unknown_backside:
                try:
                    short_mm, long_mm = PerceptionNode._measure_object_dimensions_mm(
                        bbox, ref_depth_mm, fx, fy, refine_meta, det,
                    )
                except (ValueError, OverflowError):
                    product_name = 'product_back'
                else:
                    product_name = infer_product_from_dimensions(
                        short_mm, long_mm, view_zone=zone_name,
                        bbox_aspect_h_over_w=(y2 - y1) / (x2 - x1),
                    ) or 'product_back'
                    if flip_live_scan and product_name == 'drink_standing' and float(p_base[2]) < 75.0:
                        b_short, b_long = estimate_bbox_dimensions_mm(bbox, ref_depth_mm, fx, fy)
                        alt_name = infer_product_from_dimensions(
                            b_short, b_long, view_zone=zone_name,
                            bbox_aspect_h_over_w=(y2 - y1) / (x2 - x1),
                        )
                        if alt_name and alt_name != 'drink_standing':
                            product_name = alt_name
                info = lookup_catalog(self._catalog, product_name)
                yolo_cls = 'product_back'
                if (inbound_scan or flip_live_scan) and logger is not None and hasattr(logger, 'info'):
                    logger.info(
                        f'[BACK_INFER] zone={zone_name} inferred={product_name} '
                        f'dims_3d={refine_meta.get("top_3d_dims_mm")} '
                        f'rot_wh={refine_meta.get("rotated_wh_px") or det.get("rotated_wh_px")}'
                    )
            elif yolo_cls.lower() in ('drink_front', 'drink'):
                product_name = infer_drink_posture(bbox, depth_mm, fx, fy, view_zone=zone_name)
                if product_name == 'drink_standing' and zone_name not in ('shelf_front', 'front'):
                    try:
                        short_mm, long_mm = PerceptionNode._measure_object_dimensions_mm(
                            bbox, ref_depth_mm, fx, fy, refine_meta, det,
                        )
                    except (ValueError, OverflowError):
                        short_mm, long_mm = 0.0, 0.0
                    is_lying_dims = (
                        infer_product_from_dimensions(short_mm, long_mm, view_zone=zone_name) == 'drink_lying'
                        or (42.0 <= short_mm <= 74.0 and long_mm >= 110.0 and long_mm / max(short_mm, 1.0) >= 1.8)
                    )
                    # 입고상자(바닥 -115mm)에 서 있는 500ml 병(높이 208mm)은 상단이 +35mm 이상,
                    # Flip Zone(바닥 -1mm)에 서 있는 병은 +75mm 이상이므로 그보다 낮으면 누운 자세다.
                    is_low_lying_bottle = (
                        (inbound_scan and float(p_base[2]) < 35.0)
                        or (flip_live_scan and float(p_base[2]) < 75.0)
                    )
                    if is_lying_dims or is_low_lying_bottle:
                        product_name = 'drink_lying'
                info = lookup_catalog(self._catalog, product_name) or info
                yolo_cls = 'drink_front'
            else:
                yolo_cls = info.get('yolo_class', yolo_cls)
            grasp_point_base = [0.0, 0.0, 0.0, 0.0]
            box_pts_img = refine_meta.get('box_pts_img')
            if box_pts_img is not None and fx > 0 and fy > 0:
                is_postick_prod = (
                    'postick' in yolo_cls.lower()
                    or 'postick' in product_name.lower()
                    or '포스틱' in product_name
                )
                is_pepero_prod = (
                    'pepero' in yolo_cls.lower()
                    or 'pepero' in product_name.lower()
                    or '빼빼로' in product_name
                )
                pc_kind = 'postick' if is_postick_prod else ('pepero' if (is_pepero_prod and flip_live_scan) else None)
                if pc_kind is not None:
                    measured = PerceptionNode._extract_3d_grasp_point(
                        pc_kind, box_pts_img, depth, ref_depth_mm,
                        p_base, base_rz, t_base2gripper, self._t_gripper2camera,
                        fx, fy, cx, cy, bbox_px=bbox,
                        contour_pts_img=refine_meta.get('contour_pts_img'),
                        other_objects_xy=[xy for det_idx, xy in preliminary_xy.items() if det_idx != idx],
                        inbound_bounds=getattr(self, '_inbound_bounds', None),
                        prefer_canonical_corner=flip_live_scan and backside,
                        prefer_tier1_upright_corner=flip_live_scan and not backside,
                    )
                    if measured is not None:
                        gx, gy, gz, local_ox, local_oy, n_pts = measured
                        corner_flag = 2.0 if n_pts == 8 else 1.0
                        grasp_point_base = [gx, gy, gz, corner_flag]
                        if logger is not None and hasattr(logger, 'info'):
                            fold_tag = ' folded=True(꼭짓점외곽이동)' if n_pts == 8 else ''
                            logger.info(
                                f'[GRASP_PC] zone={zone_name} kind={pc_kind} '
                                f'center={[round(v, 1) for v in p_base.tolist()]} '
                                f'measured={[round(gx, 1), round(gy, 1), round(gz, 1)]} '
                                f'local_off=({local_ox:+.1f},{local_oy:+.1f}) pts={n_pts}{fold_tag}'
                            )
                        if debug_img is not None and t_cam2base is not None:
                            gp_c = t_cam2base @ np.array([gx, gy, gz, 1.0], dtype=np.float64)
                            if np.isfinite(gp_c).all() and gp_c[2] > 50.0:
                                gu = int(round(fx * gp_c[0] / gp_c[2] + cx))
                                gv = int(round(fy * gp_c[1] / gp_c[2] + cy))
                                cv2.circle(debug_img, (gu, gv), 10, (0, 165, 255), 3)
                                cv2.drawMarker(debug_img, (gu, gv), (0, 255, 255), cv2.MARKER_CROSS, 20, 2)
                                cv2.putText(
                                    debug_img, f'PC({gx:.0f},{gy:.0f})',
                                    (gu + 12, gv - 6), cv2.FONT_HERSHEY_SIMPLEX,
                                    0.55, (0, 165, 255), 2, cv2.LINE_AA,
                                )
            product = DetectedProduct(
                track_id=f'det_{idx}', yolo_class=yolo_cls, product_name=product_name,
                is_backside=backside, confidence=confidence, bbox_px=bbox,
                # 파지 깊이 보정은 로봇 실행기가 적용한다. Z는 표면 높이(mm)로 전달한다.
                pose_3d_base=[*p_base.tolist(), base_rz],
                grasp_width_mm=float(info.get('grasp_width_mm', 60.0)),
                status='NeedsReorientation' if backside else 'Normal',
                grasp_point_base=grasp_point_base,
                approach_vec=approach_vec,
            )
            items.append(dict(
                depth_mm=depth_mm,
                xy=(float(p_base[0]), float(p_base[1])),
                forced_layer=int(det.get('_stacked_layer', 0)),
                product=product,
            ))

        if debug_img is not None:
            try:
                if flip_live_zone:
                    debug_path, debug_tag = '/tmp/flip_zone_debug.jpg', 'flip_zone'
                elif inbound_scan:
                    debug_path, debug_tag = '/tmp/inbound_det_debug.jpg', 'inbound'
                else:
                    debug_path, debug_tag = '/tmp/display_grasp_debug.jpg', 'display'
                cv2.imwrite(debug_path, debug_img)
                cv2.imwrite('/tmp/last_grasp_debug.jpg', debug_img)
                PerceptionNode._archive_debug_image(debug_tag, debug_img)
            except Exception:
                pass
        items = assign_depth_layers(items, layer_gap_mm=self._layer_gap_mm)
        if zone_name == 'inbound_trial' and getattr(self, '_filter_overwhelming_height', True):
            items = filter_overwhelmingly_highest(
                items,
                overwhelming_gap_mm=getattr(self, '_overwhelming_gap_mm', 40.0),
                similar_tolerance_mm=getattr(self, '_height_similar_tolerance_mm', 25.0),
            )
        products = []
        for item in items:
            product = item['product']
            product.depth_layer = max(int(item['depth_layer']), int(item.get('forced_layer', 0)))
            products.append(product)

        front_indices = [idx for idx, product in enumerate(products) if not product.is_backside]
        if run_vlm_inspection and getattr(self, '_vlm_enabled', False) and front_indices:
            if color is not None:
                self._inspect_products(products, color, front_indices)
            else:
                self.get_logger().warning('2차 검수가 요청되었으나 컬러 프레임이 없어 Unjudgeable로 표시합니다.')
                for prod_idx in front_indices:
                    products[prod_idx].status = 'Unjudgeable'
        return products

    def _publish_markers_for_products(self, zone: str, products: list[DetectedProduct]) -> None:
        if hasattr(self, '_markers_pub') and self._markers_pub is not None:
            try:
                marker_list = []
                for p in products:
                    cat_info = lookup_catalog(self._catalog, p.product_name) or lookup_catalog(self._catalog, p.yolo_class)
                    w_m = float(cat_info.get('width_mm', 85.0))
                    h_m = float(cat_info.get('height_mm', 160.0))
                    d_m = float(cat_info.get('depth_mm', cat_info.get('size_mm', 40.0)))
                    if 'drink' in p.yolo_class.lower() or '토마토' in p.product_name:
                        dims_3d_m = [63.0, 208.0, 63.0] if p.pose_3d_base[2] < 40.0 or p.pose_3d_base[0] >= 500.0 else [63.0, 63.0, 208.0]
                    else:
                        dims_3d_m = [w_m, h_m, d_m]
                    gp_m = list(p.grasp_point_base[:3]) if len(p.grasp_point_base) >= 4 and p.grasp_point_base[3] > 0.5 else None
                    marker_list.append({
                        'track_id': p.track_id,
                        'label': p.product_name or p.yolo_class,
                        'yolo_class': p.yolo_class,
                        'is_backside': bool(p.is_backside),
                        'depth_layer': int(p.depth_layer),
                        'pose_mm': [float(v) for v in p.pose_3d_base[:4]],
                        'dims_mm': dims_3d_m,
                        'grasp_point_mm': gp_m,
                    })
                self._markers_pub.publish(String(data=json.dumps({'zone': zone, 'markers': marker_list})))
            except Exception:
                pass

    def _classify_global_view_zone(
        self,
        depth: np.ndarray,
        intrinsics: tuple[float, float, float, float],
        t_base2gripper: np.ndarray,
        view_idx: int,
    ) -> str | None:
        h, w = depth.shape[:2]
        fx, fy, cx, cy = intrinsics
        if fx > 0 and fy > 0 and h >= 20 and w >= 20:
            patch = depth[max(0, h // 2 - 30):min(h, h // 2 + 30), max(0, w // 2 - 30):min(w, w // 2 + 30)]
            valid = patch[np.isfinite(patch) & (patch > 150.0)]
            if valid.size:
                p_cam = pixel_to_camera_3d(w / 2.0, h / 2.0, float(np.median(valid)), fx, fy, cx, cy)
                p_base = camera_to_base_3d(p_cam, t_base2gripper, self._t_gripper2camera)
                tx, ty = float(p_base[0]), float(p_base[1])
                ib_b = getattr(self, '_inbound_bounds', None) or {}
                ix_lo, ix_hi = ib_b.get('x_range', [36.1, 425.7])
                iy_lo, iy_hi = ib_b.get('y_range', [-631.4, -341.3])
                if (float(ix_lo) - 50.0) <= tx <= (float(ix_hi) + 50.0) and (float(iy_lo) - 50.0) <= ty <= (float(iy_hi) + 50.0):
                    return 'inbound'
                if ty <= -320.0 and (tx <= 40.0 or tx >= 440.0):
                    return None
                if 140.0 <= tx <= 355.0 and -180.0 <= ty <= 270.0:
                    return 'flip_zone'
                if 280.0 <= tx <= 760.0 and ty > -300.0:
                    return 'display'
                return None
        if 4 <= view_idx <= 6:
            return 'inbound'
        if 10 <= view_idx <= 12:
            return 'flip_zone'
        if 13 <= view_idx <= 15:
            return 'display'
        return None

    @staticmethod
    def _merge_global_zone_products(zone_obs: dict[str, list[DetectedProduct]]) -> list[DetectedProduct]:
        merged: list[DetectedProduct] = []
        for zone_key in ('inbound', 'flip_zone', 'display'):
            zone_kept: list[DetectedProduct] = []
            for cand in zone_obs.get(zone_key, []):
                pose = list(cand.pose_3d_base)
                if len(pose) < 3:
                    continue
                px, py, pz = float(pose[0]), float(pose[1]), float(pose[2])
                if zone_key == 'display' and (px < 340.0 or py <= -300.0):
                    continue
                if zone_key == 'flip_zone' and (px < 145.0 or px > 345.0 or py < -170.0 or py > 270.0):
                    continue
                match_idx = None
                for i, kept in enumerate(zone_kept):
                    kx, ky, kz = [float(v) for v in kept.pose_3d_base[:3]]
                    if float(np.hypot(px - kx, py - ky)) <= 65.0 and abs(pz - kz) <= 35.0:
                        match_idx = i
                        break
                if match_idx is None:
                    zone_kept.append(deepcopy(cand))
                    continue
                prev = zone_kept[match_idx]
                prev_back = bool(prev.is_backside) or str(prev.yolo_class).lower() == 'product_back'
                cand_back = bool(cand.is_backside) or str(cand.yolo_class).lower() == 'product_back'
                # 정면 식별 우선, 동률이면 후속 정면뷰(예: scan_pose 15번 뷰)로 갱신해 왜곡을 줄인다.
                if (prev_back and not cand_back) or (prev_back == cand_back and float(cand.confidence) >= float(prev.confidence) - 0.15):
                    chosen = deepcopy(cand)
                    chosen.depth_layer = max(int(prev.depth_layer), int(cand.depth_layer))
                    zone_kept[match_idx] = chosen
                else:
                    prev.depth_layer = max(int(prev.depth_layer), int(cand.depth_layer))
            merged.extend(zone_kept)
        for idx, prod in enumerate(merged):
            prod.track_id = f'global_{idx}'
        return merged

    def _publish_world_3d(self) -> None:
        world_3d = getattr(self, '_world_3d', None)
        pub = getattr(self, '_world_3d_pub', None)
        if world_3d is None or pub is None:
            return
        payload = world_3d.to_web_payload(max_points=10000)
        pub.publish(String(data=json.dumps(payload, allow_nan=False, ensure_ascii=False)))

    @staticmethod
    def _load_zone_bounds(zones_path: Path) -> dict:
        try:
            import yaml
            zones = (yaml.safe_load(Path(zones_path).read_text(encoding='utf-8')) or {}).get('zones') or {}
            bounds = {}
            if isinstance(zones.get('inbound_box'), dict):
                bounds['inbound'] = zones['inbound_box']
            if isinstance(zones.get('display_area'), dict):
                bounds['display'] = zones['display_area']
            return bounds
        except Exception:
            return {}

    def _handle_multiview_scan(
        self, request: ScanWorkspace.Request, response: ScanWorkspace.Response
    ) -> ScanWorkspace.Response:
        world_3d = getattr(self, '_world_3d', None)
        if world_3d is None:
            world_3d = World3DModel(max_views=16, voxel_size_mm=6.0)
            self._world_3d = world_3d

        zone_cmd = request.zone.strip()
        sub_zone = zone_cmd.split(':', 1)[1].strip() if ':' in zone_cmd else 'all'
        if zone_cmd.startswith('multiview_begin'):
            world_3d.begin_multiview(zone=sub_zone or 'multiview')
            if (sub_zone or '') == 'global':
                self._global_zone_observations = {'inbound': [], 'flip_zone': [], 'display': []}
            response.success = True
            response.error_code = 'OK'
            return response

        if zone_cmd.startswith('multiview_finalize'):
            finished_zone = getattr(world_3d, '_pending_zone', '')
            zone_bounds = getattr(self, '_zone_bounds', {}).get(sub_zone)
            world_3d.finalize_multiview(zone_bounds=zone_bounds)
            self._publish_world_3d()
            if finished_zone == 'global':
                obs = getattr(self, '_global_zone_observations', {})
                merged = PerceptionNode._merge_global_zone_products(obs if isinstance(obs, dict) else {})
                self._last_global_scan_products = [deepcopy(p) for p in merged]
                self._global_zone_observations = {}
                response.products = merged
                PerceptionNode._publish_markers_for_products(self, 'all', merged)
            response.success = True
            response.error_code = 'OK'
            return response

        sub_zone = zone_cmd.split(':', 1)[1].strip() if ':' in zone_cmd else 'all'
        with self._lock:
            if self._pose_client is not None and hasattr(self, '_frame_ready'):
                scan_started_ns = self.get_clock().now().nanoseconds

                def _matched_mv_depth():
                    stamp = getattr(self, '_detection_stamp_ns', 0)
                    if stamp <= scan_started_ns:
                        return None
                    closest = min(
                        ((abs(ts - stamp), ts, frame)
                         for ts, frame in self._depth_frames if ts > scan_started_ns),
                        key=lambda item: item[:2], default=None,
                    )
                    return closest if closest is not None and closest[0] <= 150_000_000 else None

                mv_match = self._frame_ready.wait_for(_matched_mv_depth, timeout=3.0)
                depth = mv_match[2].copy() if mv_match is not None else (
                    None if self._latest_depth is None else self._latest_depth.copy()
                )
            else:
                depth = None if self._latest_depth is None else self._latest_depth.copy()
            color = None if self._latest_color is None else self._latest_color.copy()
            detections = self._latest_detections.copy()
            fx, fy, cx, cy = self._intrinsics
            has_camera_info = self._has_camera_info

        if depth is None or not depth.size:
            response.error_code = 'NO_DEPTH_FRAME'
            return response
        if self._t_gripper2camera is None:
            response.error_code = 'NO_CAMERA_CALIBRATION'
            return response
        if not has_camera_info:
            height, width = depth.shape[:2]
            cx, cy = width / 2.0, height / 2.0

        t_base2gripper = self._base_to_gripper(sub_zone)
        if t_base2gripper is None:
            response.error_code = 'NO_LIVE_ROBOT_POSE'
            return response

        raw_detections = list(detections)
        if color is not None and color.size > 0 and getattr(self, 'feature_pose', None) is not None:
            r_b2c = (t_base2gripper @ self._t_gripper2camera)[:3, :3]
            h_img, w_img = color.shape[:2]
            enriched: list[dict] = []
            for det in detections:
                if not isinstance(det, dict):
                    continue
                det_c = dict(det)
                bbox = det_c.get('bbox_px') or det_c.get('bbox')
                cls_name = str(det_c.get('class_name') or det_c.get('yolo_class') or det_c.get('product_name') or '').strip()
                if isinstance(bbox, (list, tuple)) and len(bbox) >= 4 and cls_name:
                    bx1, by1, bx2, by2 = [int(v) for v in bbox[:4]]
                    pad = max(12, int(0.10 * max(bx2 - bx1, by2 - by1)))
                    px1, py1 = max(0, bx1 - pad), max(0, by1 - pad)
                    px2, py2 = min(w_img, bx2 + pad), min(h_img, by2 + pad)
                    if py2 - py1 >= 20 and px2 - px1 >= 20:
                        roi = color[py1:py2, px1:px2]
                        if hasattr(self.feature_pose, 'estimate_front_or_back'):
                            resolved_cls, f_res = self.feature_pose.estimate_front_or_back(roi, cls_name)
                            if resolved_cls != cls_name:
                                det_c['class_name'] = resolved_cls
                        else:
                            f_res = self.feature_pose.estimate_from_crop(roi, cls_name)
                        if f_res.matched:
                            rad = float(np.deg2rad(f_res.rotation_deg - 90.0))
                            v_base = r_b2c @ np.array([np.cos(rad), np.sin(rad), 0.0], dtype=np.float64)
                            n_xy = float(np.hypot(v_base[0], v_base[1]))
                            if n_xy > 1e-4:
                                det_c['forward_xy'] = [round(float(v_base[0] / n_xy), 4), round(float(v_base[1] / n_xy), 4)]
                                det_c['forward_inliers'] = int(f_res.inliers)
                enriched.append(det_c)
            detections = enriched

        if zone_cmd.startswith('closeup_3d'):
            world_3d.refine_target_view(
                depth, color, (fx, fy, cx, cy), t_base2gripper, self._t_gripper2camera,
                detections=detections,
            )
            self._publish_world_3d()
            response.success = True
            response.error_code = 'OK'
            return response

        world_3d.add_view(
            depth, color, (fx, fy, cx, cy), t_base2gripper, self._t_gripper2camera,
            detections=detections,
        )
        if getattr(world_3d, '_pending_zone', '') == 'global':
            view_idx = len(getattr(world_3d, '_pending_cameras', []))
            v_zone = PerceptionNode._classify_global_view_zone(
                self, depth, (fx, fy, cx, cy), t_base2gripper, view_idx,
            )
            if v_zone in ('inbound', 'flip_zone', 'display'):
                try:
                    v_prods = PerceptionNode._extract_products_from_frame(
                        self,
                        v_zone,
                        depth,
                        color,
                        (fx, fy, cx, cy),
                        has_camera_info,
                        t_base2gripper,
                        raw_detections,
                        run_vlm_inspection=False,
                        write_debug=False,
                    )
                    obs = getattr(self, '_global_zone_observations', None)
                    if isinstance(obs, dict):
                        obs.setdefault(v_zone, []).extend(v_prods)
                except Exception as exc:
                    if hasattr(self, 'get_logger'):
                        self.get_logger().warning(f'전체 스캔 뷰({v_zone}) 검출 누적 실패: {exc}')
        response.success = True
        response.error_code = 'OK'
        return response

    @staticmethod
    def _is_pepero_backside_by_color(color: np.ndarray, bbox: list[int]) -> bool:
        """YOLO가 빼빼로 뒷면(영양정보 표)을 pepero_almond_front로 오분류한 경우 중앙부 HSV 분포로 판별한다."""
        if color is None or color.ndim != 3 or color.size == 0:
            return False
        h_img, w_img = color.shape[:2]
        x1, y1, x2, y2 = bbox
        cx, cy = (x1 + x2) // 2, (y1 + y2) // 2
        hw, hh = int((x2 - x1) * 0.35), int((y2 - y1) * 0.35)
        rx1, ry1 = max(0, cx - hw), max(0, cy - hh)
        rx2, ry2 = min(w_img, cx + hw), min(h_img, cy + hh)
        if rx2 - rx1 < 20 or ry2 - ry1 < 20:
            return False
        hsv = cv2.cvtColor(color[ry1:ry2, rx1:rx2], cv2.COLOR_BGR2HSV)
        h_ch, s_ch, v_ch = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
        if float(np.std(v_ch)) < 10.0:
            return False
        pale = float(np.mean((s_ch < 85) & (v_ch > 125)))
        dark_green = float(np.mean((h_ch >= 55) & (h_ch <= 98) & (s_ch > 90) & (v_ch < 130)))
        brown = float(np.mean((h_ch <= 30) & (s_ch > 80) & (v_ch > 40) & (v_ch < 170)))
        return pale >= 0.40 and brown <= 0.025 and dark_green <= 0.25

    @staticmethod
    def _is_postick_backside_by_color(color: np.ndarray, bbox: list[int]) -> bool:
        """YOLO가 포스틱 뒷면(하늘색 영역+영양성분표)을 postick_front로 오분류한 경우 고유 하늘색 패널 분포로 보정한다."""
        if color is None or color.ndim != 3 or color.size == 0:
            return False
        h_img, w_img = color.shape[:2]
        x1, y1, x2, y2 = bbox
        rx1, ry1 = max(0, x1), max(0, y1)
        rx2, ry2 = min(w_img, x2), min(h_img, y2)
        if rx2 - rx1 < 25 or ry2 - ry1 < 25:
            return False
        hsv = cv2.cvtColor(color[ry1:ry2, rx1:rx2], cv2.COLOR_BGR2HSV)
        h_ch, s_ch, v_ch = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
        if float(np.std(v_ch)) < 10.0:
            return False
        # 포스틱 뒷면 고유 하늘색 패널(실측: 앞면 sky<=0.022 / sky_sh<=0.117, 뒷면 sky>=0.136 / sky_sh>=0.354)
        sky = float(np.mean(
            (h_ch >= 92) & (h_ch <= 105) & (s_ch >= 65) & (s_ch <= 235) & (v_ch >= 115) & (v_ch <= 245)
        ))
        deep = float(np.mean((h_ch >= 106) & (h_ch <= 128) & (s_ch >= 90)))
        sky_share = sky / max(sky + deep, 1e-6)
        return sky >= 0.065 and sky_share >= 0.24

    @staticmethod
    def _detect_unmatched_tier2_drinks(
        color: np.ndarray,
        existing_boxes: list[list[int]],
    ) -> list[dict]:
        """scan_pose 2단 진열대 위 누운 토마토주스를 YOLO가 놓친 경우 붉은 병 몸통 색차로 보완 검출한다."""
        h_img, w_img = color.shape[:2]
        sx, sy = w_img / 1280.0, h_img / 720.0
        rx1, ry1 = int(round(520 * sx)), int(round(70 * sy))
        rx2, ry2 = int(round(1030 * sx)), int(round(390 * sy))
        if rx2 - rx1 < 80 or ry2 - ry1 < 80:
            return []
        roi = color[ry1:ry2, rx1:rx2]
        b, g, r = roi[:, :, 0].astype(np.int16), roi[:, :, 1].astype(np.int16), roi[:, :, 2].astype(np.int16)
        red = ((r > g + 28) & (r > b + 35) & (r > 70)).astype(np.uint8) * 255
        red = cv2.morphologyEx(red, cv2.MORPH_CLOSE, np.ones((45, 45), dtype=np.uint8))
        red = cv2.morphologyEx(red, cv2.MORPH_OPEN, np.ones((7, 7), dtype=np.uint8))
        contours, _ = cv2.findContours(red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        found: list[dict] = []
        for cnt in contours:
            if cv2.contourArea(cnt) < 3000.0 * sx * sy:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            cx_c, cy_c = rx1 + x + w / 2.0, ry1 + y + h / 2.0
            if any(ex1 <= cx_c <= ex2 and ey1 <= cy_c <= ey2 for ex1, ey1, ex2, ey2 in existing_boxes):
                continue
            bx1 = max(rx1, int(round(rx1 + x - 55 * sx)))
            by1 = max(ry1, int(round(ry1 + y - 75 * sy)))
            bx2 = min(rx2, int(round(rx1 + x + w + 55 * sx)))
            by2 = min(h_img - 1, int(round(ry1 + y + h + 65 * sy)))
            found.append({
                'class_name': 'drink_front',
                'conf': 0.85,
                'bbox_px': [bx1, by1, bx2, by2],
                'yaw_deg': 0.0,
                'is_backside': False,
            })
        return found

    @staticmethod
    def _detect_unmatched_inbound_back_boxes(
        color: np.ndarray,
        existing_boxes: list[list[int]],
        *,
        zone: str = 'inbound',
    ) -> list[dict]:
        """입고상자 또는 Flip Zone에서 YOLO가 놓친 뒷면(product_back) 상품을 LAB 색차 실루엣으로 보완 검출한다."""
        h_img, w_img = color.shape[:2]
        if zone == 'flip_zone':
            # 좌측 x < 0.32*w 영역은 로봇 베이스 플랜지(X≈84mm)가 찍히므로 탐색에서 제외한다.
            rx1, ry1 = int(0.32 * w_img), int(0.15 * h_img)
            rx2, ry2 = int(0.78 * w_img), int(0.85 * h_img)
        else:
            # 수직 스캔(ry=180°) 기준 골판지 입고상자 내부만 탐색해 우측 쇼핑백·상단 벽·좌측 폐기통 배경 혼입을 차단한다.
            rx1, ry1 = int(0.23 * w_img), int(0.16 * h_img)
            rx2, ry2 = int(0.75 * w_img), int(0.86 * h_img)
        if rx2 - rx1 < 100 or ry2 - ry1 < 100:
            return []
        max_contour_area = 0.30 * float((rx2 - rx1) * (ry2 - ry1))
        roi = color[ry1:ry2, rx1:rx2]
        lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB).astype(np.float32)
        bg = np.median(lab.reshape(-1, 3), axis=0)
        d_ab = np.hypot(lab[:, :, 1] - bg[1], lab[:, :, 2] - bg[2])
        d_l = np.abs(lab[:, :, 0] - bg[0])
        mask = ((d_ab > 14.0) | (d_l > 42.0)).astype(np.uint8) * 255
        if zone == 'flip_zone':
            # 우상단 1·3단 진열대 다리/선반 모서리(x>=930, y<220)가 Flip Zone 실루엣으로 잡히지 않도록 마스킹한다.
            cut_x = max(0, int(round(930 * w_img / 1280.0)) - rx1)
            cut_y = max(0, int(round(220 * h_img / 720.0)) - ry1)
            if cut_x < mask.shape[1] and cut_y > 0:
                mask[:min(cut_y, mask.shape[0]), cut_x:] = 0
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((7, 7), dtype=np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((19, 19), dtype=np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        # Flip Zone에서 세로로 직립한 빼빼로(실측 약 9700 px²)까지 놓치지 않도록 구역별 최소 면적을 분리한다.
        min_contour_area = 5500.0 if zone == 'flip_zone' else 9000.0
        found: list[dict] = []
        for cnt in contours:
            area = float(cv2.contourArea(cnt))
            if area < min_contour_area or area > max_contour_area:
                continue
            bx, by, bw, bh = cv2.boundingRect(cnt)
            x1, y1, x2, y2 = rx1 + bx, ry1 + by, rx1 + bx + bw, ry1 + by + bh
            cx_c, cy_c = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            # 이미 YOLO가 검출한 박스와 겹치면 중복 생성하지 않는다.
            overlaps = False
            for ex1, ey1, ex2, ey2 in existing_boxes:
                if ex1 <= cx_c <= ex2 and ey1 <= cy_c <= ey2:
                    overlaps = True
                    break
                ix1, iy1 = max(x1, ex1), max(y1, ey1)
                ix2, iy2 = min(x2, ex2), min(y2, ey2)
                inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
                union = max(1, (x2 - x1) * (y2 - y1) + (ex2 - ex1) * (ey2 - ey1) - inter)
                if inter / float(union) >= 0.25:
                    overlaps = True
                    break
            if overlaps:
                continue
            # 골판지 그림자 오탐 방지: 내부 픽셀 색차 또는 밝기차가 뚜렷한 실제 상품만 허용한다.
            cnt_mask = np.zeros((ry2 - ry1, rx2 - rx1), dtype=np.uint8)
            cv2.drawContours(cnt_mask, [cnt], -1, 255, cv2.FILLED)
            pts = cnt_mask > 0
            if float(np.median(d_ab[pts])) < 14.0 and float(np.median(d_l[pts])) < 40.0:
                continue
            hull = cv2.convexHull(cnt)
            _, (rw, rh), angle = cv2.minAreaRect(hull)
            if zone != 'flip_zone' and (max(rw, rh) > 420.0 or min(rw, rh) > 320.0):
                # 상자 바닥 전체가 단일 컨투어로 잡히는 오탐을 물리 단품 최대 크기 기준으로 차단한다.
                continue
            major = angle if rw > rh else angle + 90.0
            found.append({
                'class_name': 'product_back',
                'is_backside': True,
                'conf': 0.85,
                'bbox_px': [x1, y1, x2, y2],
                'yaw_deg': float(normalize_rz_deg(major + 90.0)),
                'rotated_wh_px': [float(min(rw, rh)), float(max(rw, rh))],
                '_fallback_back': True,
            })
        return found

    def _handle_closeup_scan(
        self, request: ScanWorkspace.Request, response: ScanWorkspace.Response
    ) -> ScanWorkspace.Response:
        """근접 촬영 자세에서 최신 RGB 1장으로 유통기한·오염만 재판독한다."""
        target_cls = request.zone.split(':', 1)[1].strip() if ':' in request.zone else ''
        with self._lock:
            seq_start = getattr(self, '_color_seq', 0)
            if seq_start > 0 and hasattr(self, '_frame_ready'):
                # 로봇 도착 직후 잔진동·자동노출 안정화를 위해 최신 컬러 프레임 6장 대기(~0.2초)
                self._frame_ready.wait_for(
                    lambda: getattr(self, '_color_seq', 0) >= seq_start + 6,
                    timeout=3.0,
                )
                if getattr(self, '_color_seq', 0) == seq_start:
                    self.get_logger().warning(
                        '근접 스캔 중 새 컬러 프레임이 수신되지 않았습니다 (RealSense 스트림 중단 확인).'
                    )
                    response.error_code = 'STALE_COLOR_FRAME'
                    return response
            color = None if self._latest_color is None else self._latest_color.copy()
            detections = self._latest_detections.copy()

        if color is None or not color.size:
            response.error_code = 'NO_COLOR_FRAME'
            return response

        h_img, w_img = color.shape[:2]
        crop_bbox = [int(0.15 * w_img), int(0.03 * h_img), int(0.85 * w_img), int(0.97 * h_img)]
        # 근접 프레임 중앙에 동일 클래스 YOLO 박스가 안정적으로 잡혔으면 해당 박스를 우선 사용한다.
        best_dist = float('inf')
        for det in detections:
            if not isinstance(det, dict):
                continue
            cls_name = str(det.get('class_name', '')).strip()
            if target_cls and cls_name.lower() != target_cls.lower():
                continue
            try:
                x1, y1, x2, y2 = [int(v) for v in det['bbox_px']]
            except (TypeError, ValueError, KeyError):
                continue
            if x1 >= x2 or y1 >= y2:
                continue
            cx_det, cy_det = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            if abs(cx_det - w_img / 2.0) <= 0.30 * w_img and abs(cy_det - h_img / 2.0) <= 0.30 * h_img:
                dist = float(np.hypot(cx_det - w_img / 2.0, cy_det - h_img / 2.0))
                if dist < best_dist:
                    best_dist = dist
                    crop_bbox = [max(0, x1), max(0, y1), min(w_img, x2), min(h_img, y2)]

        if target_cls.lower() in ('drink', 'drink_front', 'drink_lying', 'drink_standing'):
            # 토마토주스 근접 촬영 시 YOLO 박스가 하단 흰 뚜껑(유통기한 인쇄 부위)을 잘라내 Unreadable이 되는
            # 문제를 막기 위해 수직 전체 높이(0..h_img)와 좌우 45px 여유를 항상 포함한다.
            crop_bbox = [max(0, crop_bbox[0] - 45), 0, min(w_img, crop_bbox[2] + 45), h_img]

        yolo_cls = target_cls or 'product'
        info = lookup_catalog(self._catalog, yolo_cls)
        product_name = info.get('name') or info.get('display_name') or yolo_cls
        product = DetectedProduct(
            track_id='closeup_0',
            yolo_class=info.get('yolo_class', yolo_cls),
            product_name=product_name,
            is_backside=False,
            confidence=1.0,
            bbox_px=crop_bbox,
            pose_3d_base=[0.0, 0.0, 0.0, 0.0],
            grasp_width_mm=float(info.get('grasp_width_mm', 60.0)),
            status='Normal',
            depth_layer=1,
        )
        products = [product]
        if request.run_vlm_inspection and self._vlm_enabled:
            self._inspect_products(products, color, [0])

        if hasattr(self, 'get_logger'):
            self.get_logger().info(
                f'[CLOSEUP_INSPECT] cls={product.yolo_class} bbox={crop_bbox} '
                f'status={product.status} exp="{product.expiration_raw}" reason="{product.disposal_reason}"'
            )
            try:
                canvas = color.copy()
                x1, y1, x2, y2 = crop_bbox
                cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 255, 0), 2)
                txt = f'CLOSEUP {product.yolo_class} {product.status} exp={product.expiration_raw} {product.disposal_reason}'
                cv2.putText(canvas, txt, (x1, max(24, y1 + 24)), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2, cv2.LINE_AA)
                cv2.imwrite('/tmp/closeup_debug.jpg', canvas)
                PerceptionNode._archive_debug_image('closeup', canvas)
            except Exception:
                pass

        response.products = products
        response.success = True
        response.error_code = 'OK'
        return response

    @staticmethod
    def _draw_gripper_3d_overlay(
        canvas: np.ndarray,
        p_base: np.ndarray,
        base_rz_deg: float,
        open_width_mm: float,
        t_cam2base: np.ndarray,
        fx: float,
        fy: float,
        cx: float,
        cy: float,
    ) -> None:
        """실제 Doosan 하향 ZYZ(0, 180, -base_rz) 기준 RG2 두 핑거 끝단(±open/2)을 영상에 투영해 그린다."""
        cmd_rad = np.deg2rad(-float(base_rz_deg))
        # Rz(0) @ Ry(180) @ Rz(cmd_rz)의 tool_X = [-cos(cmd), +sin(cmd), 0]
        tool_x = np.array([-np.cos(cmd_rad), np.sin(cmd_rad), 0.0], dtype=np.float64)
        half_w = max(15.0, float(open_width_mm) * 0.5)
        pts_px = []
        for sign in (-1.0, 1.0):
            p_b = np.array([*(p_base + sign * half_w * tool_x), 1.0], dtype=np.float64)
            p_c = t_cam2base @ p_b
            if not np.isfinite(p_c).all() or p_c[2] <= 50.0:
                return
            pu = int(round(fx * p_c[0] / p_c[2] + cx))
            pv = int(round(fy * p_c[1] / p_c[2] + cy))
            pts_px.append((pu, pv))
        cv2.line(canvas, pts_px[0], pts_px[1], (0, 0, 255), 3)
        cv2.circle(canvas, pts_px[0], 6, (0, 0, 255), -1)
        cv2.circle(canvas, pts_px[1], 6, (0, 0, 255), -1)

    @staticmethod
    def _archive_debug_image(tag: str, img: np.ndarray, *, max_files: int = 60) -> None:
        """디버그 이미지가 다음 스캔에 덮어쓰여 유실되지 않도록 최근 60장을 타임스탬프별로 보존한다."""
        try:
            hist_dir = Path('/tmp/store_debug_history')
            hist_dir.mkdir(parents=True, exist_ok=True)
            now = time.time()
            stamp = time.strftime('%Y%m%d_%H%M%S', time.localtime(now))
            ms = int((now - int(now)) * 1000)
            cv2.imwrite(str(hist_dir / f'{stamp}_{ms:03d}_{tag}.jpg'), img)
            files = sorted(hist_dir.glob('*.jpg'))
            if len(files) > max_files:
                for old in files[:len(files) - max_files]:
                    old.unlink(missing_ok=True)
        except Exception:
            pass

    @staticmethod
    def _extract_3d_grasp_point(
        kind: str,
        box_pts_img: np.ndarray,
        depth: np.ndarray,
        ref_depth_mm: float,
        p_base: np.ndarray,
        base_rz_deg: float,
        t_base2gripper: np.ndarray,
        t_gripper2camera: np.ndarray,
        fx: float,
        fy: float,
        cx: float,
        cy: float,
        bbox_px: list[int] | None = None,
        contour_pts_img: np.ndarray | None = None,
        *,
        other_objects_xy: list[tuple[float, float]] | None = None,
        inbound_bounds: dict | None = None,
        prefer_canonical_corner: bool = False,
        prefer_tier1_upright_corner: bool = False,
    ) -> tuple[float, float, float, float, float, int] | None:
        """RGB 실루엣 실제 꼭짓점 끝단과 정렬된 3D 포인트 클라우드 높이를 결합해 포스틱 코너 / 빼빼로 하단 모서리 파지점을 직접 실측한다."""
        if box_pts_img is None or np.asarray(box_pts_img).shape != (4, 2) or depth is None or depth.size == 0:
            return None
        h_img, w_img = depth.shape[:2]
        pts_uv = np.asarray(box_pts_img, dtype=np.float64)
        center_uv = np.mean(pts_uv, axis=0)
        t_b2c = t_base2gripper @ t_gripper2camera
        rotation, origin = t_b2c[:3, :3], t_b2c[:3, 3]
        is_inbound = float(p_base[1]) < -335.0
        min_depth = 340.0 if is_inbound else 50.0
        nominal_z = -100.0 if is_inbound else 10.0
        floor_lo, floor_hi = (-112.0, -85.0) if is_inbound else (-5.0, 22.0)
        use_ray_plane = kind == 'postick' and abs(float(rotation[2, 2])) < 0.98 and (
            is_inbound or (float(p_base[0]) >= 350.0 and float(p_base[2]) < 100.0)
        )

        def rays_in_base(uv):
            return np.column_stack(((uv[:, 0] - cx) / fx, (uv[:, 1] - cy) / fy, np.ones(len(uv)))) @ rotation.T

        def project(uv, plane_z=None):
            rays = rays_in_base(uv)
            distance = np.full(len(uv), float(ref_depth_mm))
            if plane_z is not None:
                valid_dir = np.abs(rays[:, 2]) > 0.1
                np.divide(plane_z - origin[2], rays[:, 2], out=distance, where=valid_dir)
                distance[distance <= 100.0] = ref_depth_mm
            return origin + distance[:, None] * rays

        def sample_z(uv, inward_px, depth_tolerance, *, percentile=50.0):
            delta = center_uv - uv
            dist = float(np.linalg.norm(delta))
            sample = uv + delta * (min(inward_px, dist) / dist) if dist > 1e-3 else uv
            col = int(np.clip(round(sample[0]), 0, w_img - 1))
            row = int(np.clip(round(sample[1]), 0, h_img - 1))
            x_lo, y_lo = max(0, col - 4), max(0, row - 4)
            patch = depth[y_lo:row + 5, x_lo:col + 5]
            valid = np.isfinite(patch) & (patch >= min_depth) & (np.abs(patch - ref_depth_mm) <= depth_tolerance)
            if np.count_nonzero(valid) < 3:
                return float('nan')
            rows, cols = np.nonzero(valid)
            z = origin[2] + patch[valid] * rays_in_base(np.column_stack((cols + x_lo, rows + y_lo)))[:, 2]
            return float(np.percentile(z, percentile))

        measured_corner_z = np.array([sample_z(uv, 18.0, 95.0) for uv in pts_uv])
        plane_z = np.where(np.isfinite(measured_corner_z) & (measured_corner_z > floor_hi), measured_corner_z, nominal_z)
        pts_base = project(pts_uv, plane_z if use_ray_plane else None)
        pts_base_z = np.where(np.isfinite(measured_corner_z), measured_corner_z, project(pts_uv)[:, 2])
        if use_ray_plane:
            p_base[:2] = np.mean(pts_base[:, :2], axis=0)

        zyz_rad = np.deg2rad(-float(base_rz_deg))
        cos_r, sin_r = float(np.cos(zyz_rad)), float(np.sin(zyz_rad))

        def local_xy(points):
            dx, dy = (points[:, :2] - p_base[:2]).T
            return dx * cos_r - dy * sin_r, dx * sin_r + dy * cos_r

        lx, ly = local_xy(pts_base)
        if kind == 'postick':
            bounds = inbound_bounds or {}
            x_lo, x_hi = bounds.get('x_range', [36.1, 425.7])
            y_lo, y_hi = bounds.get('y_range', [-631.4, -341.3])
            y_hi = min(y_hi, -341.3)
            contour = np.asarray(contour_pts_img, dtype=np.float64).reshape(-1, 2) if contour_pts_img is not None else None
            candidates = []
            for idx, (sx, sy, yaw_off) in enumerate(((1, -1, -45), (-1, 1, 135), (-1, -1, 45), (1, 1, -135))):
                quadrant = (sx * lx > 0) & (sy * ly > 0)
                if not np.any(quadrant):
                    continue
                q = int(np.argmax(np.where(quadrant, sx * lx + sy * ly, -np.inf)))
                tip_uv = pts_uv[q]
                lx_tip, ly_tip = float(lx[q]), float(ly[q])
                if contour is not None and len(contour):
                    c_lx, c_ly = local_xy(project(contour, plane_z[q] if use_ray_plane else None))
                    sector = (sx * c_lx > 25.0) & (sy * c_ly > 40.0)
                    if np.any(sector):
                        tip = int(np.argmax(np.where(sector, sx * c_lx + sy * c_ly, -np.inf)))
                        tip_uv = contour[tip]
                        lx_tip, ly_tip = float(c_lx[tip]), float(c_ly[tip])

                raw_z = measured_corner_z[q]
                corner_lifted = (
                    (is_inbound and float(p_base[2]) < -42.0 and raw_z > -93.0)
                    or (not is_inbound and float(p_base[2]) < 100.0 and raw_z > 18.0)
                )
                pad_bite_xy = 10.0 if corner_lifted else 14.0
                ox, oy = lx_tip - sx * pad_bite_xy, ly_tip - sy * pad_bite_xy
                if not (25.0 <= sx * ox <= 95.0 and 45.0 <= sy * oy <= 128.0):
                    continue
                gx = float(p_base[0]) + ox * cos_r + oy * sin_r
                gy = float(p_base[1]) - ox * sin_r + oy * cos_r
                gz = sample_z(
                    tip_uv,
                    10.0 if is_inbound else 14.0,
                    105.0,
                    percentile=25.0 if is_inbound else 50.0,
                )
                measured = bool(np.isfinite(gz) or np.isfinite(raw_z))
                if not np.isfinite(gz) or gz < floor_lo:
                    gz = raw_z if np.isfinite(raw_z) else nominal_z
                if is_inbound:
                    gz = float(np.clip(gz, -108.0, max(-108.0, float(p_base[2]) + 6.0)))
                else:
                    gz = float(np.clip(gz, 3.0, 42.0))
                folded = corner_lifted or abs(lx_tip) < 71.5 or abs(ly_tip) < 101.5 or gz > (-93.0 if is_inbound else 16.0)

                radius = float(np.hypot(gx, gy))
                reachable = 225.0 <= radius <= 615.0
                if is_inbound:
                    yaw = zyz_rad + np.deg2rad(yaw_off)
                    ex = 45.0 * abs(np.cos(yaw)) + 16.0 * abs(np.sin(yaw))
                    ey = 45.0 * abs(np.sin(yaw)) + 16.0 * abs(np.cos(yaw))
                    margin = min(gx - ex - x_lo, x_hi - gx - ex, gy - ey - y_lo, y_hi - gy - ey)
                    obstacle_ok = margin >= 5.0
                else:
                    y_shelf_max = 60.0 if float(p_base[0]) >= 350.0 else 95.0
                    margin = min(490.0 - gx, y_shelf_max - gy, gy + 298.0)
                    obstacle_ok = margin > 0.0
                neighbor = min(
                    (float(np.hypot(gx - x, gy - y)) for x, y in (other_objects_xy or ())),
                    default=float('inf'),
                )
                tier1_dest_ok = (not prefer_tier1_upright_corner) or (oy > 0.0)
                score = (
                    reachable and obstacle_ok and neighbor >= 95.0 and tier1_dest_ok,
                    reachable and obstacle_ok and neighbor >= 95.0,
                    reachable, obstacle_ok,
                    tier1_dest_ok,
                    neighbor >= 95.0,
                    measured, 225.0 <= radius <= 565.0,
                    round(min(neighbor, 150.0), 1),
                    round(min(margin, 80.0), 1),
                    -idx,
                )
                result = gx, gy, gz, ox, oy, (8 if folded else 4)
                if prefer_canonical_corner and idx == 0:
                    return result
                candidates.append((score, result))
            if prefer_canonical_corner or not candidates:
                return None
            return max(candidates, key=lambda candidate: candidate[0])[1]

        if kind == 'pepero':
            # 실제 측정된 하단 2개 꼭짓점(ly 최소 2개)의 중점으로 하단 모서리 끝단을 직접 측정한다.
            bottom_idx = np.argsort(ly)[:2]
            ly_edge = float(np.mean(ly[bottom_idx]))
            # 중력 힌지 반전 성공률을 극대화하기 위해 실측 하단 모서리 끝선 정위치(edge≈81.5~82mm)를 파지한다.
            ly_tcp = ly_edge
            if not (-100.0 <= ly_tcp <= -55.0):
                return None
            gx = float(p_base[0]) + ly_tcp * sin_r
            gy = float(p_base[1]) + ly_tcp * cos_r
            gz = float(np.mean(pts_base_z[bottom_idx]))
            return gx, gy, gz, 0.0, ly_tcp, 4

        return None

    @staticmethod
    def _estimate_single_layer_tilt_z_3d(
        depth: np.ndarray,
        bbox: list[int],
        p_base: np.ndarray,
        base_rz_deg: float,
        t_base2cam: np.ndarray,
        fx: float,
        fy: float,
        cx: float,
        cy: float,
        *,
        out_meta: dict | None = None,
    ) -> tuple[float, float, float] | None:
        """단층 입고 상품(빼빼로·누운 주스·뒷면 상자)이 벽·타 상품에 기대어 기울어진 경우 3D 평면·대칭 파지 구간 평균 Z를 계산한다."""
        h_img, w_img = depth.shape[:2]
        x1, y1, x2, y2 = (
            max(0, int(bbox[0])),
            max(0, int(bbox[1])),
            min(w_img, int(bbox[2])),
            min(h_img, int(bbox[3])),
        )
        if (x2 - x1) < 20 or (y2 - y1) < 20 or t_base2cam.shape != (4, 4):
            return None
        roi_d = depth[y1:y2, x1:x2].astype(np.float64)
        valid = np.isfinite(roi_d) & (roi_d > 150.0) & (roi_d < 1200.0)
        if int(np.count_nonzero(valid)) < 60:
            return None
        vv, uu = np.nonzero(valid)
        z_c = roi_d[vv, uu]
        x_c = ((uu.astype(np.float64) + float(x1)) - float(cx)) * z_c / float(fx)
        y_c = ((vv.astype(np.float64) + float(y1)) - float(cy)) * z_c / float(fy)
        pts_base = np.column_stack((x_c, y_c, z_c)) @ t_base2cam[:3, :3].T + t_base2cam[:3, 3]

        cxb, cyb, cz0 = float(p_base[0]), float(p_base[1]), float(p_base[2])
        rad = np.deg2rad(float(base_rz_deg))
        u_short = np.array([np.cos(rad), np.sin(rad)], dtype=np.float64)
        u_long = np.array([-np.sin(rad), np.cos(rad)], dtype=np.float64)
        rel_xy = pts_base[:, :2] - np.array([cxb, cyb], dtype=np.float64)
        s_coord = rel_xy @ u_short
        l_coord = rel_xy @ u_long

        in_corr = (
            (pts_base[:, 0] >= 15.0) & (pts_base[:, 0] <= 445.0)
            & (pts_base[:, 1] >= -650.0) & (pts_base[:, 1] <= -330.0)
            & (pts_base[:, 2] >= -104.0) & (pts_base[:, 2] <= 55.0)
            & (np.abs(pts_base[:, 2] - cz0) <= 32.0)
            & (np.abs(s_coord) <= 40.0) & (np.abs(l_coord) <= 24.0)
        )
        corr_pts = pts_base[in_corr]
        if len(corr_pts) < 40:
            return None
        corr_s = s_coord[in_corr]

        def _trimmed_mean(vals: np.ndarray) -> float:
            if vals.size < 8:
                return float(np.mean(vals))
            sv = np.sort(vals)
            k = int(0.15 * sv.size)
            return float(np.mean(sv[k:sv.size - k]))

        left_z = corr_pts[corr_s < -3.0, 2]
        right_z = corr_pts[corr_s > 3.0, 2]
        if left_z.size >= 8 and right_z.size >= 8:
            z_corr = 0.5 * (_trimmed_mean(left_z) + _trimmed_mean(right_z))
            roll_dz = abs(_trimmed_mean(left_z) - _trimmed_mean(right_z))
        else:
            z_corr = _trimmed_mean(corr_pts[:, 2])
            roll_dz = 0.0

        czb = z_corr
        tilt_deg = 0.0
        p0 = np.mean(corr_pts, axis=0)
        _, _, vh = np.linalg.svd(corr_pts[::max(1, len(corr_pts) // 600)] - p0, full_matrices=False)
        normal = vh[-1]
        if normal[2] < 0.0:
            normal = -normal
        inliers = np.abs((corr_pts - p0) @ normal) <= 4.0
        if int(np.count_nonzero(inliers)) >= 35:
            core = corr_pts[inliers]
            p0 = np.mean(core, axis=0)
            _, _, vh = np.linalg.svd(core[::max(1, len(core) // 600)] - p0, full_matrices=False)
            normal = vh[-1]
            if normal[2] < 0.0:
                normal = -normal
        plane_mad = float(np.median(np.abs((corr_pts - p0) @ normal)))
        if normal[2] >= 0.55 and plane_mad <= 5.5:
            tilt_deg = float(np.rad2deg(np.arccos(np.clip(normal[2], -1.0, 1.0))))
            if out_meta is not None:
                out_meta['normal'] = [float(normal[0]), float(normal[1]), float(normal[2])]
                out_meta['tilt_deg'] = round(tilt_deg, 1)
        if normal[2] >= 0.85 and plane_mad <= 4.5:
            z_plane_c = float(
                p0[2] - (normal[0] * (cxb - p0[0]) + normal[1] * (cyb - p0[1])) / normal[2]
            )
            roll_dz = float(
                abs((normal[0] * u_short[0] + normal[1] * u_short[1]) / normal[2]) * 80.0
            )
            if abs(z_plane_c - z_corr) <= 6.0:
                czb = z_plane_c
        if roll_dz > 4.0:
            czb -= min(3.0, 0.22 * roll_dz)
        if abs(czb - cz0) > 18.0:
            return None
        return float(czb), round(tilt_deg, 1), round(roll_dz, 1)

    @staticmethod
    def _estimate_inbound_approach_vec_3d(
        depth: np.ndarray,
        bbox: list[int],
        t_base2cam: np.ndarray,
        fx: float,
        fy: float,
        cx: float,
        cy: float,
        p_base: np.ndarray,
        *,
        mode: str | None = None,
        is_postick: bool = False,
        stacked_top_info: dict | None = None,
        tilt_meta: dict | None = None,
        max_tilt_deg: float = 50.0,
        min_tilt_deg: float = 4.0,
    ) -> list[float]:
        """입고상자 내 기울어진 상품 표면의 3D 법선 벡터(approach_vec, 베이스 좌표계 az<0)를 계산한다."""
        normal: np.ndarray | None = None
        if isinstance(stacked_top_info, dict) and stacked_top_info.get('plane_normal') is not None:
            cand = np.asarray(stacked_top_info['plane_normal'], dtype=np.float64)
            if cand.shape == (3,) and np.isfinite(cand).all():
                normal = cand
        elif isinstance(tilt_meta, dict) and tilt_meta.get('normal') is not None:
            cand = np.asarray(tilt_meta['normal'], dtype=np.float64)
            if cand.shape == (3,) and np.isfinite(cand).all():
                normal = cand

        if normal is None and depth is not None and depth.size > 0 and t_base2cam.shape == (4, 4) and fx > 0 and fy > 0:
            h_img, w_img = depth.shape[:2]
            x1 = max(0, int(bbox[0]))
            y1 = max(0, int(bbox[1]))
            x2 = min(w_img, int(bbox[2]))
            y2 = min(h_img, int(bbox[3]))
            if (x2 - x1) >= 20 and (y2 - y1) >= 20:
                roi_d = depth[y1:y2, x1:x2].astype(np.float64)
                valid = np.isfinite(roi_d) & (roi_d > 150.0) & (roi_d < 1200.0)
                if int(np.count_nonzero(valid)) >= 50:
                    vv, uu = np.nonzero(valid)
                    z_c = roi_d[vv, uu]
                    x_c = ((uu.astype(np.float64) + float(x1)) - float(cx)) * z_c / float(fx)
                    y_c = ((vv.astype(np.float64) + float(y1)) - float(cy)) * z_c / float(fy)
                    pts_base = np.column_stack((x_c, y_c, z_c)) @ t_base2cam[:3, :3].T + t_base2cam[:3, 3]
                    in_box = (
                        (pts_base[:, 0] >= 15.0) & (pts_base[:, 0] <= 445.0)
                        & (pts_base[:, 1] >= -650.0) & (pts_base[:, 1] <= -330.0)
                        & (pts_base[:, 2] >= -104.0) & (pts_base[:, 2] <= 150.0)
                    )
                    pts_in = pts_base[in_box]
                    if len(pts_in) >= 40:
                        cluster = extract_main_cluster(pts_in, eps_mm=24.0)
                        if mode == 'bottle' and len(cluster) >= 35:
                            body_pts, _ = PerceptionNode._extract_bottle_body_points_3d(cluster)
                            p_c, cand_n, _, front_pts = _fit_box_front_plane(body_pts)
                            if cand_n[2] >= 0.45 and len(front_pts) >= 20:
                                normal = cand_n
                            else:
                                cand_n = _estimate_surface_normal(body_pts)
                                if cand_n[2] >= 0.45:
                                    normal = cand_n
                        elif is_postick and len(cluster) >= 45:
                            p_c, cand_n, _, front_pts = _fit_box_front_plane(cluster)
                            if cand_n[2] >= 0.55 and len(front_pts) >= 30:
                                tilt_raw = float(np.rad2deg(np.arccos(np.clip(cand_n[2], -1.0, 1.0))))
                                mad = float(np.median(np.abs((front_pts - p_c) @ cand_n)))
                                if tilt_raw >= 8.0 and mad <= 6.5:
                                    normal = cand_n
                        elif len(cluster) >= 45:
                            p_c, cand_n, _, front_pts = _fit_box_front_plane(cluster)
                            if cand_n[2] >= 0.20 and len(front_pts) >= 25:
                                mad = float(np.median(np.abs((front_pts - p_c) @ cand_n)))
                                if mad <= 8.0:
                                    normal = cand_n

        if normal is None or not np.isfinite(normal).all():
            return [0.0, 0.0, 0.0]
        app_vec, _, eff_tilt = compute_clamped_approach(normal, max_tilt_deg=max_tilt_deg)
        eff_min_tilt = max(min_tilt_deg, 8.0) if is_postick else min_tilt_deg
        if eff_tilt <= eff_min_tilt or app_vec[2] >= -0.1:
            return [0.0, 0.0, 0.0]
        return [round(float(app_vec[0]), 4), round(float(app_vec[1]), 4), round(float(app_vec[2]), 4)]

    @staticmethod
    def _extract_bottle_body_points_3d(
        cluster: np.ndarray,
        cap_dir_xy_hint: tuple[float, float] | None = None,
    ) -> tuple[np.ndarray, tuple[float, float] | None]:
        """토마토주스(208mm) 전체 3D 점군에서 둥글고 볼록한 상단 어깨·병목(~55mm)을 제외한 평평한 사각 몸통 점군만 추출한다."""
        if len(cluster) < 24:
            return cluster, cap_dir_xy_hint
        center, _, eigvecs = _pca_3d(cluster)
        axis_3d = eigvecs[:, 2].astype(np.float64)
        n_ax = float(np.linalg.norm(axis_3d))
        if n_ax < 1e-6:
            return cluster, cap_dir_xy_hint
        axis_3d /= n_ax
        s_vals = (cluster - center) @ axis_3d
        s_min, s_max = float(np.percentile(s_vals, 2.0)), float(np.percentile(s_vals, 98.0))
        span_mm = s_max - s_min

        cap_dir = cap_dir_xy_hint
        if cap_dir is None and span_mm >= 60.0:
            # 경사 높이에 왜곡되지 않도록 3D 장축(axis_3d)에 직교하는 양 끝단 횡폭(eigvecs[:, 1])과
            # 평면 곡률 잔차로 좁고 둥근 어깨·뚜껑 쪽을 판별한다.
            u_lat = eigvecs[:, 1].astype(np.float64)
            lat_vals = (cluster - center) @ u_lat
            pos_m = s_vals >= (s_max - 0.35 * span_mm)
            neg_m = s_vals <= (s_min + 0.35 * span_mm)
            if int(np.count_nonzero(pos_m)) >= 8 and int(np.count_nonzero(neg_m)) >= 8:
                w_pos = float(np.percentile(lat_vals[pos_m], 95.0) - np.percentile(lat_vals[pos_m], 5.0))
                w_neg = float(np.percentile(lat_vals[neg_m], 95.0) - np.percentile(lat_vals[neg_m], 5.0))
                if abs(w_pos - w_neg) >= 5.0:
                    sign = 1.0 if w_pos < w_neg else -1.0
                else:
                    p_c, n_dom, _, _ = _fit_box_front_plane(cluster)
                    res_abs = np.abs((cluster - p_c) @ n_dom)
                    mad_pos = float(np.median(res_abs[pos_m]))
                    mad_neg = float(np.median(res_abs[neg_m]))
                    sign = 1.0 if mad_pos >= mad_neg else -1.0
                ax_sign = axis_3d * sign
                ln_xy = float(np.hypot(ax_sign[0], ax_sign[1]))
                if ln_xy > 1e-4:
                    cap_dir = (round(float(ax_sign[0] / ln_xy), 4), round(float(ax_sign[1] / ln_xy), 4))
            if cap_dir is None:
                major_xy = axis_3d[:2]
                m_norm = float(np.hypot(major_xy[0], major_xy[1]))
                if m_norm > 1e-4:
                    cap_dir = estimate_bottle_cap_direction(cluster, center[:2], major_xy / m_norm)

        if cap_dir is not None:
            cap_dot = float(axis_3d[0] * cap_dir[0] + axis_3d[1] * cap_dir[1])
            if cap_dot < 0.0:
                axis_3d = -axis_3d
                s_vals = -s_vals
                s_min, s_max = -s_max, -s_min
        if cap_dir is not None and span_mm > 135.0:
            # 전체 길이(208mm) 중 상단 어깨·뚜껑 ~55mm를 제외해 평평한 사각 몸통 정면만 남긴다.
            trim_mm = min(65.0, max(40.0, span_mm - 120.0))
            body = cluster[s_vals <= (s_max - trim_mm)]
            if len(body) >= 24:
                return body, cap_dir
        return cluster, cap_dir

    @staticmethod
    def _refine_inbound_bottle_body_3d(
        depth: np.ndarray,
        bbox: list[int],
        p_base: np.ndarray,
        base_rz_deg: float,
        t_base2cam: np.ndarray,
        fx: float,
        fy: float,
        cx: float,
        cy: float,
        *,
        color: np.ndarray | None = None,
        feat_res: FeaturePoseResult | None = None,
    ) -> dict | None:
        """기대어져 기울거나 상단만 잘린 토마토주스의 평평한 사각 몸통 정면 중심과 법선 벡터를 직접 복원한다."""
        if depth is None or depth.size == 0 or t_base2cam.shape != (4, 4) or fx <= 0 or fy <= 0:
            return None
        h_img, w_img = depth.shape[:2]
        x1, y1 = max(0, int(bbox[0])), max(0, int(bbox[1]))
        x2, y2 = min(w_img, int(bbox[2])), min(h_img, int(bbox[3]))
        if (x2 - x1) < 20 or (y2 - y1) < 20:
            return None
        roi_d = depth[y1:y2, x1:x2].astype(np.float64)
        valid = np.isfinite(roi_d) & (roi_d > 150.0) & (roi_d < 1200.0)
        if int(np.count_nonzero(valid)) < 45:
            return None
        vv, uu = np.nonzero(valid)
        z_c = roi_d[vv, uu]
        x_c = ((uu.astype(np.float64) + float(x1)) - float(cx)) * z_c / float(fx)
        y_c = ((vv.astype(np.float64) + float(y1)) - float(cy)) * z_c / float(fy)
        pts_base = np.column_stack((x_c, y_c, z_c)) @ t_base2cam[:3, :3].T + t_base2cam[:3, 3]
        in_box = (
            (pts_base[:, 0] >= 15.0) & (pts_base[:, 0] <= 445.0)
            & (pts_base[:, 1] >= -650.0) & (pts_base[:, 1] <= -330.0)
            & (pts_base[:, 2] >= -104.0) & (pts_base[:, 2] <= 90.0)
        )
        pts_in = pts_base[in_box]
        if len(pts_in) < 40:
            return None
        # 병 몸통(Ø63mm) 폭 여유(±45mm) 복도로 옆 물품(포스틱 등) 날개를 배제하고 전 길이를 유지한다.
        rad_b = np.deg2rad(float(base_rz_deg))
        u_short = np.array([np.cos(rad_b), np.sin(rad_b)], dtype=np.float64)
        rel_s = np.abs((pts_in[:, :2] - p_base[:2]) @ u_short)
        corridor = pts_in[rel_s <= 45.0]
        seed_pts = corridor if len(corridor) >= 35 else pts_in
        cluster = extract_main_cluster(seed_pts, eps_mm=24.0)
        if len(cluster) < 30:
            return None

        cap_hint: tuple[float, float] | None = None
        if feat_res is not None and feat_res.matched:
            rad_cap = np.deg2rad(float(feat_res.rotation_deg) - 90.0)
            v_cap = t_base2cam[:3, :3] @ np.array([np.cos(rad_cap), np.sin(rad_cap), 0.0], dtype=np.float64)
            ln = float(np.hypot(v_cap[0], v_cap[1]))
            if ln > 1e-4:
                cap_hint = (float(v_cap[0] / ln), float(v_cap[1] / ln))
        if color is not None and color.ndim == 3 and color.shape[:2] == depth.shape[:2] and cap_hint is None:
            # 적갈색 어깨/흰 뚜껑 색상으로 뚜껑 방향 판별
            _, _, ev_c = _pca_3d(cluster)
            ax_xy = ev_c[:2, 2]
            ax_n = float(np.hypot(ax_xy[0], ax_xy[1]))
            if ax_n > 1e-4:
                u_l = ax_xy / ax_n
                c_xy = np.mean(cluster[:, :2], axis=0)
                # bbox 내부 픽셀의 적색·백색 분포 투영으로 뚜껑 쪽(+/-) 보정
                roi_bgr = color[y1:y2, x1:x2]
                b_ch, g_ch, r_ch = roi_bgr[vv, uu].T.astype(np.int16)
                is_cap_px = ((r_ch > g_ch + 20) & (r_ch > b_ch + 22) & (r_ch > 38) & (g_ch < 85)) | (
                    (np.minimum(np.minimum(b_ch, g_ch), r_ch) > 175)
                    & ((np.maximum(np.maximum(b_ch, g_ch), r_ch) - np.minimum(np.minimum(b_ch, g_ch), r_ch)) < 45)
                )
                cap_mask = in_box & is_cap_px
                if int(np.count_nonzero(cap_mask)) >= 12:
                    cap_proj = float(np.median((pts_base[cap_mask, :2] - c_xy) @ u_l))
                    if abs(cap_proj) >= 15.0:
                        sign = 1.0 if cap_proj >= 0.0 else -1.0
                        cap_hint = (float(u_l[0] * sign), float(u_l[1] * sign))

        body_pts, cap_dir = PerceptionNode._extract_bottle_body_points_3d(cluster, cap_dir_xy_hint=cap_hint)
        body_center, body_normal, _, front_pts = _fit_box_front_plane(body_pts)
        if body_normal[2] < 0.0:
            body_normal = -body_normal
        if body_normal[2] < 0.45 or len(front_pts) < 18:
            return None
        tilt_deg = float(np.rad2deg(np.arccos(np.clip(body_normal[2], -1.0, 1.0))))
        drift_toward_cap = (
            float((p_base[0] - body_center[0]) * cap_dir[0] + (p_base[1] - body_center[1]) * cap_dir[1])
            if cap_dir is not None else 0.0
        )
        # 기대어 기울었거나(4° 초과) 기존 점이 볼록한 상단/뚜껑 쪽(+12mm 이상)으로 치우친 경우 몸통 정면 중심으로 교정
        if tilt_deg <= 4.0 and drift_toward_cap <= 12.0 and float(p_base[2] - body_center[2]) <= 12.0:
            return None
        try:
            t_cam2base = np.linalg.inv(t_base2cam)
        except np.linalg.LinAlgError:
            return None
        p_cam = t_cam2base @ np.array([body_center[0], body_center[1], body_center[2], 1.0], dtype=np.float64)
        if not np.isfinite(p_cam).all() or p_cam[2] <= 100.0:
            return None
        return {
            'p_base': body_center.astype(np.float64),
            'u': float(fx * p_cam[0] / p_cam[2] + cx),
            'v': float(fy * p_cam[1] / p_cam[2] + cy),
            'depth_mm': float(p_cam[2]),
            'normal': [float(body_normal[0]), float(body_normal[1]), float(body_normal[2])],
            'tilt_deg': round(tilt_deg, 1),
        }

    @staticmethod
    def _extract_inbound_top_layer_3d(
        depth: np.ndarray,
        bbox: list[int],
        t_base2cam: np.ndarray,
        fx: float,
        fy: float,
        cx: float,
        cy: float,
        *,
        color: np.ndarray | None = None,
        debug_canvas: np.ndarray | None = None,
    ) -> dict | None:
        """입고상자 적층 시 3D 평면 피팅(SVD)·단차 경계 분리 및 대칭 파지 구간 평균 Z로 최상층만 정밀 분리한다."""
        h_img, w_img = depth.shape[:2]
        x1, y1, x2, y2 = (
            max(0, int(bbox[0])),
            max(0, int(bbox[1])),
            min(w_img, int(bbox[2])),
            min(h_img, int(bbox[3])),
        )
        bw, bh = x2 - x1, y2 - y1
        if bw < 30 or bh < 30 or t_base2cam.shape != (4, 4):
            return None
        roi_d = depth[y1:y2, x1:x2].astype(np.float64)
        valid = np.isfinite(roi_d) & (roi_d > 150.0) & (roi_d < 1200.0)
        if int(np.count_nonzero(valid)) < 120:
            return None

        vv, uu = np.nonzero(valid)
        z_c = roi_d[vv, uu]
        x_c = ((uu.astype(np.float64) + float(x1)) - float(cx)) * z_c / float(fx)
        y_c = ((vv.astype(np.float64) + float(y1)) - float(cy)) * z_c / float(fy)
        pts_base = np.column_stack((x_c, y_c, z_c)) @ t_base2cam[:3, :3].T + t_base2cam[:3, 3]

        # 입고상자 내부이면서 바닥(-115mm)보다 11mm 이상 솟아오른 실제 상품 3D 점군만 추출
        in_box = (
            (pts_base[:, 0] >= 15.0)
            & (pts_base[:, 0] <= 445.0)
            & (pts_base[:, 1] >= -650.0)
            & (pts_base[:, 1] <= -330.0)
            & (pts_base[:, 2] >= -104.0)
            & (pts_base[:, 2] <= 80.0)
        )
        if int(np.count_nonzero(in_box)) < 100:
            return None

        in_vv = vv[in_box]
        in_uu = uu[in_box]
        in_pts = pts_base[in_box]
        z_obj = in_pts[:, 2]
        z_p92 = float(np.percentile(z_obj, 92))
        z_p20 = float(np.percentile(z_obj, 20))
        # 단층 저고도 상품은 불필요한 연산 없이 즉시 반환(속도 최적화)
        if z_p92 < -78.0 or (z_p92 < -46.0 and (z_p92 - z_p20) < 16.0):
            return None

        z_map = np.full((bh, bw), -999.0, dtype=np.float32)
        z_map[in_vv, in_uu] = z_obj.astype(np.float32)

        # 3x3 국소 Z 단차(8.5mm 초과)를 경계 장벽으로 두어 상층 상자 테두리와 아래 포스틱 볼록면의 병합을 차단한다.
        k3 = np.ones((3, 3), dtype=np.uint8)
        z_max3 = cv2.dilate(z_map, k3)
        z_min3 = cv2.erode(z_map, k3)
        cliff_mask = (z_min3 > -900.0) & ((z_max3 - z_min3) > 8.5)
        cliff_barrier = cv2.dilate(cliff_mask.astype(np.uint8), k3) > 0

        def cluster_from_mask(
            raw_mask: np.ndarray,
            *,
            close_k: int = 5,
            use_cliff: bool = True,
            seed_overlap: np.ndarray | None = None,
        ):
            m = raw_mask.astype(np.uint8) * 255
            if close_k > 1:
                m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((close_k, close_k), dtype=np.uint8))
            if use_cliff:
                # MORPH_CLOSE가 단차 경계를 다시 메우지 못하도록 닫힘 연산 이후에 단차 장벽을 절단한다.
                m[cliff_barrier] = 0
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k3)
            n_labels, labels, stats, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
            if n_labels <= 1:
                return None
            chosen_label = 0
            if seed_overlap is not None:
                best_ov = 0
                for lbl in range(1, n_labels):
                    if int(stats[lbl, cv2.CC_STAT_AREA]) < 350:
                        continue
                    ov = int(np.count_nonzero((labels == lbl) & seed_overlap))
                    if ov > best_ov:
                        best_ov = ov
                        chosen_label = lbl
                if chosen_label == 0 or best_ov < 25:
                    return None
            else:
                best_area = 0
                for lbl in range(1, n_labels):
                    area = int(stats[lbl, cv2.CC_STAT_AREA])
                    if area >= 350 and area > best_area:
                        best_area = area
                        chosen_label = lbl
                if chosen_label == 0:
                    return None
            comp_mask = labels == chosen_label
            # RETR_EXTERNAL 내부 구멍 채움으로 단차·평면 외 점들이 다시 섞이지 않도록 실제 유효 마스크 교집합만 3D 점군으로 사용한다.
            valid_comp = comp_mask & raw_mask & (~cliff_barrier if use_cliff else True)
            sel = valid_comp[in_vv, in_uu]
            if int(np.count_nonzero(sel)) < 60:
                return None
            cnts, _ = cv2.findContours(comp_mask.astype(np.uint8) * 255, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not cnts:
                return None
            c_max = max(cnts, key=cv2.contourArea)
            c_pts = in_pts[sel]
            rect_b = cv2.minAreaRect(c_pts[:, :2].astype(np.float32))
            (_, _), (rwb, rhb), _ = rect_b
            if rwb <= 1.0 or rhb <= 1.0:
                return None
            return c_max, valid_comp, c_pts, rect_b, float(min(rwb, rhb)), float(max(rwb, rhb))

        def slice_top_cluster(dz_mm: float, *, close_k: int = 5, use_cliff: bool = True):
            raw = (z_map >= (z_p92 - dz_mm)) & (z_map <= (z_p92 + 14.0))
            return cluster_from_mask(raw, close_k=close_k, use_cliff=use_cliff)

        # 1) 아래 포스틱 볼록면이 섞이지 않는 순수 최상단 시드 추출(8.5mm -> 13mm -> 18mm 순차 폴백)
        seed_res = None
        for dz_try, ck_try in ((8.5, 5), (13.0, 5), (18.0, 7)):
            cand_res = slice_top_cluster(dz_try, close_k=ck_try, use_cliff=True)
            if cand_res is not None and len(cand_res[2]) >= 90:
                seed_res = cand_res
                break
        if seed_res is None:
            seed_res = slice_top_cluster(22.0, close_k=9, use_cliff=False)
        if seed_res is None:
            return None

        cnt_top, seed_mask, cc_pts, rect_b, short_mm, long_mm = seed_res
        high_stack = z_p92 >= -46.0
        seed_plane_mad = 99.0
        if len(cc_pts) >= 40:
            s_sample = cc_pts[::max(1, len(cc_pts) // 400)]
            s_p0 = np.mean(s_sample, axis=0)
            _, _, s_vh = np.linalg.svd(s_sample - s_p0, full_matrices=False)
            seed_plane_mad = float(np.median(np.abs((cc_pts - s_p0) @ s_vh[-1])))
        is_elongated_box_seed = (
            short_mm <= 115.0
            and long_mm >= 115.0
            and (long_mm / max(short_mm, 1.0)) >= 1.32
            and seed_plane_mad <= 3.2
        )
        seed_is_pepero_back = False
        if color is not None and color.ndim == 3 and color.shape[0] >= y2 and color.shape[1] >= x2:
            roi_hsv = cv2.cvtColor(color[y1:y2, x1:x2], cv2.COLOR_BGR2HSV)
            # 포스틱 앞면(진한 파랑) 위에 빼빼로 뒷면(연회색 영양정보+초록 테두리)이 눌려 Z 단차가 얕아져도
            # HSV 비-파랑 밝은 영역으로 빼빼로 뒷면을 우선 분리하고, 26mm 돔 확장으로 포스틱과 병합되는 것을 차단한다.
            seed_px = roi_hsv[seed_mask]
            if seed_px.size >= 90:
                pale_seed = float(np.mean((seed_px[:, 1] < 85) & (seed_px[:, 2] > 120)))
                blue_seed = float(np.mean((seed_px[:, 0] >= 95) & (seed_px[:, 0] <= 135) & (seed_px[:, 1] > 95)))
                seed_is_pepero_back = pale_seed >= 0.35 and blue_seed <= 0.20
            if short_mm >= 122.0 and z_p92 >= -54.0:
                h_r, s_r, v_r = roi_hsv[:, :, 0], roi_hsv[:, :, 1], roi_hsv[:, :, 2]
                is_blue = (h_r >= 95) & (h_r <= 135) & (s_r > 70)
                is_warm = ((h_r <= 35) | (h_r >= 150)) & (s_r > 45)
                pepero_color_mask = (
                    (z_map >= (z_p92 - 22.0))
                    & (~is_blue)
                    & (~is_warm)
                    & (
                        ((h_r >= 40) & (h_r <= 95) & (s_r >= 20) & (v_r >= 35))
                        | ((s_r < 48) & (v_r >= 120) & (v_r <= 230))
                    )
                )
                pepero_color_mask = cv2.morphologyEx(
                    pepero_color_mask.astype(np.uint8) * 255,
                    cv2.MORPH_OPEN,
                    np.ones((7, 7), np.uint8),
                ) > 0
                pep_res = cluster_from_mask(pepero_color_mask, close_k=7, use_cliff=False)
                if (
                    pep_res is not None
                    and 65.0 <= pep_res[4] <= 118.0
                    and 142.0 <= pep_res[5] <= 195.0
                    and (pep_res[5] / max(pep_res[4], 1.0)) >= 1.45
                ):
                    cnt_top, seed_mask, cc_pts, rect_b, short_mm, long_mm = pep_res
                    is_elongated_box_seed = True
                    seed_is_pepero_back = True

        # 단일 볼록 포스틱 돔 꼭대기가 8.5~18mm 시드에서 작게 잘린 경우인지 확인(경계 단차 없이 전방향 완만 확장).
        # 단, 시드 자체가 이미 빼빼로 비율이거나 빼빼로 뒷면 색상(연회색/초록)이면 아래 포스틱과 병합되지 않도록 돔 확장을 금지한다.
        res_wide_check = (
            None
            if (is_elongated_box_seed or seed_is_pepero_back)
            else slice_top_cluster(26.0, close_k=7, use_cliff=True)
        )
        if (
            high_stack
            and res_wide_check is not None
            and res_wide_check[4] >= 132.0
            and res_wide_check[5] >= 182.0
            and (res_wide_check[4] - short_mm) >= 34.0
            and (res_wide_check[5] - long_mm) >= 30.0
        ):
            seed_dil = cv2.dilate(seed_mask.astype(np.uint8), np.ones((5, 5), dtype=np.uint8)) > 0
            seed_rim = seed_dil & (~seed_mask) & (z_map > -900.0)
            rim_cnt = int(np.count_nonzero(seed_rim))
            cliff_rim_ratio = (
                float(np.count_nonzero(seed_rim & cliff_mask)) / float(rim_cnt)
                if rim_cnt > 0 else 1.0
            )
            if cliff_rim_ratio < 0.22:
                cnt_top, seed_mask, cc_pts, rect_b, short_mm, long_mm = res_wide_check

        # 2) 2-Pass SVD 3D 평면 피팅으로 기울어진 상자(Pitch/Roll 경사) 전체 면을 정밀 복원하고 아래 물체를 배제한다.
        plane_normal: np.ndarray | None = None
        plane_p0: np.ndarray | None = None
        tilt_deg = 0.0
        if short_mm < 122.0 and len(cc_pts) >= 70:
            stride = max(1, len(cc_pts) // 800)
            sample = cc_pts[::stride]
            p0 = np.mean(sample, axis=0)
            _, _, vh = np.linalg.svd(sample - p0, full_matrices=False)
            normal = vh[-1]
            if normal[2] < 0.0:
                normal = -normal
            res1 = (cc_pts - p0) @ normal
            core_mask = np.abs(res1) <= 3.8
            if int(np.count_nonzero(core_mask)) >= 55:
                core_pts = cc_pts[core_mask]
                p0 = np.mean(core_pts, axis=0)
                _, _, vh = np.linalg.svd(core_pts[::max(1, len(core_pts) // 800)] - p0, full_matrices=False)
                normal = vh[-1]
                if normal[2] < 0.0:
                    normal = -normal
            plane_mad = float(np.median(np.abs((cc_pts - p0) @ normal)))
            if normal[2] >= 0.55 and plane_mad <= 4.5:
                plane_normal = normal
                plane_p0 = p0
                tilt_deg = float(np.rad2deg(np.arccos(np.clip(normal[2], -1.0, 1.0))))
                plane_tol = 5.0 if plane_mad <= 2.8 else 6.8
                on_plane = np.abs((in_pts - p0) @ normal) <= plane_tol

                # 경사면의 등고선(수평 유지축 u_level) 방향 폭 제한으로 경사 하단에서 아래 포스틱 날개로 번지는 현상을 차단하되,
                # 대각선 모서리 경사로 시드가 좁게 잡힌 경우에도 빼빼로 폭(88mm)이 잘리지 않도록 최소 ±58mm 여유를 보장한다.
                n_xy = float(np.hypot(normal[0], normal[1]))
                if n_xy >= 0.055:
                    u_level = np.array([-normal[1] / n_xy, normal[0] / n_xy], dtype=np.float64)
                    seed_lvl = cc_pts[:, :2] @ u_level
                    lvl_lo = float(np.percentile(seed_lvl, 2))
                    lvl_hi = float(np.percentile(seed_lvl, 98))
                    lvl_mid = 0.5 * (lvl_lo + lvl_hi)
                    lvl_half = max(0.5 * (lvl_hi - lvl_lo) * 1.12 + 6.0, 58.0)
                    in_level = np.abs((in_pts[:, :2] @ u_level) - lvl_mid) <= lvl_half
                    outside_z = in_pts[
                        (np.abs((in_pts[:, :2] @ u_level) - lvl_mid) > (lvl_half + 8.0))
                        & (in_pts[:, 2] < z_p92 - 10.0),
                        2,
                    ]
                    z_floor_cut = z_p92 - 36.0
                    if outside_z.size >= 50:
                        z_low_p75 = float(np.percentile(outside_z, 75))
                        if (z_p92 - z_low_p75) <= 34.0:
                            z_floor_cut = max(z_floor_cut, z_low_p75 + 4.0)
                    above_lower = in_pts[:, 2] >= min(z_p92 - 12.0, z_floor_cut)
                else:
                    in_level = np.ones(len(in_pts), dtype=bool)
                    above_lower = in_pts[:, 2] >= (z_p92 - 16.0)

                cand_sel = on_plane & in_level & above_lower
                # 컬러 프레임이 있으면 시드 주요 색상과 크게 다른 하단 배경(예: 초록 빼빼로 끝단 밖 노란/파란 포스틱) 번짐을 추가 억제한다.
                if (
                    color is not None
                    and color.shape[:2] == depth.shape[:2]
                    and n_xy >= 0.055
                ):
                    roi_bgr = color[y1:y2, x1:x2]
                    roi_lab = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
                    pts_ab = roi_lab[in_vv, in_uu, 1:3]
                    seed_ab = roi_lab[seed_mask, 1:3]
                    if len(seed_ab) >= 40:
                        q25 = np.percentile(seed_ab, 25, axis=0)
                        q50 = np.percentile(seed_ab, 50, axis=0)
                        q75 = np.percentile(seed_ab, 75, axis=0)
                        d_ab = np.minimum(
                            np.linalg.norm(pts_ab - q50, axis=1),
                            np.minimum(
                                np.linalg.norm(pts_ab - q25, axis=1),
                                np.linalg.norm(pts_ab - q75, axis=1),
                            ),
                        )
                        low_ext = in_pts[:, 2] < (z_p92 - 13.0)
                        cand_sel = cand_sel & ((~low_ext) | (d_ab <= 34.0))

                plane_map = np.zeros((bh, bw), dtype=bool)
                plane_map[in_vv[cand_sel], in_uu[cand_sel]] = True
                grown = cluster_from_mask(
                    plane_map, close_k=5, use_cliff=True, seed_overlap=seed_mask,
                )
                if (
                    grown is not None
                    and 42.0 <= grown[4] <= 115.0
                    and grown[5] >= max(short_mm, long_mm - 5.0)
                ):
                    cnt_top, seed_mask, cc_pts, rect_b, short_mm, long_mm = grown
                    # 확장된 전체 상자 점군으로 최종 평면 1회 재보정
                    p0 = np.mean(cc_pts, axis=0)
                    _, _, vh = np.linalg.svd(cc_pts[::max(1, len(cc_pts) // 800)] - p0, full_matrices=False)
                    normal = vh[-1]
                    if normal[2] < 0.0:
                        normal = -normal
                    if normal[2] >= 0.55:
                        plane_normal = normal
                        plane_p0 = p0
                        tilt_deg = float(np.rad2deg(np.arccos(np.clip(normal[2], -1.0, 1.0))))

        # 1층 단품 최고 높이(빼빼로 -92mm, 주스 -54mm, 포스틱 -55mm)를 넘는 Z>=-46mm이거나,
        # 평평한 상자 2단 적층(예: 빼빼로 위 빼빼로 Z≈-69mm vs -92mm)일 때만 3D 최상층 분리를 활성화한다.
        is_standing_bottle_cap = z_p92 > 20.0 and short_mm < 85.0 and long_mm < 90.0
        if is_standing_bottle_cap:
            return None
        planar_box_stack = (
            -78.0 <= z_p92 < -46.0
            and (z_p92 - z_p20) >= 18.0
            and float(np.std(cc_pts[:, 2])) <= 5.5
            and 62.0 <= short_mm <= 115.0
            and 125.0 <= long_mm <= 192.0
            and int(np.count_nonzero((z_map >= -104.0) & (z_map <= z_p92 - 16.0))) >= max(80, int(0.25 * len(z_obj)))
        )
        if not (high_stack or planar_box_stack):
            return None

        # 최상층 물체가 포스틱(단축 >= 120mm)이면 가장자리 실링 코너까지 포함하도록 슬라이스 폭을 넓힌다.
        if high_stack and short_mm >= 120.0:
            res_wide = slice_top_cluster(32.0, close_k=9, use_cliff=False)
            if res_wide is not None:
                cnt_top, seed_mask, cc_pts, rect_b, short_mm, long_mm = res_wide

        box_b = cv2.boxPoints(rect_b).astype(np.float64)
        v01 = box_b[1] - box_b[0]
        v12 = box_b[2] - box_b[1]
        if float(np.hypot(v01[0], v01[1])) <= float(np.hypot(v12[0], v12[1])):
            v_short_b, v_long_b = v01, v12
        else:
            v_short_b, v_long_b = v12, v01
        base_rz = float(round(normalize_rz_deg(float(np.rad2deg(np.arctan2(v_short_b[1], v_short_b[0])))), 2))

        (cxb, cyb), _, _ = rect_b
        # 3) XY 평면과 수평이 아닌 적층 상품을 위해, 그리퍼 두 손가락이 지나가는 대칭 파지 복도(±short/2 x ±20mm)의
        #    좌·우 절사평균(Trimmed Mean) Z와 3D 피팅 평면 중심 Z를 결합해 편향 없는 파지 높이를 결정한다.
        u_short_n = v_short_b / max(float(np.hypot(v_short_b[0], v_short_b[1])), 1e-6)
        u_long_n = v_long_b / max(float(np.hypot(v_long_b[0], v_long_b[1])), 1e-6)
        rel_xy = cc_pts[:, :2] - np.array([float(cxb), float(cyb)], dtype=np.float64)
        s_coord = rel_xy @ u_short_n
        l_coord = rel_xy @ u_long_n

        def _trimmed_mean(vals: np.ndarray) -> float:
            if vals.size < 8:
                return float(np.mean(vals))
            sv = np.sort(vals)
            k = int(0.15 * sv.size)
            return float(np.mean(sv[k:sv.size - k]))

        half_s_band = max(22.0, min(short_mm * 0.45, 42.0))
        in_corr = (np.abs(l_coord) <= 20.0) & (np.abs(s_coord) <= half_s_band)
        corr_z = cc_pts[in_corr, 2]
        corr_s = s_coord[in_corr]
        left_z = corr_z[corr_s < -3.0]
        right_z = corr_z[corr_s > 3.0]
        roll_dz = 0.0
        if left_z.size >= 8 and right_z.size >= 8:
            z_left = _trimmed_mean(left_z)
            z_right = _trimmed_mean(right_z)
            z_corr_mean = 0.5 * (z_left + z_right)
            roll_dz = abs(z_left - z_right)
        elif corr_z.size >= 5:
            z_corr_mean = _trimmed_mean(corr_z)
        else:
            dist_center = np.hypot(rel_xy[:, 0], rel_xy[:, 1])
            c_z = cc_pts[dist_center <= 22.0, 2]
            z_corr_mean = _trimmed_mean(c_z) if c_z.size >= 3 else _trimmed_mean(cc_pts[:, 2])

        czb = z_corr_mean
        if plane_normal is not None and plane_p0 is not None and plane_normal[2] >= 0.85:
            z_plane_c = float(
                plane_p0[2]
                - (
                    plane_normal[0] * (float(cxb) - plane_p0[0])
                    + plane_normal[1] * (float(cyb) - plane_p0[1])
                ) / plane_normal[2]
            )
            # 평면 법선으로부터 장축 경사 혼입 없는 순수 단축(손가락 간) Roll 높이 차를 직접 계산한다.
            roll_dz = float(
                abs((plane_normal[0] * u_short_n[0] + plane_normal[1] * u_short_n[1]) / plane_normal[2])
                * min(short_mm, 88.0)
            )
            if abs(z_plane_c - z_corr_mean) <= 6.0:
                czb = z_plane_c
        if roll_dz > 4.0 and short_mm <= 115.0:
            # 좌·우 손가락 방향(Roll)으로 기울어진 상자는 낮은 쪽 측면도 고무패드에 충분히 물리도록 소폭 하향 보정한다.
            czb -= min(3.0, 0.22 * roll_dz)
        p_base = np.array([float(cxb), float(cyb), float(czb)], dtype=np.float64)

        try:
            t_cam2base = np.linalg.inv(t_base2cam)
        except np.linalg.LinAlgError:
            return None
        p_cam = t_cam2base @ np.array([p_base[0], p_base[1], p_base[2], 1.0], dtype=np.float64)
        if not np.isfinite(p_cam).all() or p_cam[2] <= 100.0:
            return None
        u_top = float(fx * p_cam[0] / p_cam[2] + cx)
        v_top = float(fy * p_cam[1] / p_cam[2] + cy)
        depth_top = float(p_cam[2])

        cnt_img = cnt_top + np.array([[[x1, y1]]], dtype=cnt_top.dtype)
        hull_img = cv2.convexHull(cnt_img)
        rect_img = cv2.minAreaRect(hull_img)
        (_, _), (rwi, rhi), _ = rect_img
        box_pts_img = cv2.boxPoints(rect_img).astype(np.float64)
        vi01 = box_pts_img[1] - box_pts_img[0]
        vi12 = box_pts_img[2] - box_pts_img[1]
        v_short_i = vi01 if float(np.hypot(vi01[0], vi01[1])) <= float(np.hypot(vi12[0], vi12[1])) else vi12
        yaw_img = float(round(normalize_rz_deg(float(np.rad2deg(np.arctan2(v_short_i[1], v_short_i[0])))), 2))

        bx_i, by_i, bw_i, bh_i = cv2.boundingRect(cnt_img)
        if debug_canvas is not None:
            cv2.drawContours(debug_canvas, [cnt_img], -1, (255, 255, 0), 2)
            cv2.drawContours(debug_canvas, [box_pts_img.astype(np.int32)], -1, (0, 255, 0), 2)

        inferred = infer_product_from_dimensions(short_mm, long_mm, view_zone='inbound')
        return {
            'u': u_top,
            'v': v_top,
            'depth_mm': depth_top,
            'p_base': p_base,
            'base_rz': base_rz,
            'yaw_img': yaw_img,
            'dims_mm': [short_mm, long_mm],
            'tilt_deg': round(tilt_deg, 1),
            'roll_dz_mm': round(roll_dz, 1),
            'plane_normal': plane_normal.tolist() if plane_normal is not None else None,
            'rotated_wh_px': [float(min(rwi, rhi)), float(max(rwi, rhi))],
            'box_pts_img': box_pts_img,
            'contour_pts_img': cnt_img.reshape(-1, 2).astype(np.float64),
            'top_bbox_px': [int(bx_i), int(by_i), int(bx_i + bw_i), int(by_i + bh_i)],
            'inferred_product': inferred,
        }

    def _refine_pose_from_feature_matching(
        self,
        color: np.ndarray | None,
        bbox: list[int],
        depth_mm: float,
        u0: float,
        v0: float,
        yolo_cls: str,
        *,
        mode: str | None = None,
        fx: float | None = None,
    ) -> tuple[float, float, float, FeaturePoseResult | None]:
        """정면 레퍼런스 특징점 매칭으로 360° 회전각과 파지 중심을 추정한다."""
        feature_pose = getattr(self, 'feature_pose', None)
        if feature_pose is None or color is None or color.size == 0:
            return u0, v0, 0.0, None
        h_img, w_img = color.shape[:2]
        x1, y1, x2, y2 = bbox
        bw, bh = x2 - x1, y2 - y1
        if bw < 20 or bh < 20:
            return u0, v0, 0.0, None
        pad = max(12, int(0.10 * max(bw, bh)))
        px1, py1 = max(0, x1 - pad), max(0, y1 - pad)
        px2, py2 = min(w_img, x2 + pad), min(h_img, y2 + pad)
        if py2 - py1 < 20 or px2 - px1 < 20:
            return u0, v0, 0.0, None

        res = feature_pose.estimate_from_crop(color[py1:py2, px1:px2], yolo_cls)
        if not res.matched:
            return u0, v0, 0.0, res

        major_angle = 90.0 + res.rotation_deg
        u_ref, v_ref = u0, v0
        if res.center_uv_roi is not None:
            cand_u = float(px1 + res.center_uv_roi[0])
            cand_v = float(py1 + res.center_uv_roi[1])
            if abs(cand_u - u0) <= 0.25 * bw and abs(cand_v - v0) <= 0.25 * bh:
                u_ref, v_ref = cand_u, cand_v

        if mode in ('pepero', 'bottle') and fx is not None and depth_mm > 0:
            shift_mm = 30.0 if mode == 'pepero' else 28.0
            rad = np.deg2rad(major_angle)
            u_ref += (shift_mm * fx / depth_mm) * float(np.cos(rad))
            v_ref += (shift_mm * fx / depth_mm) * float(np.sin(rad))

        normalize = normalize_rz_360_deg if mode is not None else normalize_rz_deg
        rz = round(normalize(major_angle + 90.0), 2)
        yaw = 180.0 if (mode is not None and rz == -180.0) else rz
        return u_ref, v_ref, yaw, res

    @staticmethod
    def _refine_pose_from_depth_silhouette(
        depth: np.ndarray,
        bbox: list[int],
        depth_mm: float,
        u0: float,
        v0: float,
        fallback_yaw: float,
        *,
        color: np.ndarray | None = None,
        bottle_fx: float | None = None,
        mode: str | None = None,
        fx: float | None = None,
        debug_canvas: np.ndarray | None = None,
        out_meta: dict | None = None,
        preferred_major_angle_deg: float | None = None,
        bottle_shift_mm: float = 28.0,
    ) -> tuple[float, float, float]:
        """상자 바닥 배경과의 색차(LAB) 또는 기울기 보정 깊이로 상품 외곽 볼록껍질(convexHull)의 중심과 파지 각도를 계산한다.

        1) 컬러 프레임이 있으면 YOLO 박스 바깥 테두리(상자 바닥 배경) 색상을 기준으로 상품 전체 외곽 마스크를 추출한 뒤
           convexHull + minAreaRect를 적용해 표지 내부의 대각선 막대과자 그림을 무시하고 실제 상자 회전각을 구한다.
        2) 컬러 프레임이 없으면 21.2° 카메라 기울기(Y축 깊이 구배)를 선형 보정한 평면 깊이 실루엣을 사용한다.
        """
        h_img, w_img = depth.shape[:2]
        x1, y1, x2, y2 = bbox
        bw, bh = x2 - x1, y2 - y1
        if bw < 20 or bh < 20:
            return u0, v0, fallback_yaw
        pad = max(16, int(0.15 * max(bw, bh)))
        px1, py1 = max(0, x1 - pad), max(0, y1 - pad)
        px2, py2 = min(w_img, x2 + pad), min(h_img, y2 + pad)
        rh_px, rw_px = py2 - py1, px2 - px1
        if rh_px < 20 or rw_px < 20:
            return u0, v0, fallback_yaw

        ix1, iy1 = max(2, x1 - px1), max(2, y1 - py1)
        ix2, iy2 = min(rw_px - 2, x2 - px1), min(rh_px - 2, y2 - py1)
        border = np.ones((rh_px, rw_px), dtype=bool)
        border[iy1:iy2, ix1:ix2] = False

        if mode == 'bottle' and bottle_fx is None:
            bottle_fx = fx

        fg = None
        elev_map = None
        floor_plane_map = None
        roi_depth_raw = depth[py1:py2, px1:px2].astype(np.float32)
        valid_d_raw = np.isfinite(roi_depth_raw) & (roi_depth_raw > 0)
        border_bg = border
        if np.isfinite(depth_mm) and depth_mm > 0:
            # 3단 등 높은 선반 끝에서 바깥쪽 바닥/노트북/조끼(깊이 급락)가 배경 추정을 오염시키지 않도록 제외한다.
            near_border = border & valid_d_raw & (np.abs(roi_depth_raw - depth_mm) <= 70.0)
            if np.count_nonzero(near_border) >= 30:
                border_bg = near_border
        border_valid_raw = valid_d_raw & border_bg
        if np.count_nonzero(border_valid_raw) >= 20:
            by_idx, bx_idx = np.nonzero(border_valid_raw)
            bz_val = roi_depth_raw[border_valid_raw]
            if float(np.percentile(bz_val, 90) - np.percentile(bz_val, 10)) <= 35.0:
                A = np.column_stack([bx_idx, by_idx, np.ones_like(bx_idx)])
                coeffs, _, _, _ = np.linalg.lstsq(A, bz_val, rcond=None)
                yy, xx = np.indices((rh_px, rw_px), dtype=np.float32)
                floor_plane_map = coeffs[0] * xx + coeffs[1] * yy + coeffs[2]
                elev_map = floor_plane_map - roi_depth_raw
        if bottle_fx is None and color is not None and color.shape[:2] == depth.shape[:2] and np.count_nonzero(border_bg) >= 30:
            roi_bgr = color[py1:py2, px1:px2]
            roi_lab = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
            bg_med = np.median(roi_lab[border_bg], axis=0)
            d_ab = np.hypot(roi_lab[:, :, 1] - bg_med[1], roi_lab[:, :, 2] - bg_med[2])
            d_l = np.abs(roi_lab[:, :, 0] - bg_med[0])
            bg_ab_p95 = float(np.percentile(d_ab[border_bg], 95))
            bg_l_p95 = float(np.percentile(d_l[border_bg], 95))
            # 혼재 시 bbox 테두리에 옆 상품 색상이 섞여 배경 분산이 크면 LAB 대신 깊이 슬라이스로 넘긴다.
            if bg_ab_p95 <= 30.0:
                cand = ((d_ab > max(12.0, bg_ab_p95 + 8.0)) | (d_l > max(35.0, bg_l_p95 + 15.0))).astype(np.uint8) * 255
                inner = np.zeros_like(cand)
                inner[iy1:iy2, ix1:ix2] = 255
                cand = cv2.bitwise_and(cand, inner)
                # 경사 선반 평면보다 8mm 이상 솟아오른 픽셀만 남겨 선반 아래 받침 블록·테이블 볼트 구멍 혼입을 원천 차단한다.
                elev_gated = False
                if elev_map is not None and np.count_nonzero(valid_d_raw) >= 20:
                    above_floor = (~valid_d_raw) | ((elev_map >= 8.0) & (elev_map <= 110.0))
                    gated = cv2.bitwise_and(cand, above_floor.astype(np.uint8) * 255)
                    if np.count_nonzero(gated) >= int(0.18 * max(1, bw * bh)):
                        cand = gated
                        elev_gated = True
                # 평면 피팅 미적용 시에는 중심 깊이(±45mm)로 적층·하층 혼입을 게이팅한다.
                if not elev_gated and np.isfinite(depth_mm) and depth_mm > 0 and np.count_nonzero(valid_d_raw) >= 20:
                    depth_consistent = (~valid_d_raw) | (np.abs(roi_depth_raw - depth_mm) <= 45.0)
                    gated = cv2.bitwise_and(cand, depth_consistent.astype(np.uint8) * 255)
                    if np.count_nonzero(gated) >= int(0.18 * max(1, bw * bh)):
                        cand = gated
                cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((5, 5), dtype=np.uint8))
                cand = cv2.morphologyEx(cand, cv2.MORPH_CLOSE, np.ones((15, 15), dtype=np.uint8))
                fill = float(np.count_nonzero(cand)) / float(max(1, bw * bh))
                if 0.25 <= fill <= 0.96:
                    fg = cand

        if fg is None:
            roi = roi_depth_raw
            valid = valid_d_raw
            if elev_map is not None:
                # 상자 바닥 평면보다 12mm 이상 카메라 쪽으로 솟아오른 영역이 상품 실루엣이다.
                cand = (valid & (elev_map >= 12.0) & (elev_map <= 90.0)).astype(np.uint8) * 255
                inner = np.zeros_like(cand)
                inner[iy1:iy2, ix1:ix2] = 255
                cand = cv2.bitwise_and(cand, inner)
                cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((3, 3), dtype=np.uint8))
                cand = cv2.morphologyEx(cand, cv2.MORPH_CLOSE, np.ones((9, 9), dtype=np.uint8))
                fill = float(np.count_nonzero(cand)) / float(max(1, bw * bh))
                if 0.15 <= fill <= 0.94:
                    fg = cand
            if fg is None:
                # 혼재·적층으로 테두리 배경이 오염된 경우, bbox 내부 최상단 깊이 슬라이스(d_top..d_top+28mm)로 맨 위 물체만 분리한다.
                inner_mask = np.zeros((rh_px, rw_px), dtype=bool)
                inner_mask[iy1:iy2, ix1:ix2] = True
                inner_valid = valid & inner_mask
                if np.count_nonzero(inner_valid) >= 30:
                    d_top = float(np.percentile(roi[inner_valid], 15))
                    cand = (inner_valid & (roi <= d_top + 28.0)).astype(np.uint8) * 255
                    cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((3, 3), dtype=np.uint8))
                    cand = cv2.morphologyEx(cand, cv2.MORPH_CLOSE, np.ones((9, 9), dtype=np.uint8))
                    fill = float(np.count_nonzero(cand)) / float(max(1, bw * bh))
                    if 0.15 <= fill <= 0.94:
                        fg = cand

        if fg is None:
            return u0, v0, fallback_yaw
        contours, _ = cv2.findContours(fg, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return u0, v0, fallback_yaw
        largest = max(contours, key=cv2.contourArea)
        if cv2.contourArea(largest) < 0.20 * max(1, bw * bh):
            return u0, v0, fallback_yaw
        hull = cv2.convexHull(largest)
        rect = cv2.minAreaRect(hull)
        (cx, cy), (rw, rh), angle = rect
        if out_meta is not None:
            if rw > 0 and rh > 0:
                out_meta['rotated_wh_px'] = [float(min(rw, rh)), float(max(rw, rh))]
            out_meta['box_pts_img'] = cv2.boxPoints(((cx + px1, cy + py1), (rw, rh), angle)).astype(np.float64)
            out_meta['contour_pts_img'] = (
                largest.reshape(-1, 2).astype(np.float64) + np.array([[float(px1), float(py1)]], dtype=np.float64)
            )
        if debug_canvas is not None:
            offset_cnt = largest + np.array([[[px1, py1]]], dtype=largest.dtype)
            cv2.drawContours(debug_canvas, [offset_cnt], -1, (255, 255, 0), 2)
            box_pts = cv2.boxPoints(((cx + px1, cy + py1), (rw, rh), angle)).astype(np.int32)
            cv2.drawContours(debug_canvas, [box_pts], -1, (0, 255, 0), 2)
        major_angle = angle if rw > rh else angle + 90.0
        u_ref = float(px1 + cx)
        v_ref = float(py1 + cy)
        if abs(u_ref - u0) > 0.25 * bw or abs(v_ref - v0) > 0.25 * bh:
            u_ref, v_ref = u0, v0
        feat_sign = 0
        if preferred_major_angle_deg is not None and np.isfinite(preferred_major_angle_deg):
            axis_diff = abs(normalize_rz_360_deg(float(preferred_major_angle_deg) - major_angle))
            if mode == 'postick' and 45.0 < axis_diff < 135.0:
                # 정사각형에 가까운 포스틱이 경사 스캔(scan_pose) 원근 축소로 minAreaRect 장/단축이
                # 90° 뒤바뀐 경우, SIFT 정면 특징점 방향에 맞춰 장축을 90° 복원한다.
                major_angle += 90.0
                axis_diff = abs(normalize_rz_360_deg(float(preferred_major_angle_deg) - major_angle))
            if axis_diff <= 45.0:
                feat_sign = 1
            elif axis_diff >= 135.0:
                feat_sign = -1
        if bottle_fx is not None:
            rad = np.deg2rad(major_angle)
            dx, dy = np.cos(rad), np.sin(rad)
            long_mm = max(rw, rh) * depth_mm / bottle_fx if (depth_mm > 0 and bottle_fx > 0) else 0.0

            def _apply_bottle_shift(orient_sign: float) -> tuple[float, float, float]:
                nonlocal dx, dy, major_angle
                u_out, v_out = u_ref, v_ref
                if orient_sign:
                    if orient_sign < 0:
                        dx, dy = -dx, -dy
                        major_angle += 180.0
                    target_shift = float(bottle_shift_mm)
                    shift_mm = target_shift
                    if mode == 'bottle' and depth_mm > 0 and bottle_fx > 0 and long_mm > 0:
                        # 뚜껑·목(curved dark shoulder) 깊이 누락으로 실루엣이 라벨 하단만 감쌀 때,
                        # 이미 (u0, v0)에서 바닥 쪽으로 치우친 양과 세그먼트 물리 길이(208mm 기준)를 반영해
                        # 바닥 치우침이 이중 가산되어 병 밑단 오목한 끝부분으로 밀리는 현상을 막는다.
                        already_mm = ((u_out - u0) * dx + (v_out - v0) * dy) * depth_mm / bottle_fx
                        by_len_mm = max(0.0, min(target_shift, 0.5 * long_mm - (104.0 - target_shift)))
                        by_center_mm = max(min(-12.0, target_shift - 70.0), min(target_shift, target_shift - already_mm))
                        shift_mm = min(by_len_mm, by_center_mm)
                    shift_px = shift_mm * bottle_fx / depth_mm
                    u_out += shift_px * dx
                    v_out += shift_px * dy
                rz = round(normalize_rz_360_deg(major_angle + 90.0), 2)
                return u_out, v_out, 180.0 if rz == -180.0 else rz

            if feat_sign != 0:
                return _apply_bottle_shift(feat_sign)
            silhouette = np.zeros_like(fg)
            cv2.drawContours(silhouette, [largest], -1, 255, cv2.FILLED)
            ys, xs = np.nonzero(silhouette)
            proj = (xs - cx) * dx + (ys - cy) * dy
            half_len = max(float(np.max(proj)), float(-np.min(proj)))
            balance = 0
            if color is not None and color.shape[:2] == depth.shape[:2]:
                # 채운 외곽선 내부의 깊이 누락 픽셀도 색상 판별에 사용한다.
                roi_bgr = color[py1:py2, px1:px2]
                pixels = roi_bgr[ys, xs].astype(np.int16)
                b, g, r = pixels.T
                # 토마토주스 뚜껑 쪽 360° 암적갈색 반투명 어깨(0.30..0.78)와 끝단 흰 뚜껑(>=0.72)을 인식한다.
                # (기존 r>80 조건은 그늘진 입고상자의 어두운 어깨를 놓치고 하단 라벨 빨간 글씨에 180° 반전되는 문제가 있었음)
                red = (r > g + 20) & (r > b + 22) & (r > 38) & (g < 85)
                white = (pixels.min(axis=1) > 175) & (np.ptp(pixels, axis=1) < 45)
                pos_score = np.count_nonzero(red & (proj >= 0.30 * half_len) & (proj <= 0.78 * half_len))
                neg_score = np.count_nonzero(red & (proj <= -0.30 * half_len) & (proj >= -0.78 * half_len))
                pos_score += 3 * np.count_nonzero(white & (proj >= 0.72 * half_len))
                neg_score += 3 * np.count_nonzero(white & (proj <= -0.72 * half_len))
                if abs(pos_score - neg_score) >= 10:
                    balance = neg_score - pos_score

            if not balance:
                # 색상 점수가 비슷하면 양쪽 끝의 높이(사각 바닥이 뚜껑보다 높음)와 폭을 비교한다.
                depth_fg = fg[ys, xs] != 0
                perp = (-(xs - cx) * dy + (ys - cy) * dx)[depth_fg]
                depth_proj = proj[depth_fg]
                pos_mask = (depth_proj >= 0.55 * half_len) & (depth_proj <= 0.92 * half_len)
                neg_mask = (depth_proj <= -0.55 * half_len) & (depth_proj >= -0.92 * half_len)
                pos_perp, neg_perp = perp[pos_mask], perp[neg_mask]
                if elev_map is not None and min(pos_perp.size, neg_perp.size) >= 10:
                    depth_elev = elev_map[ys[depth_fg], xs[depth_fg]]
                    pos_elev = float(np.median(depth_elev[pos_mask]))
                    neg_elev = float(np.median(depth_elev[neg_mask]))
                    if abs(pos_elev - neg_elev) >= 5.0:
                        balance = pos_elev - neg_elev
                if not balance:
                    if min(pos_perp.size, neg_perp.size) < 10:
                        balance = np.count_nonzero(depth_proj > 1e-6) - np.count_nonzero(depth_proj < -1e-6)
                    else:
                        pos_width = np.percentile(pos_perp, 90) - np.percentile(pos_perp, 10)
                        neg_width = np.percentile(neg_perp, 90) - np.percentile(neg_perp, 10)
                        balance = pos_width - neg_width
            return _apply_bottle_shift(balance)
        if mode in ('postick', 'pepero'):
            if feat_sign != 0:
                rad = np.deg2rad(major_angle)
                dx, dy = np.cos(rad), np.sin(rad)
                if feat_sign < 0:
                    dx, dy = -dx, -dy
                    major_angle += 180.0
                if mode == 'pepero' and fx is not None:
                    shift_px = 30.0 * fx / depth_mm
                    u_ref += shift_px * dx
                    v_ref += shift_px * dy
                rz = round(normalize_rz_360_deg(major_angle + 90.0), 2)
                return u_ref, v_ref, 180.0 if rz == -180.0 else rz
            if color is not None and color.shape[:2] == depth.shape[:2]:
                silhouette = np.zeros_like(fg)
                # 밝은 나무 작업대(Flip Zone)에서는 흰색 '빼빼로' 글씨가 LAB 마스크(fg) 구멍으로 빠지므로
                # 채운 볼록껍질(hull) 전체 내부 픽셀로 상·하단 로고 흰색 비율을 비교한다.
                cv2.drawContours(silhouette, [hull], -1, 255, cv2.FILLED)
                ys, xs = np.nonzero(silhouette)
                rad = np.deg2rad(major_angle)
                dx, dy = np.cos(rad), np.sin(rad)
                proj = (xs - cx) * dx + (ys - cy) * dy
                half_len = np.max(np.abs(proj))
                pos = (proj >= 0.20 * half_len) & (proj <= 0.85 * half_len)
                neg = (proj <= -0.20 * half_len) & (proj >= -0.85 * half_len)
                pixels = color[py1 + ys, px1 + xs].astype(np.int16)
                b, g, r = pixels.T
                white = (pixels.min(axis=1) > 135) & (np.ptp(pixels, axis=1) < 55)
                if mode == 'pepero':
                    # 입고상자 그늘에서도 상단 흰색 '빼빼로 PEPERO' 글씨를 인식하도록 밝기 기준을 완화한다.
                    pos_top = np.count_nonzero(white & pos)
                    neg_top = np.count_nonzero(white & neg)
                else:
                    red = (r > g + 35) & (r > b + 35) & (r > 80)
                    pos_top = np.count_nonzero(white & pos) + 2 * np.count_nonzero(red & pos)
                    neg_top = np.count_nonzero(white & neg) + 2 * np.count_nonzero(red & neg)
                    if max(rw, rh) / max(1.0, min(rw, rh)) < 1.35:
                        # 정사각형에 가까운 포스틱이 경사 투영으로 90° 축 역전됐고 SIFT 미매칭인 경우,
                        # 직교 축의 상·하 빨강/흰색 로고 비대칭이 2배 이상 크면 장축을 90° 교정한다.
                        proj_p = (xs - cx) * (-dy) + (ys - cy) * dx
                        half_p = max(1e-6, float(np.max(np.abs(proj_p))))
                        pos_p = (proj_p >= 0.20 * half_p) & (proj_p <= 0.85 * half_p)
                        neg_p = (proj_p <= -0.20 * half_p) & (proj_p >= -0.85 * half_p)
                        p_top = np.count_nonzero(white & pos_p) + 2 * np.count_nonzero(red & pos_p)
                        n_top = np.count_nonzero(white & neg_p) + 2 * np.count_nonzero(red & neg_p)
                        if abs(p_top - n_top) > max(40, int(1.8 * abs(pos_top - neg_top))):
                            dx, dy = -dy, dx
                            major_angle += 90.0
                            pos_top, neg_top = p_top, n_top
                if abs(pos_top - neg_top) >= 15:
                    # 장축 벡터를 로고 반대편인 상품 바닥 쪽으로 맞춘다.
                    if pos_top > neg_top:
                        dx, dy = -dx, -dy
                        major_angle += 180.0
                    if mode == 'pepero' and fx is not None:
                        shift_px = 30.0 * fx / depth_mm
                        u_ref += shift_px * dx
                        v_ref += shift_px * dy
            rz = round(normalize_rz_360_deg(major_angle + 90.0), 2)
            return u_ref, v_ref, 180.0 if rz == -180.0 else rz
        # 평행 그리퍼의 파지 각도는 실루엣의 장축에 수직이다.
        return u_ref, v_ref, round(normalize_rz_deg(major_angle + 90.0), 2)

    def _collect_contam_frames(
        self, fallback_color: np.ndarray, window_sec: float = 1.0, max_samples: int = 5
    ) -> list[np.ndarray]:
        """최소 window_sec 구간에 걸쳐 누적된 다중 컬러 프레임을 균등 샘플링해 반환한다."""
        color_frames = getattr(self, '_color_frames', None)
        lock = getattr(self, '_lock', None)
        if color_frames is None or lock is None:
            return [fallback_color]

        def _recent() -> list[tuple[float, np.ndarray]]:
            cutoff = time.monotonic() - max(1.5, window_sec * 1.5)
            return [(ts, img) for ts, img in color_frames if ts >= cutoff]

        deadline = time.monotonic() + max(0.0, window_sec)
        while True:
            with lock:
                recent = _recent()
            if not recent:
                return [fallback_color]
            span = recent[-1][0] - recent[0][0]
            if len(recent) >= 2 and (span >= window_sec or time.monotonic() >= deadline):
                break
            if time.monotonic() >= deadline:
                break
            time.sleep(0.05)

        if len(recent) <= max_samples:
            return [img for _, img in recent]
        indices = np.linspace(0, len(recent) - 1, num=max_samples, dtype=int)
        return [recent[i][1] for i in indices]

    def _inspect_products(
        self, products: list[DetectedProduct], color: np.ndarray, front_indices: list[int]
    ) -> None:
        contam_detector = getattr(self, 'contam_detector', None)
        ocr_reader = getattr(self, 'ocr_reader', None)
        has_live_buffer = bool(getattr(self, '_color_frames', None))
        window_sec = float(getattr(self, '_contam_window_sec', 1.0))
        min_hits_cfg = int(getattr(self, '_contam_min_hits', 2))

        rois = {
            prod_idx: crop_roi_bgr(
                color,
                products[prod_idx].bbox_px,
                pad_ratio=self._vlm_roi_pad_ratio,
            )
            for prod_idx in front_indices
        }

        vlm_tasks: list[tuple[int, np.ndarray, str]] = []
        confirmed_contam_indices: set[int] = set()

        if has_live_buffer:
            # 다중 프레임(최소 1초) 오염 검사와 OCR 판독을 병렬로 동시 실행 (오염 우선순위 최상위)
            with ThreadPoolExecutor(max_workers=max(1, min(len(front_indices), 4))) as ocr_pool:
                ocr_futures = (
                    {
                        prod_idx: ocr_pool.submit(ocr_reader.read_roi, rois[prod_idx])
                        for prod_idx in front_indices
                    }
                    if ocr_reader is not None
                    else {}
                )
                frames = self._collect_contam_frames(color, window_sec=window_sec, max_samples=5)
                min_hits = min(min_hits_cfg, len(frames))

                for prod_idx in front_indices:
                    suspect_hits = 0
                    confirmed_hits = 0
                    best_score = -1.0
                    best_roi = rois[prod_idx]

                    # 근접 확대(closeup_0)에서는 VLM이 유통기한·마커 오염을 직접 선명하게 판독하므로
                    # 확대 반사·광택으로 인한 ContaminationDetector 오탐을 건너뛴다.
                    skip_closeup_contam = products[prod_idx].track_id == 'closeup_0'
                    if contam_detector is not None and not skip_closeup_contam:
                        for frame in frames:
                            f_roi = crop_roi_bgr(
                                frame,
                                products[prod_idx].bbox_px,
                                pad_ratio=self._vlm_roi_pad_ratio,
                            )
                            if f_roi.size == 0:
                                continue
                            res = contam_detector.inspect(f_roi, products[prod_idx].yolo_class)
                            if res.is_contaminated or res.score >= 0.004:
                                suspect_hits += 1
                            if res.is_contaminated:
                                confirmed_hits += 1
                            if res.score > best_score:
                                best_score = res.score
                                best_roi = f_roi

                    # 오염이 다중 프레임에서 탐지되면 OCR 결과와 무관하게 무조건 오염 우선 처리
                    if suspect_hits >= min_hits and suspect_hits > 0:
                        if confirmed_hits >= min_hits and confirmed_hits > 0:
                            confirmed_contam_indices.add(prod_idx)
                        vlm_tasks.append((prod_idx, best_roi, products[prod_idx].product_name))
                        continue

                    ocr_res = (
                        ocr_futures[prod_idx].result()
                        if prod_idx in ocr_futures
                        else {'dates': [], 'label_boxes': []}
                    )
                    ocr_dates = ocr_res.get('dates') or []
                    if ocr_dates:
                        chosen_date = str(ocr_dates[0]).strip()
                        status, disposal_reason = resolve_vlm_status(
                            is_backside=False,
                            expiration_raw=chosen_date,
                            is_contaminated=False,
                        )
                        products[prod_idx].expiration_raw = chosen_date
                        products[prod_idx].status = status
                        products[prod_idx].disposal_reason = disposal_reason
                        continue

                    vlm_img = build_vlm_composite(rois[prod_idx], ocr_res.get('label_boxes') or [])
                    vlm_tasks.append((prod_idx, vlm_img, products[prod_idx].product_name))
        else:
            for prod_idx in front_indices:
                roi = rois[prod_idx]
                contam_suspect = False
                if contam_detector is not None and roi.size > 0:
                    contam_res = contam_detector.inspect(roi, products[prod_idx].yolo_class)
                    contam_suspect = bool(contam_res.is_contaminated or contam_res.score >= 0.004)
                    if contam_res.is_contaminated:
                        confirmed_contam_indices.add(prod_idx)
                if contam_suspect:
                    vlm_tasks.append((prod_idx, roi, products[prod_idx].product_name))
                    continue

                ocr_res = ocr_reader.read_roi(roi) if ocr_reader is not None else {'dates': [], 'label_boxes': []}
                ocr_dates = ocr_res.get('dates') or []
                if ocr_dates:
                    chosen_date = str(ocr_dates[0]).strip()
                    status, disposal_reason = resolve_vlm_status(
                        is_backside=False,
                        expiration_raw=chosen_date,
                        is_contaminated=False,
                    )
                    products[prod_idx].expiration_raw = chosen_date
                    products[prod_idx].status = status
                    products[prod_idx].disposal_reason = disposal_reason
                    continue

                vlm_img = build_vlm_composite(roi, ocr_res.get('label_boxes') or [])
                vlm_tasks.append((prod_idx, vlm_img, products[prod_idx].product_name))

        if vlm_tasks:
            for idx_k, (prod_idx, vlm_img, _) in enumerate(vlm_tasks):
                try:
                    cv2.imwrite(f'/tmp/inspect_roi_{idx_k}_{products[prod_idx].yolo_class}.jpg', vlm_img)
                except Exception:
                    pass
            has_key = bool(
                os.environ.get('OPENAI_API_KEY')
                or getattr(self.vlm_inspector, 'api_key', None)
                or getattr(self.vlm_inspector, '_client', None) is not None
            )
            if has_key:
                vlm_results = self.vlm_inspector.inspect_batch_parallel(
                    vlm_tasks, max_workers=self._vlm_max_workers
                )
                for prod_idx, vlm_res in vlm_results.items():
                    if prod_idx in confirmed_contam_indices and vlm_res.status != 'MarkerContaminated':
                        products[prod_idx].expiration_raw = vlm_res.expiration_raw
                        products[prod_idx].status = 'MarkerContaminated'
                        products[prod_idx].disposal_reason = 'multi_frame_contamination_detected'
                    else:
                        products[prod_idx].expiration_raw = vlm_res.expiration_raw
                        products[prod_idx].status = vlm_res.status
                        products[prod_idx].disposal_reason = vlm_res.disposal_reason
            else:
                self.get_logger().warning('VLM 호출이 필요하나 OPENAI_API_KEY가 없어 해당 상품을 Unjudgeable로 표시합니다.')
                for prod_idx, _, _ in vlm_tasks:
                    if prod_idx in confirmed_contam_indices:
                        products[prod_idx].status = 'MarkerContaminated'
                        products[prod_idx].disposal_reason = 'multi_frame_contamination_detected'
                    else:
                        products[prod_idx].status = 'Unjudgeable'

        if hasattr(self, 'get_logger'):
            logger = self.get_logger()
            inspect_canvas = color.copy() if (color is not None and color.size) else None
            for p in products:
                if logger is not None and hasattr(logger, 'info'):
                    logger.info(
                        f'[INSPECT] id={p.track_id} cls={p.yolo_class} bbox={list(p.bbox_px)} '
                        f'status={p.status} exp="{p.expiration_raw}" reason="{p.disposal_reason}" '
                        f'pose={[round(v, 1) for v in p.pose_3d_base]}'
                    )
                if inspect_canvas is not None and len(p.bbox_px) == 4:
                    x1, y1, x2, y2 = [int(v) for v in p.bbox_px]
                    cv2.rectangle(inspect_canvas, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    txt = f'{p.yolo_class} {p.status} exp={p.expiration_raw} {p.disposal_reason}'
                    cv2.putText(
                        inspect_canvas, txt, (x1, max(20, y1 - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2, cv2.LINE_AA,
                    )
            if inspect_canvas is not None:
                try:
                    cv2.imwrite('/tmp/inspect_debug.jpg', inspect_canvas)
                    PerceptionNode._archive_debug_image('inspect', inspect_canvas)
                except Exception:
                    pass

        debug_items = [
            {
                'bbox_px': [int(v) for v in p.bbox_px],
                'yolo_class': p.yolo_class,
                'is_backside': p.is_backside,
                'expiration_raw': p.expiration_raw,
                'status': p.status,
                'disposal_reason': p.disposal_reason,
            }
            for p in products
        ]
        self.vlm_debug_pub.publish(String(data=json.dumps({'products': debug_items})))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PerceptionNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
