import json
import os
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Condition, Event, Lock

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String
from store_interfaces.msg import ContainerPose, DetectedProduct, NodeHealth
from store_interfaces.srv import ScanWorkspace

from store_vision.core.catalog_utils import (
    find_config_dir,
    load_catalog_index,
    load_default_containers,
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
from store_vision.core.depth_layer import assign_depth_layers
from store_vision.core.expiration_ocr import ExpirationOcrReader, build_vlm_composite
from store_vision.core.feature_pose import FeaturePoseEstimator, FeaturePoseResult
from store_vision.core.vision_vlm import VlmInspector, crop_roi_bgr, resolve_vlm_status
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
            ('d435i_vest_estop_enabled', False), ('d435i_vest_conf_threshold', 0.70),
            ('layer_gap_mm', 25.0), ('heartbeat_period_sec', 2.0),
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
        self._scan_transform = pose_6d_to_matrix(load_scan_pose_6d(zones_path))
        self._scan_front_transform = pose_6d_to_matrix(load_scan_front_pose_6d(zones_path))
        self._d435i_vest_estop_enabled = param('d435i_vest_estop_enabled').value
        self._d435i_vest_conf_threshold = param('d435i_vest_conf_threshold').value
        self._estop_pub = self.create_publisher(Bool, '/store/emergency_stop', 10)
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
        self._pose_timeout = param('robot_pose_timeout_sec').value
        self._intrinsics = tuple(param(name).value for name in ('fx', 'fy', 'cx', 'cy'))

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
        if self._d435i_vest_estop_enabled:
            for detection in detections:
                if not isinstance(detection, dict) or str(detection.get('class_name', '')).strip().lower() not in (
                    'vest', 'fluorescent_vest',
                ):
                    continue
                raw_conf = detection.get('conf', 0.0)
                if type(raw_conf) not in (int, float):
                    continue
                confidence = float(raw_conf)
                if np.isfinite(confidence) and self._d435i_vest_conf_threshold <= confidence <= 1.0:
                    self._estop_pub.publish(Bool(data=True))
                    self.get_logger().warning('D435i 작업공간에서 조끼를 감지해 비상 정지를 요청합니다.')
                    break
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

    def handle_scan(
        self, request: ScanWorkspace.Request, response: ScanWorkspace.Response
    ) -> ScanWorkspace.Response:
        response.containers = [ContainerPose(**entry) for entry in self._containers]
        if request.zone == 'closeup' or request.zone.startswith('closeup:'):
            return self._handle_closeup_scan(request, response)
        inbound_scan = request.zone in ('inbound_trial', 'inbound')
        # 실기 스캔(inbound/flip_zone/display/inspect/all)은 로봇 도착 이후 촬영된 최신 YOLO+깊이 쌍만 사용한다.
        live_inspect = request.zone in ('inspect', 'all') and self._pose_client is not None
        fresh_scan = inbound_scan or live_inspect or request.zone in ('flip_zone', 'display')
        with self._lock:
            depth = self._latest_depth
            if fresh_scan:
                scan_started_ns = self.get_clock().now().nanoseconds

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
                depth = depth_match[2]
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
        items = []
        flip_live_zone = request.zone == 'flip_zone' and color is not None and color.size > 0
        display_live_zone = request.zone in ('display', 'inspect', 'all') and color is not None and color.size > 0
        debug_img = (
            color.copy()
            if ((inbound_scan or flip_live_zone or display_live_zone) and color is not None and color.size)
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
                color, existing_boxes, zone=request.zone,
            )
            if fallback_dets:
                detections = [*detections, *fallback_dets]
        if request.zone in ('display', 'inspect', 'all') and color is not None and color.shape[0] >= 480 and color.shape[1] >= 1000:
            existing_boxes = [
                [int(v) for v in d['bbox_px']]
                for d in detections
                if isinstance(d, dict) and isinstance(d.get('bbox_px'), list) and len(d['bbox_px']) == 4
            ]
            tier2_drinks = PerceptionNode._detect_unmatched_tier2_drinks(color, existing_boxes)
            if tier2_drinks:
                detections = [*detections, *tier2_drinks]
        for idx, det in enumerate(detections):
            if not isinstance(det, dict):
                continue
            yolo_cls = str(det.get('class_name', '')).strip()
            if not yolo_cls or yolo_cls.lower() in ('vest', 'fluorescent_vest'):
                continue
            mode = None
            if inbound_scan or flip_live_zone:
                if yolo_cls.lower() in ('drink', 'drink_lying', 'drink_front'):
                    mode = 'bottle'
                elif yolo_cls.lower() in ('postick', 'postick_front'):
                    mode = 'postick'
                elif yolo_cls.lower() in ('pepero_almond', 'pepero_almond_front'):
                    mode = 'pepero'
            elif request.zone in ('display', 'inspect', 'all') and yolo_cls.lower() in ('postick', 'postick_front'):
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
                        f'[BACK_GUARD] zone={request.zone} pepero_almond_front(conf={confidence:.2f}) '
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
                        f'[BACK_GUARD] zone={request.zone} postick_front(conf={confidence:.2f}) '
                        f'-> product_back(postick) 하늘색 뒷면 교정 bbox={bbox}'
                    )
            u, v = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            if not (0 <= u < width and 0 <= v < height):
                continue
            col, row = int(u), int(v)
            patch = depth[max(0, row - 2):row + 3, max(0, col - 2):col + 3]
            valid = patch[np.isfinite(patch) & (patch > 0)]
            if not valid.size:
                # 유광 포장지(포스틱 등) 정중앙 5x5 픽셀에 IR 반사 홀(depth=0)이 생겨도
                # 검출 자체를 버리지 않도록 bbox 중앙 50% 영역에서 유효 깊이를 폴백 샘플링한다.
                bw_d, bh_d = x2 - x1, y2 - y1
                inner_patch = depth[
                    max(0, y1 + bh_d // 4):min(height, y2 - bh_d // 4),
                    max(0, x1 + bw_d // 4):min(width, x2 - bw_d // 4),
                ]
                valid = inner_patch[np.isfinite(inner_patch) & (inner_patch > 0)]
            if not valid.size:
                continue

            depth_mm = float(np.median(valid))
            flip_live_scan = request.zone == 'flip_zone' and color is not None
            display_color_scan = (
                request.zone in ('display', 'inspect', 'all')
                and color is not None
                and yolo_cls.lower() in (
                    'pepero_almond', 'pepero_almond_front', 'pepero',
                    'postick', 'postick_front',
                    'drink', 'drink_lying', 'drink_front', 'drink_back',
                    'product_back',
                )
            )
            display_align_scan = flip_live_scan or display_color_scan or (
                request.zone == 'display'
                and yolo_cls.lower() in (
                    'drink', 'drink_lying', 'drink_front', 'drink_back',
                    'pepero_almond', 'pepero_almond_front', 'pepero', 'product_back',
                )
            )
            u0, v0 = u, v
            refine_meta: dict = {}
            feat_res: FeaturePoseResult | None = None
            is_back_det = bool(det.get('is_backside', False)) or yolo_cls.lower() == 'product_back'
            if inbound_scan or display_align_scan:
                # 입고·진열대(1/2/3단)·Flip Zone은 LAB 컬러 실루엣으로 중심·회전각·3D 파지점을 정밀 추출한다.
                use_color = color if (inbound_scan or display_color_scan or flip_live_scan) else None
                refine_kwargs: dict = {'color': use_color, 'mode': mode, 'fx': fx, 'out_meta': refine_meta}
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
            if flip_live_scan and float(p_base[0]) < 145.0:
                # 로봇 베이스 본체·플랜지(X < 145mm)가 Flip Zone 상품으로 오검출되는 것을 차단한다.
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
            base_rz = camera_yaw_to_base_rz(
                yaw, t_base2gripper, self._t_gripper2camera, directed=(mode is not None),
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
                logger.info(
                    f'[{tag}] cls={yolo_cls} conf={confidence:.2f} bbox={bbox} '
                    f'uv=({u0:.1f},{v0:.1f})->({u:.1f},{v:.1f}) depth={depth_mm:.1f}mm '
                    f'ref_depth={ref_depth_mm:.1f}mm yaw={yaw:.1f} -> '
                    f'base={[round(x, 1) for x in p_base.tolist()]} rz={base_rz}{feat_note}'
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
                    rot_wh = det.get('rotated_wh_px') or refine_meta.get('rotated_wh_px')
                    if isinstance(rot_wh, (list, tuple)) and len(rot_wh) == 2 and fx > 0 and fy > 0:
                        short_mm = float(min(rot_wh)) * ref_depth_mm / float(fx)
                        long_mm = float(max(rot_wh)) * ref_depth_mm / float(fy)
                    else:
                        short_mm, long_mm = estimate_bbox_dimensions_mm(bbox, ref_depth_mm, fx, fy)
                except (ValueError, OverflowError):
                    product_name = 'product_back'
                else:
                    product_name = infer_product_from_dimensions(
                        short_mm, long_mm, view_zone=request.zone,
                        bbox_aspect_h_over_w=(y2 - y1) / (x2 - x1),
                    ) or 'product_back'
                info = lookup_catalog(self._catalog, product_name)
                yolo_cls = 'product_back'
                if (inbound_scan or flip_live_scan) and logger is not None and hasattr(logger, 'info'):
                    logger.info(
                        f'[BACK_INFER] zone={request.zone} inferred={product_name} '
                        f'rot_wh={refine_meta.get("rotated_wh_px") or det.get("rotated_wh_px")}'
                    )
            elif yolo_cls.lower() in ('drink_front', 'drink'):
                product_name = infer_drink_posture(bbox, depth_mm, fx, fy, view_zone=request.zone)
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
                    )
                    if measured is not None:
                        gx, gy, gz, local_ox, local_oy, n_pts = measured
                        grasp_point_base = [gx, gy, gz, 1.0]
                        if logger is not None and hasattr(logger, 'info'):
                            logger.info(
                                f'[GRASP_PC] zone={request.zone} kind={pc_kind} '
                                f'center={[round(v, 1) for v in p_base.tolist()]} '
                                f'measured={[round(gx, 1), round(gy, 1), round(gz, 1)]} '
                                f'local_off=({local_ox:+.1f},{local_oy:+.1f}) pts={n_pts}'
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
            )
            items.append(dict(depth_mm=depth_mm, xy=(float(p_base[0]), float(p_base[1])), product=product))

        if debug_img is not None:
            try:
                if flip_live_zone:
                    debug_path = '/tmp/flip_zone_debug.jpg'
                elif inbound_scan:
                    debug_path = '/tmp/inbound_det_debug.jpg'
                else:
                    debug_path = '/tmp/display_grasp_debug.jpg'
                cv2.imwrite(debug_path, debug_img)
                cv2.imwrite('/tmp/last_grasp_debug.jpg', debug_img)
            except Exception:
                pass
        items = assign_depth_layers(items, layer_gap_mm=self._layer_gap_mm)
        products = []
        for item in items:
            product = item['product']
            product.depth_layer = item['depth_layer']
            products.append(product)

        front_indices = [idx for idx, product in enumerate(products) if not product.is_backside]
        if request.run_vlm_inspection and self._vlm_enabled and front_indices:
            if color is not None:
                self._inspect_products(products, color, front_indices)
            else:
                self.get_logger().warning('2차 검수가 요청되었으나 컬러 프레임이 없어 Unjudgeable로 표시합니다.')
                for prod_idx in front_indices:
                    products[prod_idx].status = 'Unjudgeable'

        response.products = products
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
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((7, 7), dtype=np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((19, 19), dtype=np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        found: list[dict] = []
        for cnt in contours:
            area = float(cv2.contourArea(cnt))
            if area < 12000.0 or area > max_contour_area:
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
    ) -> tuple[float, float, float, float, float, int] | None:
        """실제 Depth+실루엣 minAreaRect 4개 꼭짓점을 로봇 Base 3D 좌표로 직접 역투영해 포스틱 코너 / 빼빼로 하단 모서리 파지점을 측정한다."""
        if box_pts_img is None or np.asarray(box_pts_img).shape != (4, 2) or depth is None or depth.size == 0:
            return None
        h_img, w_img = depth.shape[:2]
        pts_uv = np.asarray(box_pts_img, dtype=np.float64)
        # 각 꼭짓점 주변(안쪽 12px 보정)의 유효 Depth를 샘플링하되, 반사 홀이면 ref_depth_mm를 사용한다.
        center_uv = np.mean(pts_uv, axis=0)
        ds = np.empty(4, dtype=np.float64)
        for i in range(4):
            vec = center_uv - pts_uv[i]
            norm = float(np.hypot(vec[0], vec[1]))
            sample_uv = pts_uv[i] + (vec / norm) * min(18.0, norm * 0.2) if norm > 1e-3 else pts_uv[i]
            su = int(np.clip(round(sample_uv[0]), 0, w_img - 1))
            sv = int(np.clip(round(sample_uv[1]), 0, h_img - 1))
            patch = depth[max(0, sv - 4):min(h_img, sv + 5), max(0, su - 4):min(w_img, su + 5)]
            valid = patch[np.isfinite(patch) & (patch > 50.0) & (np.abs(patch - float(ref_depth_mm)) <= 95.0)]
            ds[i] = float(np.median(valid)) if valid.size >= 3 else float(ref_depth_mm)

        # XY 투영은 ref_depth_mm(상품 평면)로 통일해 원근 왜곡을 막고, 실측 Z는 각 코너 Depth에서 보존한다.
        pts_cam_xy = np.stack(
            [(pts_uv[:, 0] - cx) * float(ref_depth_mm) / fx, (pts_uv[:, 1] - cy) * float(ref_depth_mm) / fy,
             np.full(4, float(ref_depth_mm))],
            axis=1,
        )
        pts_cam_z = np.stack(
            [(pts_uv[:, 0] - cx) * ds / fx, (pts_uv[:, 1] - cy) * ds / fy, ds],
            axis=1,
        )
        t_b2c = t_base2gripper @ t_gripper2camera
        pts_base = pts_cam_xy @ t_b2c[:3, :3].T + t_b2c[:3, 3]
        pts_base_z = (pts_cam_z @ t_b2c[:3, :3].T + t_b2c[:3, 3])[:, 2]
        if (
            kind == 'postick'
            and abs(float(t_b2c[2, 2])) < 0.98
            and (
                (float(p_base[1]) < -335.0 and float(p_base[2]) < -20.0)
                or (float(p_base[0]) >= 350.0 and float(p_base[1]) >= -335.0 and float(p_base[2]) < 100.0)
            )
        ):
            # 기울어진 카메라(scan_inbound_pose 21° / scan_pose 20°)에서 부푼 봉지 상면 깊이로 바닥 납작 코너를
            # 역투영하면 16~51mm 시차가 생기므로, 코너 광선을 실제 바닥 실링 평면(입고 -100mm / 1단 +10mm)과 교차시킨다.
            # 1단(scan_pose)에서 검은 마커가 상단 실루엣을 끊어 box_pts_img가 y1보다 안쪽으로 10px 이상 축소된 경우
            # YOLO bbox 4꼭짓점으로 보강해 실제 2단 쪽(+X) 끝선 좌표를 잃지 않도록 한다.
            is_tier1_postick = float(p_base[1]) >= -335.0
            proj_uv = pts_uv
            if is_tier1_postick and bbox_px is not None and len(bbox_px) == 4:
                bx1, by1, bx2, by2 = (float(v) for v in bbox_px)
                if float(np.min(pts_uv[:, 1])) > by1 + 10.0:
                    proj_uv = np.array(
                        [[bx1, by1], [bx2, by1], [bx2, by2], [bx1, by2]],
                        dtype=np.float64,
                    )
            cam_o = t_b2c[:3, 3]
            dirs_cam = np.stack([(proj_uv[:, 0] - cx) / fx, (proj_uv[:, 1] - cy) / fy, np.ones(4)], axis=1)
            dirs_base = dirs_cam @ t_b2c[:3, :3].T
            if np.all(np.abs(dirs_base[:, 2]) > 0.1):
                z_plane = -100.0 if float(p_base[1]) < -335.0 else 10.0
                ts = (z_plane - float(cam_o[2])) / dirs_base[:, 2]
                if np.all(ts > 100.0):
                    pts_base = cam_o + ts[:, None] * dirs_base
                    pts_base_z = np.full(4, z_plane, dtype=np.float64)
                    p_base[0] = float(np.mean(pts_base[:, 0]))
                    p_base[1] = float(np.mean(pts_base[:, 1]))

        # Doosan ZYZ(0, 180, -base_rz) 기준 상품 로컬 축(lx: 우측 +X, ly: 상단 +Y)으로 투영한다.
        zyz_rad = np.deg2rad(-float(base_rz_deg))
        cos_r, sin_r = float(np.cos(zyz_rad)), float(np.sin(zyz_rad))
        dx = pts_base[:, 0] - float(p_base[0])
        dy = pts_base[:, 1] - float(p_base[1])
        lx = dx * cos_r - dy * sin_r
        ly = dx * sin_r + dy * cos_r

        if kind == 'postick':
            # 정방향 base_rz 기준 lx=단축(155mm, ±77.5mm), ly=장축(225mm, ±112.5mm).
            # 1단(scan_pose)은 경사 원근·마커 잘림 보정으로 실제 +X 끝단(-20mm 안쪽, 최대 -115mm)까지
            # 허용해 2단 쪽 납작 실링 코너를 정확히 물도록 한다.
            br_idx = int(np.argmax(lx - ly))
            lx_tip, ly_tip = float(lx[br_idx]), float(ly[br_idx])
            is_tier1_postick = float(p_base[0]) >= 350.0 and float(p_base[1]) >= -335.0 and float(p_base[2]) < 100.0
            if is_tier1_postick:
                ox = max(54.0, min(lx_tip - 27.0, 63.0))
                oy = min(-98.0, max(ly_tip + 24.0, -110.0))
            else:
                ox = max(59.0, min(lx_tip - 14.0, 66.0))
                oy = min(-95.0, max(ly_tip + 12.0, -105.0))
            if not (25.0 <= ox <= 95.0 and -128.0 <= oy <= -45.0):
                return None
            gx = float(p_base[0]) + ox * cos_r + oy * sin_r
            gy = float(p_base[1]) - ox * sin_r + oy * cos_r
            gz = float(pts_base_z[br_idx])
            return gx, gy, gz, ox, oy, 4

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
            if feat_sign != 0:
                if feat_sign < 0:
                    dx, dy = -dx, -dy
                    major_angle += 180.0
                shift_px = 28.0 * bottle_fx / depth_mm
                u_ref += shift_px * dx
                v_ref += shift_px * dy
                rz = round(normalize_rz_360_deg(major_angle + 90.0), 2)
                return u_ref, v_ref, 180.0 if rz == -180.0 else rz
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
            if balance:
                if balance < 0:
                    dx, dy = -dx, -dy
                    major_angle += 180.0
                shift_px = 28.0 * bottle_fx / depth_mm
                u_ref += shift_px * dx
                v_ref += shift_px * dy
            rz = round(normalize_rz_360_deg(major_angle + 90.0), 2)
            return u_ref, v_ref, 180.0 if rz == -180.0 else rz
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
