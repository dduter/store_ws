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
            ('d435i_vest_estop_enabled', True), ('d435i_vest_conf_threshold', 0.70),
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
        debug_img = color.copy() if ((inbound_scan or flip_live_zone) and color is not None and color.size) else None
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
            u, v = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            if not (0 <= u < width and 0 <= v < height):
                continue
            col, row = int(u), int(v)
            patch = depth[max(0, row - 2):row + 3, max(0, col - 2):col + 3]
            valid = patch[np.isfinite(patch) & (patch > 0)]
            if not valid.size:
                continue

            depth_mm = float(np.median(valid))
            flip_live_scan = request.zone == 'flip_zone' and color is not None
            display_pepero_scan = (
                request.zone in ('display', 'inspect')
                and yolo_cls.lower() in ('pepero_almond', 'pepero_almond_front', 'pepero', 'product_back')
            )
            display_align_scan = flip_live_scan or display_pepero_scan or (
                request.zone == 'display'
                and yolo_cls.lower() in (
                    'drink', 'drink_lying', 'drink_front', 'drink_back', 'product_back',
                )
            )
            u0, v0 = u, v
            refine_meta: dict = {}
            is_back_det = bool(det.get('is_backside', False)) or yolo_cls.lower() == 'product_back'
            if inbound_scan or display_align_scan:
                # 3단 빼빼로·Flip Zone은 LAB 컬러 실루엣으로 중심과 회전각을 정밀 추출한다.
                use_color = color if (inbound_scan or display_pepero_scan or flip_live_scan) else None
                refine_kwargs: dict = {'color': use_color, 'mode': mode, 'fx': fx}
                if is_back_det and use_color is not None:
                    refine_kwargs['out_meta'] = refine_meta
                if debug_img is not None:
                    refine_kwargs['debug_canvas'] = debug_img
                refine_fn = getattr(
                    self, '_refine_pose_from_depth_silhouette',
                    PerceptionNode._refine_pose_from_depth_silhouette,
                )
                u, v, yaw = refine_fn(
                    depth, bbox, depth_mm, u, v, yaw,
                    **refine_kwargs,
                )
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
            base_rz = camera_yaw_to_base_rz(
                yaw, t_base2gripper, self._t_gripper2camera, directed=(mode is not None),
            )
            logger = self.get_logger() if hasattr(self, 'get_logger') else None
            if (inbound_scan or flip_live_scan) and logger is not None and hasattr(logger, 'info'):
                tag = 'FLIP_DET' if flip_live_scan else 'INBOUND_DET'
                logger.info(
                    f'[{tag}] cls={yolo_cls} conf={confidence:.2f} bbox={bbox} '
                    f'uv=({u0:.1f},{v0:.1f})->({u:.1f},{v:.1f}) depth={depth_mm:.1f}mm '
                    f'ref_depth={ref_depth_mm:.1f}mm yaw={yaw:.1f} -> '
                    f'base={[round(x, 1) for x in p_base.tolist()]} rz={base_rz}'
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
                    # 파지 방향(그리퍼 양 핑거 열림 축 = yaw)을 자홍색 선으로 표시
                    yr = np.deg2rad(yaw)
                    cv2.line(
                        debug_img,
                        (int(round(u - 35 * np.cos(yr))), int(round(v - 35 * np.sin(yr)))),
                        (int(round(u + 35 * np.cos(yr))), int(round(v + 35 * np.sin(yr)))),
                        (255, 0, 255), 2,
                    )
                    label = f'{yolo_cls} yaw={yaw:.1f} rz={base_rz:.1f} xy=({p_base[0]:.0f},{p_base[1]:.0f})'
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
            product = DetectedProduct(
                track_id=f'det_{idx}', yolo_class=yolo_cls, product_name=product_name,
                is_backside=backside, confidence=confidence, bbox_px=bbox,
                # 파지 깊이 보정은 로봇 실행기가 적용한다. Z는 표면 높이(mm)로 전달한다.
                pose_3d_base=[*p_base.tolist(), base_rz],
                grasp_width_mm=float(info.get('grasp_width_mm', 60.0)),
                status='NeedsReorientation' if backside else 'Normal',
            )
            items.append(dict(depth_mm=depth_mm, xy=(float(p_base[0]), float(p_base[1])), product=product))

        if debug_img is not None:
            try:
                debug_path = '/tmp/flip_zone_debug.jpg' if flip_live_zone else '/tmp/inbound_det_debug.jpg'
                cv2.imwrite(debug_path, debug_img)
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
    def _detect_unmatched_inbound_back_boxes(
        color: np.ndarray,
        existing_boxes: list[list[int]],
        *,
        zone: str = 'inbound',
    ) -> list[dict]:
        """입고상자 또는 Flip Zone에서 YOLO가 놓친 뒷면(product_back) 상품을 LAB 색차 실루엣으로 보완 검출한다."""
        h_img, w_img = color.shape[:2]
        if zone == 'flip_zone':
            rx1, ry1 = int(0.22 * w_img), int(0.15 * h_img)
            rx2, ry2 = int(0.78 * w_img), int(0.85 * h_img)
        else:
            rx1, ry1 = int(0.24 * w_img), int(0.20 * h_img)
            rx2, ry2 = int(0.78 * w_img), int(0.90 * h_img)
        if rx2 - rx1 < 100 or ry2 - ry1 < 100:
            return []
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
            if area < 12000.0:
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
            major = angle if rw > rh else angle + 90.0
            found.append({
                'class_name': 'product_back',
                'is_backside': True,
                'conf': 0.85,
                'bbox_px': [x1, y1, x2, y2],
                'yaw_deg': float(normalize_rz_deg(major + 90.0)),
                'rotated_wh_px': [float(min(rw, rh)), float(max(rw, rh))],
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
        roi_depth_raw = depth[py1:py2, px1:px2].astype(np.float32)
        valid_d_raw = np.isfinite(roi_depth_raw) & (roi_depth_raw > 0)
        border_bg = border
        if np.isfinite(depth_mm) and depth_mm > 0:
            # 3단 등 높은 선반 끝에서 바깥쪽 바닥/노트북/조끼(깊이 급락)가 배경 추정을 오염시키지 않도록 제외한다.
            near_border = border & valid_d_raw & (np.abs(roi_depth_raw - depth_mm) <= 70.0)
            if np.count_nonzero(near_border) >= 30:
                border_bg = near_border
        if bottle_fx is None and color is not None and color.shape[:2] == depth.shape[:2] and np.count_nonzero(border_bg) >= 30:
            roi_bgr = color[py1:py2, px1:px2]
            roi_lab = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
            bg_med = np.median(roi_lab[border_bg], axis=0)
            d_ab = np.hypot(roi_lab[:, :, 1] - bg_med[1], roi_lab[:, :, 2] - bg_med[2])
            d_l = np.abs(roi_lab[:, :, 0] - bg_med[0])
            bg_ab_p95 = float(np.percentile(d_ab[border_bg], 95))
            bg_l_p95 = float(np.percentile(d_l[border_bg], 95))
            cand = ((d_ab > max(12.0, bg_ab_p95 + 8.0)) | (d_l > max(35.0, bg_l_p95 + 15.0))).astype(np.uint8) * 255
            inner = np.zeros_like(cand)
            inner[iy1:iy2, ix1:ix2] = 255
            cand = cv2.bitwise_and(cand, inner)
            # 적층·혼재 시 아래층 상품이나 상자 바닥이 LAB 마스크에 섞이지 않도록 중심 깊이(±45mm)로 게이팅한다.
            if np.isfinite(depth_mm) and depth_mm > 0 and np.count_nonzero(valid_d_raw) >= 20:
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
            border_valid = valid & border_bg
            if np.count_nonzero(border_valid) >= 20:
                # 카메라 기울기에 의한 Y축 방향 배경 깊이 구배를 선형 피팅해 제거한다.
                by_idx, bx_idx = np.nonzero(border_valid)
                bz_val = roi[border_valid]
                A = np.column_stack([bx_idx, by_idx, np.ones_like(bx_idx)])
                coeffs, _, _, _ = np.linalg.lstsq(A, bz_val, rcond=None)
                yy, xx = np.indices((rh_px, rw_px), dtype=np.float32)
                floor_plane = coeffs[0] * xx + coeffs[1] * yy + coeffs[2]
                # 상자 바닥 평면보다 12mm 이상 카메라 쪽으로 솟아오른 영역이 상품 실루엣이다.
                elev = floor_plane - roi
                elev_map = elev
                cand = (valid & (elev >= 12.0) & (elev <= 90.0)).astype(np.uint8) * 255
                inner = np.zeros_like(cand)
                inner[iy1:iy2, ix1:ix2] = 255
                cand = cv2.bitwise_and(cand, inner)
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
        if out_meta is not None and rw > 0 and rh > 0:
            out_meta['rotated_wh_px'] = [float(min(rw, rh)), float(max(rw, rh))]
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
        if bottle_fx is not None:
            silhouette = np.zeros_like(fg)
            cv2.drawContours(silhouette, [largest], -1, 255, cv2.FILLED)
            ys, xs = np.nonzero(silhouette)
            rad = np.deg2rad(major_angle)
            dx, dy = np.cos(rad), np.sin(rad)
            proj = (xs - cx) * dx + (ys - cy) * dy
            half_len = max(float(np.max(proj)), float(-np.min(proj)))
            balance = 0
            if color is not None and color.shape[:2] == depth.shape[:2]:
                # 채운 외곽선 내부의 깊이 누락 픽셀도 색상 판별에 사용한다.
                roi_bgr = color[py1:py2, px1:px2]
                pixels = roi_bgr[ys, xs].astype(np.int16)
                b, g, r = pixels.T
                red = (r > g + 35) & (r > b + 35) & (r > 80)
                white = (pixels.min(axis=1) > 175) & (np.ptp(pixels, axis=1) < 45)
                pos_score = np.count_nonzero(red & (proj >= 0.30 * half_len))
                neg_score = np.count_nonzero(red & (proj <= -0.30 * half_len))
                pos_score += 3 * np.count_nonzero(white & (proj >= 0.60 * half_len))
                neg_score += 3 * np.count_nonzero(white & (proj <= -0.60 * half_len))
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

                    if contam_detector is not None:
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
