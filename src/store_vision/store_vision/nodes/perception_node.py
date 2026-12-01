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
        self._depth_frames: deque[tuple[int, np.ndarray]] = deque(maxlen=48)
        self._latest_detections: list[dict] = []
        self._latest_depth: np.ndarray | None = None
        self._latest_color: np.ndarray | None = None
        self._color_frames: deque[tuple[float, np.ndarray]] = deque(maxlen=60)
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
        if zone == 'inbound_trial':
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
        inbound_trial = request.zone == 'inbound_trial'
        with self._lock:
            depth = self._latest_depth
            if inbound_trial:
                scan_started_ns = self.get_clock().now().nanoseconds

                def matched_depth():
                    stamp = self._detection_stamp_ns
                    if stamp <= scan_started_ns:
                        return None
                    # CPU 추론이 끝날 때는 최신 깊이 프레임이 이미 앞서 갈 수 있다.
                    # 검출 영상과 가장 가까운 촬영 후 깊이를 이력에서 찾는다.
                    closest = min(
                        ((abs(ts - stamp), ts, frame)
                         for ts, frame in self._depth_frames if ts > scan_started_ns),
                        key=lambda item: item[:2], default=None,
                    )
                    return closest if closest is not None and closest[0] <= 100_000_000 else None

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

        if inbound_trial and not has_camera_info:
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
        for idx, det in enumerate(detections):
            if not isinstance(det, dict):
                continue
            yolo_cls = str(det.get('class_name', '')).strip()
            if not yolo_cls or yolo_cls.lower() in ('vest', 'fluorescent_vest'):
                continue
            try:
                x1, y1, x2, y2 = bbox = [int(value) for value in det['bbox_px']]
                yaw = normalize_rz_deg(det.get('yaw_deg', 0.0))
                confidence = float(det.get('conf', 0.0))
            except (TypeError, ValueError, KeyError, OverflowError):
                continue
            if x1 >= x2 or y1 >= y2 or not np.isfinite(confidence):
                continue
            u, v = (x1 + x2) / 2.0, (y1 + y2) / 2.0
            if not (0 <= u < width and 0 <= v < height):
                continue
            col, row = int(u), int(v)
            patch = depth[max(0, row - 2):row + 3, max(0, col - 2):col + 3]
            valid = patch[np.isfinite(patch) & (patch > 0)]
            if not valid.size:
                continue

            depth_mm = float(np.median(valid))
            if inbound_trial:
                u, v, yaw = self._refine_pose_from_depth_silhouette(
                    depth, bbox, depth_mm, u, v, yaw, color=color,
                )
            p_cam = pixel_to_camera_3d(u, v, depth_mm, fx, fy, cx, cy)
            p_base = camera_to_base_3d(p_cam, t_base2gripper, self._t_gripper2camera)
            base_rz = camera_yaw_to_base_rz(yaw, t_base2gripper, self._t_gripper2camera)
            backside = bool(det.get('is_backside', False)) or yolo_cls.lower() == 'product_back'
            info = lookup_catalog(self._catalog, yolo_cls)
            unknown_backside = backside and (not info or yolo_cls.lower() == 'product_back')
            product_name = info.get('name') or info.get('display_name') or yolo_cls
            if unknown_backside:
                try:
                    short_mm, long_mm = estimate_bbox_dimensions_mm(bbox, depth_mm, fx, fy)
                except (ValueError, OverflowError):
                    product_name = 'product_back'
                else:
                    product_name = infer_product_from_dimensions(
                        short_mm, long_mm, view_zone=request.zone,
                        bbox_aspect_h_over_w=(y2 - y1) / (x2 - x1),
                    ) or 'product_back'
                info = lookup_catalog(self._catalog, product_name)
                yolo_cls = 'product_back'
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
    def _refine_pose_from_depth_silhouette(
        depth: np.ndarray,
        bbox: list[int],
        depth_mm: float,
        u0: float,
        v0: float,
        fallback_yaw: float,
        *,
        color: np.ndarray | None = None,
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

        fg = None
        if color is not None and color.shape[:2] == depth.shape[:2] and np.count_nonzero(border) >= 30:
            roi_bgr = color[py1:py2, px1:px2]
            roi_lab = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
            bg_med = np.median(roi_lab[border], axis=0)
            d_ab = np.hypot(roi_lab[:, :, 1] - bg_med[1], roi_lab[:, :, 2] - bg_med[2])
            d_l = np.abs(roi_lab[:, :, 0] - bg_med[0])
            bg_ab_p95 = float(np.percentile(d_ab[border], 95))
            bg_l_p95 = float(np.percentile(d_l[border], 95))
            cand = ((d_ab > max(12.0, bg_ab_p95 + 8.0)) | (d_l > max(35.0, bg_l_p95 + 15.0))).astype(np.uint8) * 255
            inner = np.zeros_like(cand)
            inner[iy1:iy2, ix1:ix2] = 255
            cand = cv2.bitwise_and(cand, inner)
            cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((5, 5), dtype=np.uint8))
            cand = cv2.morphologyEx(cand, cv2.MORPH_CLOSE, np.ones((15, 15), dtype=np.uint8))
            fill = float(np.count_nonzero(cand)) / float(max(1, bw * bh))
            if 0.25 <= fill <= 0.96:
                fg = cand

        if fg is None:
            roi = depth[py1:py2, px1:px2].astype(np.float32)
            valid = np.isfinite(roi) & (roi > 0)
            border_valid = valid & border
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
        (cx, cy), (rw, rh), angle = cv2.minAreaRect(hull)
        if rw > rh:
            angle += 90.0
        angle = normalize_rz_deg(float(angle))
        u_ref = float(px1 + cx)
        v_ref = float(py1 + cy)
        if abs(u_ref - u0) > 0.25 * bw or abs(v_ref - v0) > 0.25 * bh:
            u_ref, v_ref = u0, v0
        return u_ref, v_ref, round(angle, 2)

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
