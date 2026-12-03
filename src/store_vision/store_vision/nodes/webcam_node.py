from pathlib import Path
from threading import Lock
from time import monotonic

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from store_interfaces.msg import NodeHealth

from store_vision.nodes.image_utils import numpy_to_image_msg


_BY_ID_DIR = Path('/dev/v4l/by-id')
_LOGITECH_PATTERNS = (
    '*046d*C270*video-index0',
    '*C270*video-index0',
    '*046d*video-index0',
)


def resolve_webcam_source(
    camera_index: int,
    device_path: str = '',
    by_id_dir: Path = _BY_ID_DIR,
) -> int | str:
    """Resolve webcam source: explicit device_path -> Logitech C270 by-id -> camera_index."""
    explicit = (device_path or '').strip()
    if explicit:
        return explicit
    if by_id_dir.is_dir():
        for pattern in _LOGITECH_PATTERNS:
            matches = sorted(by_id_dir.glob(pattern))
            if matches:
                return str(matches[0])
    return camera_index


def _iter_non_realsense_video_devices(primary: int | str) -> list[int | str]:
    """primary 후보 뒤에 RealSense·IPU6 raw 서브디바이스를 제외한 V4L2 캡처 장치를 후순위로 추가한다."""
    candidates: list[int | str] = []
    sys_v4l = Path('/sys/class/video4linux')
    primary_is_realsense = False
    if isinstance(primary, int) and (sys_v4l / f'video{primary}' / 'name').is_file():
        pname = (sys_v4l / f'video{primary}' / 'name').read_text(encoding='utf-8', errors='ignore').lower()
        if 'realsense' in pname or 'ipu6 isys' in pname:
            primary_is_realsense = True
    if not primary_is_realsense:
        candidates.append(primary)

    if _BY_ID_DIR.is_dir():
        for entry in sorted(_BY_ID_DIR.glob('*video-index0')):
            low = entry.name.lower()
            if 'realsense' in low:
                continue
            path_str = str(entry)
            if path_str not in candidates:
                candidates.append(path_str)

    if sys_v4l.is_dir():
        for dev_dir in sorted(sys_v4l.glob('video*'), key=lambda p: int(p.name[5:]) if p.name[5:].isdigit() else 999):
            name_file = dev_dir / 'name'
            idx_file = dev_dir / 'index'
            dev_name = name_file.read_text(encoding='utf-8', errors='ignore').strip().lower() if name_file.is_file() else ''
            sub_idx = idx_file.read_text(encoding='utf-8', errors='ignore').strip() if idx_file.is_file() else '0'
            if sub_idx != '0' or 'realsense' in dev_name or 'ipu6 isys' in dev_name or 'metadata' in dev_name:
                continue
            dev_num = int(dev_dir.name[5:]) if dev_dir.name[5:].isdigit() else None
            cand: int | str = dev_num if dev_num is not None else f'/dev/{dev_dir.name}'
            if cand not in candidates:
                candidates.append(cand)

    if primary not in candidates:
        candidates.append(primary)
    return candidates


class WebcamNode(Node):
    """조끼 검출용 USB 영상 발행과 원격 모드의 카메라 인계를 담당한다."""

    def __init__(self) -> None:
        super().__init__('webcam_node')
        self.declare_parameters('', [
            ('camera_index', 0), ('device_path', ''), ('width', 640), ('height', 480),
            ('fps', 24.0), ('mirror', True), ('release_on_remote', False),
            ('mock_mode', False), ('heartbeat_period_sec', 2.0),
        ])
        param = self.get_parameter
        self._camera_index = param('camera_index').value
        self._device_path = param('device_path').value
        self._active_source: int | str = self._camera_index
        self._width = param('width').value
        self._height = param('height').value
        self._fps = param('fps').value
        self._mirror = bool(param('mirror').value)
        self._release_on_remote = bool(param('release_on_remote').value)
        self._mock = param('mock_mode').value
        self._mock_frame = np.zeros((self._height, self._width, 3), dtype=np.uint8) if self._mock else None
        self._cap_lock = Lock()
        self._capture = None
        self._mode = ''
        self._override = False
        self._retry_at = 0.0

        self.image_pub = self.create_publisher(Image, '/webcam/image_raw', 10)
        self._health_pub = self.create_publisher(NodeHealth, '/store/node_health', 10)
        self.create_subscription(String, '/store/mode/state', self.on_mode_state, 10)
        override_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Bool, '/store/mode/remote_override', self.on_override, override_qos)
        self.create_timer(1.0 / self._fps, self._publish_frame)
        self.create_timer(param('heartbeat_period_sec').value, self.publish_heartbeat)

    @property
    def _remote(self) -> bool:
        return self._release_on_remote and (self._override or self._mode == 'REMOTE')

    def on_mode_state(self, msg: String) -> None:
        was_remote = self._remote
        self._mode = msg.data.strip().upper()
        self._update_capture(was_remote)

    def on_override(self, msg: Bool) -> None:
        was_remote = self._remote
        self._override = msg.data
        self._update_capture(was_remote)

    def _update_capture(self, was_remote: bool) -> None:
        if self._remote:
            with self._cap_lock:
                self._release_capture()
            self.publish_heartbeat()
        elif was_remote:
            # 브라우저 getUserMedia 트랙 종료 직후 V4L2 드라이버가 장치를 완전히 놓을 시간을 확보한다.
            self._retry_at = monotonic() + 0.5

    def _release_capture(self) -> None:
        if self._capture is not None:
            self._capture.release()
            self._capture = None

    def _publish_frame(self) -> None:
        if self._remote:
            return
        frame = self._mock_frame
        if not self._mock:
            with self._cap_lock:
                if self._remote:
                    return
                if self._capture is None:
                    if monotonic() < self._retry_at:
                        return
                    self._retry_at = monotonic() + 1.0
                    primary = resolve_webcam_source(self._camera_index, self._device_path)
                    candidates = [primary] if (self._device_path or '').strip() else _iter_non_realsense_video_devices(primary)
                    opened_cap = None
                    for source in candidates:
                        self._active_source = source
                        capture = cv2.VideoCapture(source)
                        if capture.isOpened():
                            opened_cap = capture
                            break
                        capture.release()
                    if opened_cap is None:
                        return
                    self._capture = opened_cap
                    opened_cap.set(cv2.CAP_PROP_FRAME_WIDTH, self._width)
                    opened_cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self._height)
                    opened_cap.set(cv2.CAP_PROP_FPS, self._fps)
                ok, frame = self._capture.read()
                if not ok:
                    self._release_capture()
                    self._retry_at = monotonic() + 1.0
                    return

        if self._mirror and frame is not None:
            frame = cv2.flip(frame, 1)

        stamp = self.get_clock().now().to_msg()
        self.image_pub.publish(numpy_to_image_msg(frame, 'bgr8', stamp, 'webcam_optical_frame'))

    def publish_heartbeat(self) -> None:
        if self._remote:
            state, message = 'REMOTE', '원격 조작에 웹캠을 인계했습니다.'
        elif self._mock:
            state, message = 'OK', '모의 웹캠 영상을 발행 중입니다.'
        elif self._capture is None:
            state, message = 'WAITING', f'웹캠 장치 {self._active_source} 연결을 기다리는 중입니다.'
        else:
            state, message = 'OK', f'웹캠 장치 {self._active_source} 영상을 발행 중입니다.'
        self._health_pub.publish(NodeHealth(
            node_name=self.get_name(), alive=True, state=state, message=message,
            stamp=self.get_clock().now().to_msg(),
        ))

    def destroy_node(self):
        with self._cap_lock:
            self._release_capture()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WebcamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
