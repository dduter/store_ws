"""정지한 D435i 화면의 선택 지점을 로봇 기준 좌표로 조회한다."""

from pathlib import Path
from time import monotonic

import cv2
import numpy as np
import rclpy
from dsr_msgs2.srv import GetCurrentPosx
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from store_vision.core.coordinate_math import (
    camera_to_base_3d,
    is_valid_se3_matrix,
    pixel_to_camera_3d,
    pose_6d_to_matrix,
)
from store_vision.nodes.image_utils import image_msg_to_numpy


def capture(node):
    frames = {}
    subscriptions = (
        (Image, '/camera/color/image_raw', 'color'),
        (Image, '/camera/aligned_depth_to_color/image_raw', 'depth'),
        (CameraInfo, '/camera/color/camera_info', 'info'),
    )
    for message_type, topic, key in subscriptions:
        node.create_subscription(
            message_type, topic, lambda message, name=key: frames.update({name: message}),
            qos_profile_sensor_data,
        )
    deadline = monotonic() + 5.0
    while len(frames) != len(subscriptions) and monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    if len(frames) != len(subscriptions):
        missing = [topic for _, topic, key in subscriptions if key not in frames]
        raise RuntimeError(f"카메라 입력 없음: {', '.join(missing)}")
    return frames['color'], frames['depth'], frames['info']


def show_points(color, depth, intrinsics, robot_transform, calibration):
    window = 'Inbound depth probe'
    display = color.copy()

    def select(event, x, y, _flags, _context):
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        patch = depth[max(0, y - 2):y + 3, max(0, x - 2):x + 3]
        valid = patch[np.isfinite(patch) & (patch > 0)]
        if not valid.size:
            print(f'픽셀 ({x}, {y}): 유효 깊이 없음', flush=True)
            return
        depth_mm = float(np.median(valid))
        point = pixel_to_camera_3d(x, y, depth_mm, *intrinsics)
        base = camera_to_base_3d(point, robot_transform, calibration)
        print(
            f'픽셀 ({x}, {y}) · 깊이 {depth_mm:.1f} mm · '
            f'로봇 XYZ [{base[0]:.1f}, {base[1]:.1f}, {base[2]:.1f}] mm',
            flush=True,
        )
        cv2.circle(display, (x, y), 5, (0, 255, 0), 2)
        cv2.imshow(window, display)

    cv2.imshow(window, display)
    cv2.setMouseCallback(window, select)
    print('윗면 중앙과 상자 안쪽 바닥을 차례로 클릭하세요. q 또는 Esc로 종료합니다.', flush=True)
    while cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) >= 1:
        if cv2.waitKey(50) & 0xFF in (ord('q'), 27):
            break


def main():
    rclpy.init()
    node = Node('inbound_depth_probe')
    try:
        color_msg, depth_msg, info = capture(node)
        color = image_msg_to_numpy(color_msg)
        if color_msg.encoding == 'rgb8':
            color = cv2.cvtColor(color, cv2.COLOR_RGB2BGR)
        depth = image_msg_to_numpy(depth_msg)
        if color.shape[:2] != depth.shape or depth.shape != (info.height, info.width):
            raise RuntimeError('컬러, 정렬 깊이, 카메라 정보의 해상도가 다릅니다.')

        client = node.create_client(
            GetCurrentPosx, '/dsr01/dsr_controller2/aux_control/get_current_posx',
        )
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError('Doosan 현재 자세 조회 서비스를 찾을 수 없습니다.')
        future = client.call_async(GetCurrentPosx.Request(ref=0))
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
        response = future.result() if future.done() else None
        if response is None or not response.success or not response.task_pos_info:
            raise RuntimeError('Doosan 현재 자세 조회에 실패했습니다.')
        robot_transform = pose_6d_to_matrix(response.task_pos_info[0].data[:6])
        config = Path(__file__).resolve().parents[1] / 'config'
        calibration = np.load(config / 'calibration' / 'T_gripper2camera.npy')
        if not is_valid_se3_matrix(calibration):
            raise RuntimeError('카메라 보정 행렬이 유효하지 않습니다.')
        intrinsics = (info.k[0], info.k[4], info.k[2], info.k[5])
        if not np.isfinite(intrinsics).all() or min(intrinsics[:2]) <= 0:
            raise RuntimeError('카메라 내부 파라미터가 유효하지 않습니다.')
        show_points(color, depth, intrinsics, robot_transform, calibration)
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
