#!/usr/bin/env python3
"""Live built-in webcam + FeaturePoseEstimator 360-deg forward arrow viewer."""

from __future__ import annotations

import time
from threading import Lock

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from store_vision.core.catalog_utils import find_config_dir
from store_vision.core.feature_pose import FeaturePoseEstimator


class WebcamFeaturePoseViewer(Node):
    """노트북 웹캠(/webcam/image_raw)에서 기준 이미지 매칭으로 정방향 화살표를 시각화한다."""

    def __init__(self) -> None:
        super().__init__('webcam_feature_pose_viewer')
        self._bridge = CvBridge()
        self._lock = Lock()
        self._frame: np.ndarray | None = None
        self._target_mode = 'auto'

        ref_dir = find_config_dir() / 'ref_images'
        self._estimator = FeaturePoseEstimator(ref_dir=ref_dir, min_inliers=10)
        self._classes = ['pepero_almond_front', 'postick_front', 'drink_front']

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/webcam/image_raw', self._on_image, qos)
        cv2.namedWindow('Webcam 360-deg Feature Pose Viewer', cv2.WINDOW_NORMAL)
        self.create_timer(0.05, self._on_tick)

    def _on_image(self, msg: Image) -> None:
        img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        with self._lock:
            self._frame = img

    def _on_tick(self) -> None:
        with self._lock:
            frame = None if self._frame is None else self._frame.copy()
        if frame is None:
            return

        h, w = frame.shape[:2]
        t0 = time.perf_counter()

        if self._target_mode == 'auto':
            candidates = self._classes
        else:
            candidates = [self._target_mode]

        best_res = None
        best_cls = ''
        for cls_name in candidates:
            res = self._estimator.estimate_from_crop(frame, cls_name)
            if res.matched and (best_res is None or res.inliers > best_res.inliers):
                best_res = res
                best_cls = cls_name

        dt_ms = (time.perf_counter() - t0) * 1000.0

        if best_res is not None and best_res.matched:
            cx, cy = best_res.center_uv_roi if best_res.center_uv_roi else (w / 2.0, h / 2.0)
            cx_i, cy_i = int(round(cx)), int(round(cy))
            rad = np.deg2rad(best_res.rotation_deg)
            # rot=0deg -> 정방향 위쪽 (0, -1), 시계방향(+) 회전 시 (sin(rad), -cos(rad))
            ux, uy = np.sin(rad), -np.cos(rad)
            tip_x, tip_y = int(round(cx + 95 * ux)), int(round(cy + 95 * uy))

            arrow_col = (0, 255, 0) if best_res.is_upright else (0, 220, 255)
            cv2.circle(frame, (cx_i, cy_i), 7, (255, 0, 255), -1)
            cv2.arrowedLine(frame, (cx_i, cy_i), (tip_x, tip_y), arrow_col, 4, tipLength=0.28)

            state = 'UPRIGHT' if best_res.is_upright else 'ROTATED'
            txt1 = (
                f'{best_cls} [{state}] rot={best_res.rotation_deg:+.1f}deg '
                f'| inliers={best_res.inliers} | {dt_ms:.1f}ms'
            )
            txt2 = f'ref={best_res.matched_ref} | scale={best_res.scale:.2f}'
            cv2.putText(frame, txt1, (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.62, arrow_col, 2)
            cv2.putText(frame, txt2, (14, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 2)
        else:
            cv2.putText(
                frame, f'No match ({self._target_mode}) | {dt_ms:.1f}ms',
                (14, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 120, 255), 2,
            )

        cv2.putText(
            frame, 'Keys: [0]Auto [1]Pepero [2]Postick [3]Drink | [q/ESC]Quit',
            (14, h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (220, 220, 220), 1,
        )
        cv2.imshow('Webcam 360-deg Feature Pose Viewer', frame)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord('q'), 27):
            raise SystemExit(0)
        elif key == ord('0'):
            self._target_mode = 'auto'
        elif key == ord('1'):
            self._target_mode = 'pepero_almond_front'
        elif key == ord('2'):
            self._target_mode = 'postick_front'
        elif key == ord('3'):
            self._target_mode = 'drink_front'


def main() -> None:
    rclpy.init()
    node = WebcamFeaturePoseViewer()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
