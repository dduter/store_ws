"""OpenCV feature-matching + strict black-marker contamination detector."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import cv2
import numpy as np


@dataclass(frozen=True)
class ContaminationResult:
    """Result of inspecting a single product crop for surface contamination."""

    is_contaminated: bool
    score: float
    diff_ratio: float
    marker_ratio: float
    match_inliers: int
    matched_ref: str
    reason: str
    method: str


@dataclass
class _ReferenceEntry:
    name: str
    bgr: np.ndarray
    keypoints: tuple[cv2.KeyPoint, ...]
    descriptors: np.ndarray


class ContaminationDetector:
    """Detect black-marker contamination via SIFT/ORB alignment and morphological ink filtering."""

    _IMAGE_EXTS = {'.jpg', '.jpeg', '.png', '.bmp', '.webp'}

    def __init__(
        self,
        ref_dir: str | Path,
        min_inliers: int = 20,
        diff_thresh: float = 32.0,
        area_ratio_thresh: float = 0.008,
        ratio_test: float = 0.75,
        max_side: int = 480,
    ) -> None:
        self.ref_dir = Path(ref_dir)
        self.min_inliers = int(min_inliers)
        self.diff_thresh = float(diff_thresh)
        self.area_ratio_thresh = float(area_ratio_thresh)
        self.ratio_test = float(ratio_test)
        self.max_side = int(max_side)

        if hasattr(cv2, 'SIFT_create'):
            self._extractor = cv2.SIFT_create(nfeatures=800)
            self._matcher = cv2.BFMatcher(cv2.NORM_L2)
        elif hasattr(cv2, 'AKAZE_create'):
            self._extractor = cv2.AKAZE_create()
            self._matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        else:
            self._extractor = cv2.ORB_create(nfeatures=1000)
            self._matcher = cv2.BFMatcher(cv2.NORM_HAMMING)

        self._refs: dict[str, list[_ReferenceEntry]] = {}
        self.reload_references()

    def reload_references(self) -> None:
        """Load and precompute descriptors for all reference images under ref_dir."""
        self._refs.clear()
        if not self.ref_dir.exists():
            return

        for entry in sorted(self.ref_dir.iterdir()):
            if entry.is_dir():
                cls_name = entry.name
                for img_path in sorted(entry.iterdir()):
                    if img_path.suffix.lower() in self._IMAGE_EXTS:
                        self._add_reference(cls_name, img_path)
            elif entry.is_file() and entry.suffix.lower() in self._IMAGE_EXTS:
                self._add_reference(entry.stem, entry)

    def _resize_if_needed(self, img: np.ndarray) -> np.ndarray:
        h, w = img.shape[:2]
        longest = max(h, w)
        if longest <= self.max_side or longest == 0:
            return img
        scale = self.max_side / float(longest)
        return cv2.resize(
            img,
            (max(1, int(round(w * scale))), max(1, int(round(h * scale)))),
            interpolation=cv2.INTER_AREA,
        )

    def _extract_features(
        self, bgr: np.ndarray
    ) -> tuple[tuple[cv2.KeyPoint, ...], Optional[np.ndarray]]:
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        kps, desc = self._extractor.detectAndCompute(gray, None)
        return tuple(kps or ()), desc

    def _add_reference(self, class_name: str, img_path: Path) -> None:
        bgr = cv2.imread(str(img_path))
        if bgr is None or bgr.size == 0:
            return
        bgr = self._resize_if_needed(bgr)
        kps, desc = self._extract_features(bgr)
        if desc is None or len(kps) < 4:
            return
        self._refs.setdefault(class_name, []).append(
            _ReferenceEntry(
                name=f'{class_name}/{img_path.name}',
                bgr=bgr,
                keypoints=kps,
                descriptors=desc,
            )
        )

    @property
    def loaded_classes(self) -> list[str]:
        return sorted(self._refs.keys())

    @staticmethod
    def _is_valid_homography(homography: np.ndarray, ref_shape: tuple[int, int]) -> bool:
        if homography is None or homography.shape != (3, 3):
            return False
        det = float(np.linalg.det(homography[:2, :2]))
        if not (0.05 <= abs(det) <= 20.0):
            return False
        h, w = ref_shape
        corners = np.float32([[0, 0], [w, 0], [w, h], [0, h]]).reshape(-1, 1, 2)
        warped = cv2.perspectiveTransform(corners, homography)
        if not np.isfinite(warped).all():
            return False
        return bool(cv2.isContourConvex(np.int32(warped)))

    def _match_best_reference(
        self,
        crop_kps: tuple[cv2.KeyPoint, ...],
        crop_desc: np.ndarray,
        refs: list[_ReferenceEntry],
    ) -> tuple[Optional[_ReferenceEntry], Optional[np.ndarray], int]:
        best_ref: Optional[_ReferenceEntry] = None
        best_h: Optional[np.ndarray] = None
        best_inliers = 0

        for ref in refs:
            if crop_desc.dtype != ref.descriptors.dtype:
                continue
            if crop_desc.shape[1] != ref.descriptors.shape[1]:
                continue
            raw_matches = self._matcher.knnMatch(crop_desc, ref.descriptors, k=2)
            good = []
            for pair in raw_matches:
                if len(pair) < 2:
                    continue
                m, n = pair
                if m.distance < self.ratio_test * n.distance:
                    good.append(m)
            if len(good) < 4:
                continue

            src_pts = np.float32([crop_kps[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
            dst_pts = np.float32([ref.keypoints[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
            homography, mask = cv2.findHomography(src_pts, dst_pts, cv2.RANSAC, 5.0)
            if homography is None or mask is None:
                continue
            if not self._is_valid_homography(homography, ref.bgr.shape[:2]):
                continue
            inliers = int(mask.ravel().sum())
            if inliers > best_inliers:
                best_inliers = inliers
                best_ref = ref
                best_h = homography

        return best_ref, best_h, best_inliers

    @staticmethod
    def _filter_dense_blobs(mask: np.ndarray, min_area: int) -> int:
        # 5x5 opening suppresses thin printed digits (e.g., date labels) while keeping marker strokes.
        kernel_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        kernel_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        cleaned = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel_open)
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, kernel_close)

        num_labels, _, stats, _ = cv2.connectedComponentsWithStats(cleaned)
        total_area = 0
        for label_id in range(1, num_labels):
            area = int(stats[label_id, cv2.CC_STAT_AREA])
            if area >= min_area:
                total_area += area
        return total_area

    @staticmethod
    def _black_marker_pixel_mask(bgr: np.ndarray, lab: Optional[np.ndarray] = None) -> np.ndarray:
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        if lab is None:
            lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
        return (
            (hsv[:, :, 2] <= 68)
            & (hsv[:, :, 1] <= 95)
            & (np.abs(lab[:, :, 1] - 128.0) <= 18.0)
            & (np.abs(lab[:, :, 2] - 128.0) <= 18.0)
        )

    def _compare_aligned(
        self, crop_bgr: np.ndarray, ref: _ReferenceEntry, homography: np.ndarray
    ) -> float:
        ref_h, ref_w = ref.bgr.shape[:2]
        warped = cv2.warpPerspective(
            crop_bgr,
            homography,
            (ref_w, ref_h),
            flags=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=(0, 0, 0),
        )

        ones = np.full(crop_bgr.shape[:2], 255, dtype=np.uint8)
        warped_mask = cv2.warpPerspective(
            ones, homography, (ref_w, ref_h), flags=cv2.INTER_NEAREST
        )
        margin = max(4, int(round(min(ref_h, ref_w) * 0.05)))
        inner_mask = np.zeros((ref_h, ref_w), dtype=np.uint8)
        inner_mask[
            margin : max(margin + 1, ref_h - margin), margin : max(margin + 1, ref_w - margin)
        ] = 255
        valid_mask = cv2.bitwise_and(warped_mask, inner_mask)
        valid_pixels = int(np.count_nonzero(valid_mask))
        if valid_pixels < 100:
            return 0.0

        ref_lab = cv2.cvtColor(ref.bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
        warp_lab = cv2.cvtColor(warped, cv2.COLOR_BGR2LAB).astype(np.float32)

        valid_bool = valid_mask > 0
        ref_l_vals = ref_lab[:, :, 0][valid_bool]
        warp_l_vals = warp_lab[:, :, 0][valid_bool]
        warp_std = float(np.std(warp_l_vals))
        if warp_std > 1.0:
            scale = float(np.clip(float(np.std(ref_l_vals)) / warp_std, 0.5, 2.0))
            warp_lab[:, :, 0] = np.clip(
                (warp_lab[:, :, 0] - float(np.mean(warp_l_vals))) * scale
                + float(np.mean(ref_l_vals)),
                0.0,
                255.0,
            )

        # Dilate reference's own dark print/text so minor alignment jitter never false-triggers.
        ref_dark = ((ref_lab[:, :, 0] < 75.0).astype(np.uint8)) * 255
        ref_dark_dilated = cv2.dilate(
            ref_dark, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        )
        non_dark_ref = ref_dark_dilated == 0

        is_black = self._black_marker_pixel_mask(warped, warp_lab)
        is_darker_than_ref = (ref_lab[:, :, 0] - warp_lab[:, :, 0]) >= 25.0
        marker_raw = (
            (is_black & is_darker_than_ref & non_dark_ref & valid_bool).astype(np.uint8) * 255
        )

        min_blob_area = max(60, int(valid_pixels * 0.004))
        marker_area = self._filter_dense_blobs(marker_raw, min_blob_area)
        return marker_area / float(valid_pixels)

    def _inspect_local_black_marker(self, crop_bgr: np.ndarray) -> float:
        """Fallback inspection for dense black marker blobs when homography inliers are low."""
        h, w = crop_bgr.shape[:2]
        # Exclude outer 14% border so box-corner shadows inside the bbox are ignored.
        my = max(2, int(round(h * 0.14)))
        mx = max(2, int(round(w * 0.14)))
        roi = crop_bgr[my : max(my + 1, h - my), mx : max(mx + 1, w - mx)]
        roi_pixels = roi.shape[0] * roi.shape[1]
        if roi_pixels < 100:
            return 0.0

        # Strict jet-black permanent marker criteria + 7x7 opening to ignore normal dark packaging/text.
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB).astype(np.float32)
        black_raw = (
            (
                (hsv[:, :, 2] <= 66)
                & (hsv[:, :, 1] <= 90)
                & (np.abs(lab[:, :, 1] - 128.0) <= 16.0)
                & (np.abs(lab[:, :, 2] - 128.0) <= 16.0)
            ).astype(np.uint8)
            * 255
        )
        kernel_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        kernel_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
        cleaned = cv2.morphologyEx(black_raw, cv2.MORPH_OPEN, kernel_open)
        cleaned = cv2.morphologyEx(cleaned, cv2.MORPH_CLOSE, kernel_close)

        min_blob_area = max(80, int(roi_pixels * 0.005))
        num_labels, _, stats, _ = cv2.connectedComponentsWithStats(cleaned)
        total_area = 0
        for label_id in range(1, num_labels):
            area = int(stats[label_id, cv2.CC_STAT_AREA])
            if area >= min_blob_area:
                total_area += area
        return total_area / float(roi_pixels)

    def inspect(self, crop_bgr: np.ndarray, class_name: str) -> ContaminationResult:
        """Inspect a cropped product BGR image for black-marker contamination."""
        if crop_bgr is None or crop_bgr.size == 0 or crop_bgr.shape[0] < 16 or crop_bgr.shape[1] < 16:
            return ContaminationResult(
                is_contaminated=False,
                score=0.0,
                diff_ratio=0.0,
                marker_ratio=0.0,
                match_inliers=0,
                matched_ref='',
                reason='empty_crop',
                method='skipped',
            )

        if class_name == 'product_back':
            return ContaminationResult(
                is_contaminated=False,
                score=0.0,
                diff_ratio=0.0,
                marker_ratio=0.0,
                match_inliers=0,
                matched_ref='',
                reason='backside_skipped',
                method='skipped',
            )

        refs = self._refs.get(class_name)
        if not refs:
            return ContaminationResult(
                is_contaminated=False,
                score=0.0,
                diff_ratio=0.0,
                marker_ratio=0.0,
                match_inliers=0,
                matched_ref='',
                reason='no_reference',
                method='skipped',
            )

        crop_resized = self._resize_if_needed(crop_bgr)
        crop_kps, crop_desc = self._extract_features(crop_resized)

        best_ref: Optional[_ReferenceEntry] = None
        best_h: Optional[np.ndarray] = None
        best_inliers = 0
        if crop_desc is not None and len(crop_kps) >= 4:
            best_ref, best_h, best_inliers = self._match_best_reference(crop_kps, crop_desc, refs)

        local_ratio = self._inspect_local_black_marker(crop_resized)
        local_thresh = max(self.area_ratio_thresh, 0.015)

        if best_ref is not None and best_h is not None and best_inliers >= self.min_inliers:
            aligned_ratio = self._compare_aligned(crop_resized, best_ref, best_h)
            if aligned_ratio >= self.area_ratio_thresh:
                marker_ratio = aligned_ratio
                thresh = self.area_ratio_thresh
                method = 'feature_homography'
            elif best_inliers < max(self.min_inliers, 25) and local_ratio >= local_thresh:
                marker_ratio = local_ratio
                thresh = local_thresh
                method = 'feature_plus_local'
            else:
                marker_ratio = aligned_ratio
                thresh = self.area_ratio_thresh
                method = 'feature_homography'
            matched_ref = best_ref.name
        else:
            marker_ratio = local_ratio
            thresh = local_thresh
            method = 'local_fallback'
            matched_ref = best_ref.name if best_ref else ''

        score = round(min(1.0, marker_ratio / max(thresh * 2.0, 1e-6)), 4)
        is_contaminated = marker_ratio >= thresh
        reason = 'marker_contaminated' if is_contaminated else 'clean'

        return ContaminationResult(
            is_contaminated=is_contaminated,
            score=score,
            diff_ratio=0.0,
            marker_ratio=round(marker_ratio, 4),
            match_inliers=best_inliers,
            matched_ref=matched_ref,
            reason=reason,
            method=method,
        )
