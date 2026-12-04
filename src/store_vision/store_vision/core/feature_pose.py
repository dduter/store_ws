"""Feature-matching + RANSAC similarity transform estimator for upright/rotated product pose."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

from store_vision.core.coordinate_math import normalize_rz_360_deg


@dataclass(frozen=True)
class FeaturePoseResult:
    """Result of estimating in-plane rotation and uprightness against reference images."""

    matched: bool
    rotation_deg: float
    is_upright: bool
    inliers: int
    scale: float
    matched_ref: str
    center_uv_roi: Optional[tuple[float, float]] = None


@dataclass
class _PoseReferenceEntry:
    name: str
    size_wh: tuple[int, int]
    keypoints: tuple[cv2.KeyPoint, ...]
    descriptors: np.ndarray


class FeaturePoseEstimator:
    """Estimate 360-degree in-plane rotation from upright front reference images."""

    _IMAGE_EXTS = {'.jpg', '.jpeg', '.png', '.bmp', '.webp'}
    _CLASS_ALIASES = {
        'pepero': 'pepero_almond_front',
        'pepero_front': 'pepero_almond_front',
        'pepero_almond': 'pepero_almond_front',
        'pepero_almond_front': 'pepero_almond_front',
        'almond_pepero_front': 'pepero_almond_front',
        'postick': 'postick_front',
        'postick_front': 'postick_front',
        'drink': 'drink_front',
        'drink_front': 'drink_front',
        'drink_lying': 'drink_front',
        'drink_standing': 'drink_front',
    }

    def __init__(
        self,
        ref_dir: str | Path,
        min_inliers: int = 12,
        ratio_test: float = 0.75,
        max_side: int = 480,
        min_scale: float = 0.35,
        max_scale: float = 2.8,
        upright_tol_deg: float = 15.0,
        ransac_reproj_thresh: float = 4.0,
        use_clahe: bool = True,
    ) -> None:
        self.ref_dir = Path(ref_dir)
        self.min_inliers = int(min_inliers)
        self.ratio_test = float(ratio_test)
        self.max_side = int(max_side)
        self.min_scale = float(min_scale)
        self.max_scale = float(max_scale)
        self.upright_tol_deg = float(upright_tol_deg)
        self.ransac_reproj_thresh = float(ransac_reproj_thresh)
        self.use_clahe = bool(use_clahe)
        self._clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)) if self.use_clahe else None

        if hasattr(cv2, 'SIFT_create'):
            self._extractor = cv2.SIFT_create(nfeatures=800)
            self._matcher = cv2.BFMatcher(cv2.NORM_L2)
        elif hasattr(cv2, 'AKAZE_create'):
            self._extractor = cv2.AKAZE_create()
            self._matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        else:
            self._extractor = cv2.ORB_create(nfeatures=1000)
            self._matcher = cv2.BFMatcher(cv2.NORM_HAMMING)

        self._refs: dict[str, list[_PoseReferenceEntry]] = {}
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

    @property
    def loaded_classes(self) -> list[str]:
        return sorted(self._refs.keys())

    def _resize_with_scale(self, img: np.ndarray) -> tuple[np.ndarray, float]:
        h, w = img.shape[:2]
        longest = max(h, w)
        if longest <= self.max_side or longest == 0:
            return img, 1.0
        scale = self.max_side / float(longest)
        resized = cv2.resize(
            img,
            (max(1, int(round(w * scale))), max(1, int(round(h * scale)))),
            interpolation=cv2.INTER_AREA,
        )
        return resized, scale

    def _extract_features(
        self, img: np.ndarray, mask: Optional[np.ndarray] = None
    ) -> tuple[tuple[cv2.KeyPoint, ...], Optional[np.ndarray]]:
        if img.ndim == 2:
            gray = img
        elif img.shape[2] == 4:
            gray = cv2.cvtColor(img, cv2.COLOR_BGRA2GRAY)
        else:
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if self._clahe is not None:
            gray = self._clahe.apply(gray)
        kps, desc = self._extractor.detectAndCompute(gray, mask)
        return tuple(kps or ()), desc

    def _add_reference(self, class_name: str, img_path: Path) -> None:
        raw = cv2.imread(str(img_path), cv2.IMREAD_UNCHANGED)
        if raw is None or raw.size == 0:
            return
        img, _ = self._resize_with_scale(raw)
        mask = None
        if img.ndim == 3 and img.shape[2] == 4:
            alpha = img[:, :, 3]
            if np.any(alpha > 0):
                mask = (alpha > 0).astype(np.uint8) * 255
        kps, desc = self._extract_features(img, mask=mask)
        if desc is None or len(kps) < 4:
            return
        h, w = img.shape[:2]
        self._refs.setdefault(class_name, []).append(
            _PoseReferenceEntry(
                name=f'{class_name}/{img_path.name}',
                size_wh=(w, h),
                keypoints=kps,
                descriptors=desc,
            )
        )

    def _resolve_references(self, class_name: str) -> list[_PoseReferenceEntry]:
        cls = str(class_name or '').strip()
        if not cls:
            return []
        low = cls.lower()
        candidates = [
            cls,
            low,
            self._CLASS_ALIASES.get(low, ''),
            f'{cls}_front',
            f'{low}_front',
        ]
        if 'back' in low:
            if low in self._refs:
                return self._refs[low]
            merged: list[_PoseReferenceEntry] = []
            for back_key in ('product_back', 'postick_back', 'pepero_almond_back', 'drink_back'):
                merged.extend(self._refs.get(back_key, ()))
            if merged:
                return merged
        for key in candidates:
            if key and key in self._refs:
                return self._refs[key]
        return []

    def estimate_from_crop(self, roi_bgr: np.ndarray, class_name: str) -> FeaturePoseResult:
        """Estimate 360-degree in-plane rotation of a cropped product ROI."""
        empty = FeaturePoseResult(
            matched=False,
            rotation_deg=0.0,
            is_upright=False,
            inliers=0,
            scale=0.0,
            matched_ref='',
            center_uv_roi=None,
        )
        if roi_bgr is None or roi_bgr.size == 0 or roi_bgr.ndim < 2:
            return empty
        if min(roi_bgr.shape[:2]) < 20:
            return empty

        refs = self._resolve_references(class_name)
        if not refs:
            return empty

        roi_resized, roi_scale = self._resize_with_scale(roi_bgr)
        roi_kps, roi_desc = self._extract_features(roi_resized)
        if roi_desc is None or len(roi_kps) < 4:
            return empty

        best_result: Optional[FeaturePoseResult] = None
        best_inliers = 0

        for ref in refs:
            if roi_desc.dtype != ref.descriptors.dtype:
                continue
            if roi_desc.shape[1] != ref.descriptors.shape[1]:
                continue
            raw_matches = self._matcher.knnMatch(ref.descriptors, roi_desc, k=2)
            good = []
            for pair in raw_matches:
                if len(pair) < 2:
                    continue
                m, n = pair
                if m.distance < self.ratio_test * n.distance:
                    good.append(m)
            if len(good) < max(4, self.min_inliers):
                continue

            src_pts = np.float32([ref.keypoints[m.queryIdx].pt for m in good]).reshape(-1, 1, 2)
            dst_pts = np.float32([roi_kps[m.trainIdx].pt for m in good]).reshape(-1, 1, 2)
            affine, inlier_mask = cv2.estimateAffinePartial2D(
                src_pts,
                dst_pts,
                method=cv2.RANSAC,
                ransacReprojThreshold=self.ransac_reproj_thresh,
                maxIters=2000,
                confidence=0.99,
            )
            if affine is None or inlier_mask is None or not np.isfinite(affine).all():
                continue

            inliers = int(np.count_nonzero(inlier_mask))
            if inliers < self.min_inliers:
                continue

            scale_est = float(np.hypot(affine[0, 0], affine[1, 0]))
            if not (self.min_scale <= scale_est <= self.max_scale):
                continue

            rot_deg = normalize_rz_360_deg(float(np.rad2deg(np.arctan2(affine[1, 0], affine[0, 0]))))
            if rot_deg == -180.0:
                rot_deg = 180.0

            ref_w, ref_h = ref.size_wh
            center_ref = np.array([ref_w / 2.0, ref_h / 2.0, 1.0], dtype=np.float64)
            center_roi_resized = affine @ center_ref
            if np.isfinite(center_roi_resized).all() and roi_scale > 0:
                center_uv = (
                    float(center_roi_resized[0] / roi_scale),
                    float(center_roi_resized[1] / roi_scale),
                )
            else:
                center_uv = None

            if inliers > best_inliers:
                best_inliers = inliers
                best_result = FeaturePoseResult(
                    matched=True,
                    rotation_deg=round(rot_deg, 2),
                    is_upright=abs(rot_deg) <= self.upright_tol_deg,
                    inliers=inliers,
                    scale=round(scale_est / max(roi_scale, 1e-6), 3),
                    matched_ref=ref.name,
                    center_uv_roi=center_uv,
                )

        return best_result if best_result is not None else empty

    def estimate_front_or_back(self, roi_bgr: np.ndarray, class_name: str) -> tuple[str, FeaturePoseResult]:
        """Verify *_front YOLO detections against *_back SIFT references when available."""
        front_res = self.estimate_from_crop(roi_bgr, class_name)
        low = str(class_name or '').strip().lower()
        canonical = self._CLASS_ALIASES.get(low, low)
        if 'front' in canonical:
            back_key = canonical.replace('_front', '_back')
            if back_key in self._refs:
                back_res = self.estimate_from_crop(roi_bgr, back_key)
                if back_res.matched and back_res.inliers >= max(12, int(front_res.inliers * 1.5)):
                    return ('product_back', back_res)
        return (class_name, front_res)
