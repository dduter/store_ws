"""A4 white-label detection, RapidOCR date extraction, and VLM composite helpers."""

from __future__ import annotations

import re
from typing import Any

import cv2
import numpy as np

from store_vision.core.vision_vlm import parse_expiration_date

_DATE_PATTERN = re.compile(
    r'(?<!\d)(\d{2,4})\s*[.\-/]\s*(\d{1,2})\s*[.\-/]\s*(\d{1,2})(?!\d)'
)


def find_white_label_boxes(
    image_bgr: np.ndarray,
    max_candidates: int = 2,
    sat_max: int = 65,
    val_min: int = 155,
) -> list[tuple[int, int, int, int]]:
    """Find bright, low-saturation rectangular regions likely to be white A4 labels."""
    if image_bgr is None or image_bgr.size == 0:
        return []

    h, w = image_bgr.shape[:2]
    img_area = float(h * w)

    hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 0, val_min), (180, sat_max, 255))

    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    scored: list[tuple[float, tuple[int, int, int, int]]] = []

    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < img_area * 0.003 or area > img_area * 0.75:
            continue
        x, y, bw, bh = cv2.boundingRect(cnt)
        if bw < 20 or bh < 12:
            continue
        aspect = max(bw / float(bh), bh / float(bw))
        if aspect > 10.0:
            continue

        pad_x = max(4, int(bw * 0.06))
        pad_y = max(4, int(bh * 0.06))
        x1 = max(0, x - pad_x)
        y1 = max(0, y - pad_y)
        x2 = min(w, x + bw + pad_x)
        y2 = min(h, y + bh + pad_y)
        scored.append((area, (x1, y1, x2, y2)))

    scored.sort(key=lambda item: item[0], reverse=True)
    return [box for _, box in scored[:max_candidates]]


def extract_date_candidates(texts: list[str]) -> list[str]:
    """Normalize OCR text lines and return parseable date strings."""
    candidates: list[str] = []
    for text in texts:
        for match in _DATE_PATTERN.finditer(text):
            year, month, day = match.groups()
            normalized = f'{year}.{int(month):02d}.{int(day):02d}'
            if parse_expiration_date(normalized) is not None:
                candidates.append(normalized)
    return candidates


def preprocess_for_ocr(crop_bgr: np.ndarray, scale: float = 2.0) -> np.ndarray:
    """Upscale small label crops for sharper OCR recognition."""
    if crop_bgr is None or crop_bgr.size == 0:
        return np.empty((0, 0, 3), dtype=np.uint8)
    h, w = crop_bgr.shape[:2]
    if max(h, w) < 600 and scale > 1.0:
        return cv2.resize(crop_bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    return crop_bgr


def build_vlm_composite(roi_bgr: np.ndarray, label_boxes: list[list[int] | tuple[int, int, int, int]]) -> np.ndarray:
    """Stack zoomed white-label crop below product ROI so VLM sees both contamination and sharp date text."""
    if not label_boxes or roi_bgr is None or roi_bgr.size == 0:
        return roi_bgr

    lx1, ly1, lx2, ly2 = [int(v) for v in label_boxes[0][:4]]
    label_crop = roi_bgr[ly1:ly2, lx1:lx2]
    if label_crop.size == 0:
        return roi_bgr

    roi_h, roi_w = roi_bgr.shape[:2]
    target_w = max(roi_w, 320)
    scale = min(target_w / float(max(1, label_crop.shape[1])), 3.0)
    zoom_h = max(40, int(round(label_crop.shape[0] * scale)))
    zoom_w = max(80, int(round(label_crop.shape[1] * scale)))
    zoomed = cv2.resize(label_crop, (zoom_w, zoom_h), interpolation=cv2.INTER_CUBIC)

    canvas_w = max(roi_w, zoom_w)
    pad_top = np.full((roi_h, canvas_w, 3), 24, dtype=np.uint8)
    pad_top[:roi_h, :roi_w] = roi_bgr
    pad_bot = np.full((zoom_h + 12, canvas_w, 3), 24, dtype=np.uint8)
    pad_bot[8:8 + zoom_h, :zoom_w] = zoomed
    return np.vstack([pad_top, pad_bot])


class ExpirationOcrReader:
    """Lazy-loading RapidOCR reader for A4-printed expiration labels."""

    def __init__(self, engine: Any = None) -> None:
        self._engine = engine
        self._unavailable = False

    def _get_engine(self) -> Any:
        if self._engine is not None or self._unavailable:
            return self._engine
        try:
            from rapidocr_onnxruntime import RapidOCR
        except ImportError:
            self._unavailable = True
            return None
        self._engine = RapidOCR()
        return self._engine

    def read_roi(self, roi_bgr: np.ndarray) -> dict[str, Any]:
        """Detect white-label candidates inside a product ROI and extract expiration dates.

        RapidOCR enables use_cls=True (handles 0/180 deg), so checking 0 and 90 deg
        covers all 4 orientations while keeping inference fast.
        """
        if roi_bgr is None or roi_bgr.size == 0:
            return {'dates': [], 'ocr_texts': [], 'label_boxes': [], 'angle': 0, 'region': 'none'}

        label_boxes = find_white_label_boxes(roi_bgr, max_candidates=2)
        engine = self._get_engine()
        if engine is None:
            return {
                'dates': [],
                'ocr_texts': [],
                'label_boxes': [list(b) for b in label_boxes],
                'angle': 0,
                'region': 'unavailable',
            }

        regions: list[tuple[str, np.ndarray, tuple[int, ...]]] = [
            (f'white_label_{i}', roi_bgr[y1:y2, x1:x2], (0, 90))
            for i, (x1, y1, x2, y2) in enumerate(label_boxes)
        ]
        if not regions:
            regions.append(('full_roi', roi_bgr, (0,)))

        fallback_texts: list[str] = []
        for region_name, crop, angles in regions:
            prepared = preprocess_for_ocr(crop)
            for angle in angles:
                img = prepared if angle == 0 else cv2.rotate(prepared, cv2.ROTATE_90_CLOCKWISE)
                result, _ = engine(img)
                texts = [str(row[1]).strip() for row in (result or []) if len(row) >= 2 and str(row[1]).strip()]
                if not fallback_texts and texts:
                    fallback_texts = texts
                dates = extract_date_candidates(texts)
                if dates:
                    return {
                        'dates': dates,
                        'ocr_texts': texts,
                        'label_boxes': [list(b) for b in label_boxes],
                        'angle': angle,
                        'region': region_name,
                    }

        return {
            'dates': [],
            'ocr_texts': fallback_texts,
            'label_boxes': [list(b) for b in label_boxes],
            'angle': 0,
            'region': 'none',
        }
