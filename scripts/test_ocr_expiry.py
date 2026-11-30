#!/usr/bin/env python3
"""Standalone test script for A4-printed expiration date OCR inspection.

Pipeline:
1. Detect bright white paper (A4 label) candidate regions in a product/scene image.
2. Upscale and run OCR (RapidOCR on ONNXRuntime) across 0/90/180/270 deg rotations.
3. Extract YYYY.MM.DD / YY.MM.DD date candidates and evaluate expiration status.
"""

from __future__ import annotations

import argparse
from datetime import date
from pathlib import Path
import re
import sys
from typing import Any

import cv2
import numpy as np

_REPO_ROOT = Path(__file__).resolve().parents[1]
_VISION_SRC = _REPO_ROOT / 'src' / 'store_vision'
if str(_VISION_SRC) not in sys.path:
    sys.path.insert(0, str(_VISION_SRC))

from store_vision.core.vision_vlm import is_expired, parse_expiration_date  # noqa: E402


_DATE_PATTERN = re.compile(
    r'(?<!\d)(\d{2,4})\s*[.\-/]\s*(\d{1,2})\s*[.\-/]\s*(\d{1,2})(?!\d)'
)


def find_white_label_boxes(
    image_bgr: np.ndarray,
    max_candidates: int = 3,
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
    if crop_bgr.size == 0:
        return crop_bgr
    h, w = crop_bgr.shape[:2]
    if max(h, w) < 600 and scale > 1.0:
        return cv2.resize(crop_bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    return crop_bgr


def run_rapidocr_with_rotations(
    ocr_engine: Any,
    crop_bgr: np.ndarray,
    try_rotations: bool = True,
) -> tuple[list[str], list[str], int]:
    """Run RapidOCR, falling back to 90/180/270 deg rotations if no date is found."""
    rotations = [0, 90, 180, 270] if try_rotations else [0]
    rot_codes = {
        90: cv2.ROTATE_90_CLOCKWISE,
        180: cv2.ROTATE_180,
        270: cv2.ROTATE_90_COUNTERCLOCKWISE,
    }

    best_texts: list[str] = []
    for angle in rotations:
        img = crop_bgr if angle == 0 else cv2.rotate(crop_bgr, rot_codes[angle])
        result, _ = ocr_engine(img)
        texts = [str(row[1]).strip() for row in (result or []) if len(row) >= 2 and str(row[1]).strip()]
        if angle == 0:
            best_texts = texts
        dates = extract_date_candidates(texts)
        if dates:
            return texts, dates, angle

    return best_texts, [], 0


def inspect_image(
    image_path: Path,
    ocr_engine: Any,
    today: date,
    save_debug_dir: Path | None = None,
) -> dict[str, Any]:
    """Inspect a single image for white-label expiration dates."""
    img = cv2.imread(str(image_path))
    if img is None:
        return {'file': str(image_path), 'error': 'failed_to_read_image'}

    boxes = find_white_label_boxes(img)
    regions: list[tuple[str, tuple[int, int, int, int], np.ndarray]] = []
    for idx, (x1, y1, x2, y2) in enumerate(boxes):
        regions.append((f'white_label_{idx}', (x1, y1, x2, y2), img[y1:y2, x1:x2]))
    h, w = img.shape[:2]
    regions.append(('full_image', (0, 0, w, h), img))

    if save_debug_dir is not None:
        save_debug_dir.mkdir(parents=True, exist_ok=True)
        vis = img.copy()
        for idx, (x1, y1, x2, y2) in enumerate(boxes):
            cv2.rectangle(vis, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(vis, f'label_{idx}', (x1, max(15, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            cv2.imwrite(str(save_debug_dir / f'{image_path.stem}_crop_{idx}.jpg'), img[y1:y2, x1:x2])
        cv2.imwrite(str(save_debug_dir / f'{image_path.stem}_boxes.jpg'), vis)

    for region_name, box, crop in regions:
        prepared = preprocess_for_ocr(crop)
        texts, dates, angle = run_rapidocr_with_rotations(ocr_engine, prepared)
        if dates:
            chosen = dates[0]
            expired = is_expired(chosen, today=today)
            status = 'Expired' if expired else 'Normal'
            return {
                'file': image_path.name,
                'region': region_name,
                'box': box,
                'angle': angle,
                'ocr_texts': texts,
                'dates': dates,
                'expiration_raw': chosen,
                'status': status,
            }

    return {
        'file': image_path.name,
        'region': 'none',
        'ocr_texts': [],
        'dates': [],
        'expiration_raw': '',
        'status': 'Unreadable',
    }


def main() -> int:
    parser = argparse.ArgumentParser(description='Test OCR expiration date detection on A4-printed labels.')
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument('--image', type=Path, help='Path to a single image file.')
    group.add_argument('--dir', type=Path, help='Directory of images (.jpg/.jpeg/.png).')
    parser.add_argument('--save-debug', type=Path, default=None, help='Optional directory to save label crops.')
    args = parser.parse_args()

    try:
        from rapidocr_onnxruntime import RapidOCR
    except ImportError:
        print(
            'rapidocr_onnxruntime is not installed.\n'
            'Install it with: pip install rapidocr-onnxruntime',
            file=sys.stderr,
        )
        return 1

    ocr_engine = RapidOCR()
    today = date.today()

    if args.image is not None:
        paths = [args.image]
    else:
        exts = {'.jpg', '.jpeg', '.png', '.bmp'}
        paths = sorted(p for p in args.dir.iterdir() if p.is_file() and p.suffix.lower() in exts)

    if not paths:
        print('No images found.', file=sys.stderr)
        return 1

    for path in paths:
        res = inspect_image(path, ocr_engine=ocr_engine, today=today, save_debug_dir=args.save_debug)
        print(res)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
