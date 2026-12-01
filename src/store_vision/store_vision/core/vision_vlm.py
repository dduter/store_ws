import base64
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from datetime import date, datetime
import json
import os
from typing import Any, Optional

import cv2
import numpy as np


_SYSTEM_PROMPT = (
    'You are a retail store product quality inspector. '
    'Inspect the cropped product image and return ONLY a JSON object with keys: '
    '"expiration_raw" (string in YYYY.MM.DD format if a handwritten or printed '
    'expiration date is readable, otherwise ""), '
    '"is_contaminated" (boolean: true if there is ANY black marker pen ink, '
    'dark scribble/hatching—even with glossy light reflection over dark or colorful '
    'snack packaging—marker-crossed-out area, attached black/dark sticker or tape patch, '
    'or handwritten "오염" marking on the package or label; otherwise false), and '
    '"contamination_reason" (short string like "black_marker_stain" if contaminated, '
    'otherwise "").'
)


@dataclass(frozen=True)
class VlmInspectionResult:
    """Result of GPT-4o Vision inspection for a single product ROI."""

    expiration_raw: str
    is_contaminated: bool
    contamination_reason: str
    status: str
    disposal_reason: str
    raw_response: str = ''


def parse_expiration_date(raw: str) -> Optional[date]:
    """Parse YYYY.MM.DD or YY.MM.DD (also '-' or '/' with consistent separator)."""
    if not raw or not isinstance(raw, str):
        return None
    text = raw.strip()
    for sep in ('.', '-', '/'):
        if sep in text and all(other not in text for other in ('.', '-', '/') if other != sep):
            for fmt in (f'%Y{sep}%m{sep}%d', f'%y{sep}%m{sep}%d'):
                try:
                    return datetime.strptime(text, fmt).date()
                except ValueError:
                    continue
            return None
    return None


def is_expired(raw: str, today: Optional[date] = None) -> Optional[bool]:
    """Return True if expired, False if valid, None if unreadable."""
    exp_date = parse_expiration_date(raw)
    if exp_date is None:
        return None
    ref_date = today or date.today()
    return exp_date < ref_date


def crop_roi_bgr(
    frame_bgr: np.ndarray,
    bbox_px: list[int] | tuple[int, ...],
    pad_ratio: float = 0.05,
) -> np.ndarray:
    """Crop product ROI from a BGR frame with boundary clamping and optional padding."""
    if frame_bgr is None or frame_bgr.size == 0 or len(bbox_px) < 4:
        return np.empty((0, 0, 3), dtype=np.uint8)

    h, w = frame_bgr.shape[:2]
    x1, y1, x2, y2 = [int(v) for v in bbox_px[:4]]
    bw = max(0, x2 - x1)
    bh = max(0, y2 - y1)
    pad_x = int(round(bw * max(0.0, pad_ratio)))
    pad_y = int(round(bh * max(0.0, pad_ratio)))

    x1_c = max(0, x1 - pad_x)
    y1_c = max(0, y1 - pad_y)
    x2_c = min(w, x2 + pad_x)
    y2_c = min(h, y2 + pad_y)
    if x2_c <= x1_c or y2_c <= y1_c:
        return np.empty((0, 0, 3), dtype=np.uint8)
    return frame_bgr[y1_c:y2_c, x1_c:x2_c]


def resolve_vlm_status(
    is_backside: bool,
    expiration_raw: str,
    is_contaminated: bool,
    contamination_reason: str = '',
    vlm_error: str = '',
    today: Optional[date] = None,
) -> tuple[str, str]:
    """Resolve DetectedProduct status and disposal_reason from VLM + datetime check."""
    if is_backside:
        return 'NeedsReorientation', ''
    if vlm_error:
        return 'Unjudgeable', vlm_error
    if is_contaminated:
        return 'MarkerContaminated', contamination_reason or 'marker_contaminated'

    expired = is_expired(expiration_raw, today=today)
    if expired is True:
        return 'Expired', f'expired:{expiration_raw.strip()}'
    if expired is None:
        return 'Unreadable', 'unreadable_expiration'
    return 'Normal', ''


class VlmInspector:
    """Parallel GPT-4o Vision inspector for expiration date and black marker contamination."""

    def __init__(
        self,
        model: str = 'gpt-4o',
        api_key: Optional[str] = None,
        client: Any = None,
        timeout_sec: float = 15.0,
    ) -> None:
        self.model = model
        self.api_key = api_key
        self._client = client
        self.timeout_sec = timeout_sec

    def _get_client(self) -> Any:
        if self._client is not None:
            return self._client
        from openai import OpenAI

        key = self.api_key or os.environ.get('OPENAI_API_KEY')
        if not key:
            raise RuntimeError('OPENAI_API_KEY is not set')
        self._client = OpenAI(api_key=key)
        return self._client

    @staticmethod
    def _encode_bgr_to_data_url(crop_bgr: np.ndarray) -> str:
        ok, buf = cv2.imencode('.jpg', crop_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        if not ok:
            raise ValueError('Failed to encode ROI crop as JPEG')
        b64 = base64.b64encode(buf.tobytes()).decode('ascii')
        return f'data:image/jpeg;base64,{b64}'

    @staticmethod
    def _parse_vlm_json(content: str) -> dict[str, Any]:
        text = (content or '').strip()
        if text.startswith('```'):
            lines = text.splitlines()
            if lines and lines[0].startswith('```'):
                lines = lines[1:]
            if lines and lines[-1].strip() == '```':
                lines = lines[:-1]
            text = '\n'.join(lines).strip()
        data = json.loads(text)
        if not isinstance(data, dict):
            raise ValueError('VLM response JSON must be an object')
        return data

    def inspect_roi(
        self,
        crop_bgr: np.ndarray,
        product_name: str = '',
        today: Optional[date] = None,
    ) -> VlmInspectionResult:
        """Inspect a single cropped product ROI using GPT-4o Vision."""
        if crop_bgr is None or crop_bgr.size == 0:
            return VlmInspectionResult(
                expiration_raw='',
                is_contaminated=False,
                contamination_reason='',
                status='Unjudgeable',
                disposal_reason='empty_roi',
            )

        try:
            data_url = self._encode_bgr_to_data_url(crop_bgr)
            user_text = (
                f'Product: {product_name or "unknown"}. '
                'Read the printed or handwritten expiration date (YYYY.MM.DD, especially on white paper labels) '
                'and check for black marker pen contamination.'
            )
            client = self._get_client()
            resp = client.chat.completions.create(
                model=self.model,
                response_format={'type': 'json_object'},
                temperature=0.0,
                max_tokens=200,
                timeout=self.timeout_sec,
                messages=[
                    {'role': 'system', 'content': _SYSTEM_PROMPT},
                    {
                        'role': 'user',
                        'content': [
                            {'type': 'text', 'text': user_text},
                            {'type': 'image_url', 'image_url': {'url': data_url, 'detail': 'high'}},
                        ],
                    },
                ],
            )
            raw_content = resp.choices[0].message.content or '{}'
            parsed = self._parse_vlm_json(raw_content)

            expiration_raw = str(parsed.get('expiration_raw') or '').strip()
            is_contaminated = bool(parsed.get('is_contaminated', False))
            contamination_reason = str(parsed.get('contamination_reason') or '').strip()
            status, disposal_reason = resolve_vlm_status(
                is_backside=False,
                expiration_raw=expiration_raw,
                is_contaminated=is_contaminated,
                contamination_reason=contamination_reason,
                today=today,
            )
            return VlmInspectionResult(
                expiration_raw=expiration_raw,
                is_contaminated=is_contaminated,
                contamination_reason=contamination_reason,
                status=status,
                disposal_reason=disposal_reason,
                raw_response=raw_content,
            )
        except Exception as exc:
            return VlmInspectionResult(
                expiration_raw='',
                is_contaminated=False,
                contamination_reason='',
                status='Unjudgeable',
                disposal_reason=f'vlm_error:{type(exc).__name__}',
            )

    def inspect_batch_parallel(
        self,
        tasks: list[tuple[int, np.ndarray, str]],
        max_workers: int = 4,
        today: Optional[date] = None,
    ) -> dict[int, VlmInspectionResult]:
        """Run VLM inspection in parallel over (index, crop_bgr, product_name) tasks."""
        if not tasks:
            return {}

        workers = max(1, min(int(max_workers), len(tasks)))
        results: dict[int, VlmInspectionResult] = {}
        with ThreadPoolExecutor(max_workers=workers) as executor:
            future_map = {
                executor.submit(self.inspect_roi, crop_bgr, product_name, today): idx
                for idx, crop_bgr, product_name in tasks
            }
            for future, idx in future_map.items():
                try:
                    results[idx] = future.result()
                except Exception as exc:
                    results[idx] = VlmInspectionResult(
                        expiration_raw='',
                        is_contaminated=False,
                        contamination_reason='',
                        status='Unjudgeable',
                        disposal_reason=f'vlm_error:{type(exc).__name__}',
                    )
        return results
