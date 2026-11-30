#!/usr/bin/env python3
"""Mobile-friendly FastAPI server for hybrid YOLO + OCR(A4 label) + VLM contamination testing."""

from __future__ import annotations

import argparse
import base64
from datetime import date
import os
from pathlib import Path
import subprocess
import sys
import time
from typing import Any

import cv2
from fastapi import FastAPI, File, Form, UploadFile
from fastapi.responses import HTMLResponse, JSONResponse
import numpy as np
from PIL import Image as PilImage
from PIL import ImageDraw, ImageFont
import torch
from ultralytics import YOLO
import uvicorn

_REPO_ROOT = Path('/home/ms-04/store_ws')
_STORE_VISION_ROOT = _REPO_ROOT / 'src' / 'store_vision'
_SCRIPTS_DIR = _REPO_ROOT / 'scripts'
for p in (str(_STORE_VISION_ROOT), str(_SCRIPTS_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from store_vision.core.catalog_utils import infer_drink_posture  # noqa: E402
from store_vision.core.contamination_detector import ContaminationDetector  # noqa: E402
from store_vision.core.expiration_ocr import ExpirationOcrReader, build_vlm_composite  # noqa: E402
from store_vision.core.vision_vlm import (  # noqa: E402
    VlmInspector,
    crop_roi_bgr,
    resolve_vlm_status,
)

_PRIMARY_WEIGHTS = _REPO_ROOT / 'config' / 'weights' / 'products_yolov8n.pt'
_FALLBACK_WEIGHTS = Path('/home/ms-04/datasets/best.pt')
_WEIGHTS_PATH = _PRIMARY_WEIGHTS if _PRIMARY_WEIGHTS.exists() else _FALLBACK_WEIGHTS
_CERT_DIR = _REPO_ROOT / '.certs'

_CLASS_DISPLAY_KO = {
    'drink_front': '토마토주스',
    'pepero_almond_front': '빼빼로',
    'postick_front': '포스틱',
    'product_back': '뒷면',
    'vest': '조끼',
}

_STATUS_DISPLAY_KO = {
    'Normal': '정상',
    'Expired': '만료',
    'MarkerContaminated': '오염',
    'Unreadable': '판독불가',
    'Unjudgeable': '판정불가',
    'NeedsReorientation': '뒷면',
}

_FONT_CANDIDATES = (
    '/usr/share/fonts/truetype/nanum/NanumBarunGothicBold.ttf',
    '/usr/share/fonts/truetype/nanum/NanumSquareB.ttf',
    '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',
)


def _load_dotenv_if_needed() -> None:
    """Load key=value pairs from .env if OPENAI_API_KEY is unset."""
    if os.environ.get('OPENAI_API_KEY'):
        return
    env_path = _REPO_ROOT / '.env'
    if not env_path.exists():
        return
    for raw_line in env_path.read_text(encoding='utf-8').splitlines():
        line = raw_line.strip()
        if not line or line.startswith('#') or '=' not in line:
            continue
        k, v = line.split('=', 1)
        os.environ.setdefault(k.strip(), v.strip().strip('"').strip("'"))


def _load_korean_font(size: int = 18) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for path in _FONT_CANDIDATES:
        if Path(path).exists():
            try:
                return ImageFont.truetype(path, size=size)
            except OSError:
                continue
    return ImageFont.load_default()


_load_dotenv_if_needed()

app = FastAPI(title='StoreBot Mobile OCR + VLM Tester')
_yolo_model: YOLO | None = None
_ocr_reader = ExpirationOcrReader()
_contam_detector = ContaminationDetector(ref_dir=_REPO_ROOT / 'config' / 'ref_images')
_vlm_inspector = VlmInspector(model='gpt-4o')


def _get_yolo() -> YOLO:
    global _yolo_model
    if _yolo_model is None:
        _yolo_model = YOLO(str(_WEIGHTS_PATH))
    return _yolo_model


def _draw_results(img: np.ndarray, detections: list[dict[str, Any]], stage: int = 2) -> np.ndarray:
    """Draw product bounding boxes with clamped labels (stage 1: class+front/back, stage 2: inspection only)."""
    canvas = img.copy()
    h, w = canvas.shape[:2]
    long_side = max(h, w)
    box_thickness = max(3, int(round(long_side / 210.0)))
    font_size = max(20, int(round(long_side / 46.0)))
    pad_x = max(5, int(round(font_size * 0.25)))
    pad_y = max(3, int(round(font_size * 0.18)))

    labels_to_draw: list[tuple[int, int, str, tuple[int, int, int]]] = []

    for det in detections:
        x1, y1, x2, y2 = [int(round(v)) for v in det['bbox_xyxy']]
        status = det.get('final_status', '')
        exp_raw = det.get('expiration_raw', '')
        is_contam = bool(det.get('is_contaminated', False)) or status == 'MarkerContaminated'

        if det['class_name'] == 'product_back' or status == 'NeedsReorientation':
            color = (22, 115, 249)   # orange
        elif is_contam:
            color = (68, 68, 239)    # red
        elif status == 'Expired':
            color = (246, 130, 59)   # blue
        else:
            color = (94, 197, 34)    # green

        cv2.rectangle(canvas, (x1, y1), (x2, y2), color, box_thickness)

        disp_name = _CLASS_DISPLAY_KO.get(det['class_name'], det['class_name'])
        st_ko = _STATUS_DISPLAY_KO.get(status, status)
        if stage <= 1:
            tag = '뒷면' if det['class_name'] == 'product_back' else '앞면'
            label = f"{disp_name} [{tag}] {det['conf'] * 100:.0f}%"
        else:
            if det['class_name'] == 'product_back':
                label = '뒷면'
            elif is_contam:
                label = '오염'
            elif status in ('Normal', 'Expired') and exp_raw:
                label = f'{st_ko} {exp_raw}'
            else:
                label = st_ko or '판독불가'
        labels_to_draw.append((x1, y1, label, color))

    if not labels_to_draw:
        return canvas

    pil_img = PilImage.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
    draw = ImageDraw.Draw(pil_img)
    font = _load_korean_font(font_size)
    for x1, y1, label, bgr in labels_to_draw:
        rgb = (bgr[2], bgr[1], bgr[0])
        bbox = draw.textbbox((0, 0), label, font=font)
        tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
        box_w = tw + pad_x * 2
        box_h = th + pad_y * 2
        x_left = max(0, min(x1, w - box_w))
        y_top = y1 - box_h if y1 >= box_h else min(y1 + box_thickness, max(0, h - box_h))
        draw.rectangle([x_left, y_top, min(w, x_left + box_w), min(h, y_top + box_h)], fill=rgb)
        draw.text((x_left + pad_x, y_top + pad_y), label, font=font, fill=(15, 23, 42))
    return cv2.cvtColor(np.array(pil_img), cv2.COLOR_RGB2BGR)


@app.post('/predict')
def predict(
    file: UploadFile = File(...),
    conf: float = Form(0.40),
    stage: int = Form(2),
) -> JSONResponse:
    raw = file.file.read()
    img = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        return JSONResponse({'error': 'Invalid image file'}, status_code=400)

    ih, iw = img.shape[:2]
    if max(ih, iw) > 1600:
        scale = 1600.0 / float(max(ih, iw))
        img = cv2.resize(img, (int(round(iw * scale)), int(round(ih * scale))), interpolation=cv2.INTER_AREA)

    t0 = time.perf_counter()
    results = _get_yolo().predict(source=img, conf=conf, verbose=False)
    yolo_ms = round((time.perf_counter() - t0) * 1000.0, 1)

    detections: list[dict[str, Any]] = []
    h, w = img.shape[:2]
    for box in results[0].boxes:
        cls_id = int(box.cls[0])
        cls_name = str(_get_yolo().names[cls_id])
        if cls_name == 'vest':
            continue
        x1, y1, x2, y2 = [float(v) for v in box.xyxy[0].tolist()]
        roi_pad = crop_roi_bgr(img, [x1, y1, x2, y2], pad_ratio=0.05)
        bw = max(0, int(x2) - int(x1))
        bh = max(0, int(y2) - int(y1))
        ox1 = max(0, int(x1) - int(round(bw * 0.05)))
        oy1 = max(0, int(y1) - int(round(bh * 0.05)))

        posture = (
            infer_drink_posture([x1, y1, x2, y2], 500.0, 500.0, 500.0, view_zone='shelf_front')
            if cls_name == 'drink_front'
            else None
        )
        detections.append(
            {
                'class_name': cls_name,
                'display_name': _CLASS_DISPLAY_KO.get(cls_name, cls_name),
                'conf': round(float(box.conf[0]), 4),
                'bbox_xyxy': [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)],
                'roi_offset': [ox1, oy1],
                'posture_ko': posture[1] if isinstance(posture, (list, tuple)) and len(posture) > 1 else '',
                'is_contaminated': False,
                'ocr_dates': [],
                'ocr_texts': [],
                'ocr_label_boxes': [],
                'ocr_angle': 0,
                'ocr_region': 'none',
                'vlm_status': '',
                'vlm_expiration_raw': '',
                'vlm_called': False,
                'vlm_trigger': 'skip',
                'local_contam_score': 0.0,
                'expiration_raw': '',
                'final_status': 'NeedsReorientation' if cls_name == 'product_back' else '',
                'date_source': '',
            }
        )

    # Stage 1: Front/back detection only
    if int(stage) <= 1:
        annotated = _draw_results(img, detections, stage=1)
        ok, buf = cv2.imencode('.jpg', annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
        image_b64 = base64.b64encode(buf.tobytes()).decode('ascii') if ok else ''
        return JSONResponse(
            {
                'stage': 1,
                'yolo_ms': yolo_ms,
                'ocr_ms': 0.0,
                'vlm_ms': 0.0,
                'detections': detections,
                'image_b64': image_b64,
            }
        )

    # Stage 2: Contamination first -> OCR -> Conditional VLM
    t_ocr = time.perf_counter()
    vlm_tasks: list[tuple[int, np.ndarray, str]] = []
    today = date.today()

    for idx, det in enumerate(detections):
        if det['class_name'] == 'product_back':
            continue
        roi = crop_roi_bgr(img, det['bbox_xyxy'], pad_ratio=0.05)

        contam_res = _contam_detector.inspect(roi, det['class_name'])
        det['local_contam_score'] = round(float(contam_res.score), 4)
        local_suspect = bool(contam_res.is_contaminated or contam_res.score >= 0.004)
        det['is_contaminated'] = bool(contam_res.is_contaminated)

        if local_suspect:
            det['vlm_called'] = True
            det['vlm_trigger'] = 'contam_suspect'
            vlm_tasks.append((idx, roi, det['class_name']))
            continue

        ocr_res = _ocr_reader.read_roi(roi)
        det['ocr_dates'] = ocr_res['dates']
        det['ocr_texts'] = ocr_res['ocr_texts']
        det['ocr_label_boxes'] = ocr_res['label_boxes']
        det['ocr_angle'] = ocr_res['angle']
        det['ocr_region'] = ocr_res['region']

        if not det['ocr_dates']:
            det['vlm_called'] = True
            det['vlm_trigger'] = 'ocr_missed'
            vlm_img = build_vlm_composite(roi, det['ocr_label_boxes'])
            vlm_tasks.append((idx, vlm_img, det['class_name']))
    ocr_ms = round((time.perf_counter() - t_ocr) * 1000.0, 1)

    # 2. Run VLM only for triggered ROIs
    t_vlm = time.perf_counter()
    vlm_results = (
        _vlm_inspector.inspect_batch_parallel(vlm_tasks, max_workers=4, today=today)
        if vlm_tasks
        else {}
    )
    vlm_ms = round((time.perf_counter() - t_vlm) * 1000.0, 1)

    # 3. Merge YOLO + OCR + VLM
    for idx, det in enumerate(detections):
        if det['class_name'] == 'product_back':
            continue

        vres = vlm_results.get(idx)
        vlm_err = vres.disposal_reason if (vres and vres.status == 'Unjudgeable') else ''
        if vres:
            det['vlm_status'] = vres.status
            det['vlm_expiration_raw'] = vres.expiration_raw
            det['is_contaminated'] = bool(vres.is_contaminated)

        ocr_date = det['ocr_dates'][0] if det['ocr_dates'] else ''
        vlm_date = vres.expiration_raw if vres else ''
        chosen_date = ocr_date or vlm_date
        det['expiration_raw'] = chosen_date
        det['date_source'] = 'OCR' if ocr_date else ('VLM' if vlm_date else 'none')

        status, _ = resolve_vlm_status(
            is_backside=False,
            expiration_raw=chosen_date,
            is_contaminated=det['is_contaminated'],
            vlm_error='' if chosen_date else vlm_err,
            today=today,
        )
        det['final_status'] = status

    annotated = _draw_results(img, detections, stage=2)
    ok, buf = cv2.imencode('.jpg', annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
    image_b64 = base64.b64encode(buf.tobytes()).decode('ascii') if ok else ''

    return JSONResponse(
        {
            'yolo_ms': yolo_ms,
            'ocr_ms': ocr_ms,
            'vlm_ms': vlm_ms,
            'detections': detections,
            'image_b64': image_b64,
        }
    )


@app.get('/health')
def health() -> JSONResponse:
    model = _get_yolo()
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    return JSONResponse(
        {
            'device': device,
            'classes': {int(k): str(v) for k, v in model.names.items()},
        }
    )


_HTML_PAGE = """<!DOCTYPE html>
<html lang="ko">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no" />
  <title>StoreBot 상품 검수 테스터</title>
  <style>
    * { box-sizing: border-box; }
    body {
      margin: 0; padding: 14px;
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
      background: #0f172a; color: #f8fafc;
    }
    .container { max-width: 640px; margin: 0 auto; }
    h1 { font-size: 1.25rem; margin: 0 0 6px; }
    .sub { font-size: 0.82rem; color: #94a3b8; margin-bottom: 12px; display: flex; gap: 6px; flex-wrap: wrap; }
    .card {
      background: #1e293b; border-radius: 14px; padding: 12px;
      margin-bottom: 12px; border: 1px solid #334155;
    }
    .mode-row {
      display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin-bottom: 10px;
    }
    .btn {
      display: flex; align-items: center; justify-content: center; gap: 6px;
      padding: 12px 10px; border-radius: 12px; font-weight: 700; font-size: 0.95rem;
      border: none; cursor: pointer; text-align: center;
    }
    .btn:disabled { opacity: 0.45; cursor: not-allowed; }
    .btn-cam { background: #2563eb; color: #fff; }
    .btn-gal { background: #334155; color: #f8fafc; }
    .btn-stage2 { background: #0ea5e9; color: #0f172a; width: 100%; }
    input[type="file"] { display: none; }
    .slider-wrap { margin-top: 8px; display: flex; align-items: center; gap: 10px; }
    input[type="range"] { flex: 1; }
    .badge {
      display: inline-block; padding: 3px 8px; border-radius: 999px;
      font-size: 0.76rem; font-weight: 600; background: #0f172a; color: #38bdf8;
      border: 1px solid #1e40af;
    }
    #status { margin-top: 8px; font-size: 0.86rem; color: #cbd5e1; }
    #preview {
      width: 100%; border-radius: 10px; display: none; margin-top: 10px;
      border: 1px solid #475569;
    }
    .det-item {
      display: flex; justify-content: space-between; align-items: center;
      padding: 8px 10px; border-radius: 8px; background: #0f172a; margin-top: 6px;
      font-size: 0.90rem; gap: 8px;
    }
    .det-name { font-weight: 700; color: #4ade80; }
    .det-conf { font-weight: 600; color: #facc15; white-space: nowrap; }
    details summary { cursor: pointer; color: #94a3b8; font-size: 0.82rem; }
    .class-list {
      display: flex; flex-wrap: wrap; gap: 6px; margin-top: 8px;
      font-size: 0.76rem; color: #cbd5e1;
    }
    .class-chip {
      background: #0f172a; padding: 3px 8px; border-radius: 6px; border: 1px solid #334155;
    }
  </style>
</head>
<body>
  <div class="container">
    <h1>📦 StoreBot 상품 검수 테스터</h1>
    <div class="sub">
      <span class="badge" id="deviceBadge">-</span>
      <span class="badge">1번: 앞/뒤 구분 · 2번: 오염 &amp; 유통기한</span>
    </div>

    <div class="card">
      <div class="mode-row">
        <label class="btn btn-cam">
          📷 사진 찍기
          <input id="camInput" type="file" accept="image/*" capture="environment" />
        </label>
        <label class="btn btn-gal">
          🖼️ 앨범 선택
          <input id="galInput" type="file" accept="image/*" />
        </label>
      </div>

      <button class="btn btn-stage2" id="stage2Btn" disabled>🔍 2번 모드: 오염 &amp; 유통기한 검수</button>

      <div class="slider-wrap">
        <span style="font-size:0.82rem;color:#cbd5e1;">신뢰도:</span>
        <input id="confSlider" type="range" min="0.15" max="0.85" step="0.05" value="0.40" />
        <strong id="confVal">0.40</strong>
      </div>
      <div id="status">사진 찍기 또는 앨범 선택으로 1번 모드(앞/뒤 구분)를 시작하세요.</div>
    </div>

    <div class="card" id="resultCard" style="display:none;">
      <div style="display:flex;justify-content:space-between;align-items:center;">
        <strong id="resultTitle">검출 결과</strong>
        <span id="latencyBadge" class="badge">-</span>
      </div>
      <img id="preview" alt="YOLO Result" />
      <div id="detList"></div>
    </div>

    <div class="card">
      <details>
        <summary id="classSummary">학습된 클래스 목록 보기</summary>
        <div class="class-list" id="classList"></div>
      </details>
    </div>
  </div>

  <script>
    const camInput = document.getElementById("camInput");
    const galInput = document.getElementById("galInput");
    const stage2Btn = document.getElementById("stage2Btn");
    const confSlider = document.getElementById("confSlider");
    const confVal = document.getElementById("confVal");
    const statusEl = document.getElementById("status");
    const resultCard = document.getElementById("resultCard");
    const resultTitle = document.getElementById("resultTitle");
    const preview = document.getElementById("preview");
    const detList = document.getElementById("detList");
    const latencyBadge = document.getElementById("latencyBadge");

    const CLASS_DISPLAY_KO = {
      postick_front: "포스틱",
      pepero_almond_front: "빼빼로",
      drink_front: "토마토주스",
      product_back: "뒷면",
      vest: "조끼",
    };

    const STATUS_DISPLAY_KO = {
      Normal: "정상",
      Expired: "만료",
      MarkerContaminated: "오염",
      Unreadable: "판독불가",
      Unjudgeable: "판정불가",
      NeedsReorientation: "뒷면",
    };

    const STATUS_COLORS = {
      front: "#22c55e",
      back: "#f97316",
      contam: "#ef4444",
      expired: "#3b82f6",
    };

    function getStatusColor(d) {
      const st = d.final_status || "";
      if (d.class_name === "product_back" || st === "NeedsReorientation") return STATUS_COLORS.back;
      if (Boolean(d.is_contaminated) || st === "MarkerContaminated") return STATUS_COLORS.contam;
      if (st === "Expired") return STATUS_COLORS.expired;
      return STATUS_COLORS.front;
    }

    let lastBlob = null;
    let currentStage = 1;
    let predictInFlight = false;

    confSlider.addEventListener("input", () => {
      confVal.textContent = Number(confSlider.value).toFixed(2);
    });
    confSlider.addEventListener("change", () => {
      if (lastBlob) runPredict(lastBlob, currentStage);
    });

    async function loadHealth() {
      try {
        const res = await fetch("/health");
        const data = await res.json();
        document.getElementById("deviceBadge").textContent = (data.device || "cpu").toUpperCase();
        const names = Object.values(data.classes || {});
        document.getElementById("classSummary").textContent = `학습된 클래스 목록 (${names.length}종)`;
        document.getElementById("classList").innerHTML = names
          .map((n) => `<span class="class-chip">${n}</span>`)
          .join("");
      } catch (e) {
        statusEl.textContent = "서버 상태 확인 실패: " + e;
      }
    }

    function renderDetList(detections, stage) {
      if (!detections || detections.length === 0) {
        detList.innerHTML = "";
        return;
      }
      detList.innerHTML = detections
        .map((d) => {
          const dispName = d.display_name || CLASS_DISPLAY_KO[d.class_name] || d.class_name;
          const postureTag = d.posture_ko ? `(${d.posture_ko})` : "";
          const st = d.final_status || "";
          const expRaw = d.expiration_raw ? ` ${d.expiration_raw}` : "";
          let statusTag = d.class_name === "product_back" ? "[뒷면]" : "[앞면]";
          if (stage >= 2 && d.class_name !== "product_back" && st) {
            const stKo = STATUS_DISPLAY_KO[st] || st;
            statusTag = `[${stKo}${expRaw}]`;
          }
          const nameColor = getStatusColor(d);
          return `<div class="det-item"><span class="det-name" style="color:${nameColor}">${dispName}${postureTag} ${statusTag}</span><span class="det-conf">${(d.conf * 100).toFixed(1)}%</span></div>`;
        })
        .join("");
    }

    function resizeImage(file, maxDim = 1280) {
      return new Promise((resolve, reject) => {
        const img = new Image();
        const url = URL.createObjectURL(file);
        img.onload = () => {
          URL.revokeObjectURL(url);
          let { width, height } = img;
          if (width > maxDim || height > maxDim) {
            if (width >= height) {
              height = Math.round((height * maxDim) / width);
              width = maxDim;
            } else {
              width = Math.round((width * maxDim) / height);
              height = maxDim;
            }
          }
          const canvas = document.createElement("canvas");
          canvas.width = width;
          canvas.height = height;
          canvas.getContext("2d").drawImage(img, 0, 0, width, height);
          canvas.toBlob((blob) => resolve(blob), "image/jpeg", 0.90);
        };
        img.onerror = reject;
        img.src = url;
      });
    }

    async function runPredict(blob, stage) {
      if (predictInFlight) return;
      predictInFlight = true;
      currentStage = stage;
      stage2Btn.disabled = true;
      statusEl.textContent = stage === 1
        ? "⏳ 1번 모드: 앞/뒷면 구분 중..."
        : "⏳ 2번 모드: 오염 & 유통기한 검수 중...";

      const form = new FormData();
      form.append("file", blob, "capture.jpg");
      form.append("conf", confSlider.value);
      form.append("stage", String(stage));

      try {
        const res = await fetch("/predict", { method: "POST", body: form });
        const data = await res.json();
        if (!res.ok) { statusEl.textContent = "오류: " + (data.error || res.statusText); return; }

        resultCard.style.display = "block";
        resultTitle.textContent = stage === 1 ? "📷 1번 모드: 앞/뒷면 결과" : "🔍 2번 모드: 오염 & 유통기한 결과";
        preview.style.display = "block";
        preview.src = "data:image/jpeg;base64," + data.image_b64;
        latencyBadge.textContent = stage === 1
          ? `${data.yolo_ms} ms`
          : `총 ${Math.round(data.yolo_ms + data.ocr_ms + data.vlm_ms)} ms`;

        if (data.detections.length === 0) {
          statusEl.textContent = "검출된 상품이 없습니다. 신뢰도를 낮추거나 더 가까이 찍어보세요.";
          detList.innerHTML = "";
        } else {
          statusEl.textContent = stage === 1
            ? `✅ ${data.detections.length}개 앞/뒷면 구분 완료 · 아래 [2번 모드] 버튼을 누르세요.`
            : `✅ ${data.detections.length}개 오염 & 유통기한 검수 완료`;
          renderDetList(data.detections, stage);
        }
      } catch (e) {
        statusEl.textContent = "전송 오류: " + e;
      } finally {
        predictInFlight = false;
        stage2Btn.disabled = !lastBlob;
      }
    }

    stage2Btn.addEventListener("click", () => {
      if (lastBlob) runPredict(lastBlob, 2);
    });

    async function handleFile(e) {
      const file = e.target.files?.[0];
      if (!file) return;
      statusEl.textContent = "📐 이미지 준비 중...";
      lastBlob = await resizeImage(file);
      await runPredict(lastBlob, 1);
      e.target.value = "";
    }

    camInput.addEventListener("change", handleFile);
    galInput.addEventListener("change", handleFile);
    loadHealth();
  </script>
</body>
</html>
"""


@app.get('/', response_class=HTMLResponse)
async def index() -> str:
    return _HTML_PAGE


def ensure_self_signed_cert() -> tuple[Path, Path]:
    _CERT_DIR.mkdir(parents=True, exist_ok=True)
    cert_path = _CERT_DIR / 'cert.pem'
    key_path = _CERT_DIR / 'key.pem'
    if not (cert_path.exists() and key_path.exists()):
        subprocess.run(
            [
                'openssl', 'req', '-x509', '-newkey', 'rsa:2048',
                '-keyout', str(key_path), '-out', str(cert_path),
                '-days', '365', '-nodes', '-subj', '/CN=storebot-ocr',
            ],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    return cert_path, key_path


def main() -> None:
    parser = argparse.ArgumentParser(description='Run mobile hybrid YOLO + OCR + VLM tester.')
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8001)
    parser.add_argument('--http', action='store_true', help='Disable HTTPS')
    args = parser.parse_args()

    if args.http:
        uvicorn.run(app, host=args.host, port=args.port)
    else:
        cert_path, key_path = ensure_self_signed_cert()
        uvicorn.run(app, host=args.host, port=args.port, ssl_certfile=str(cert_path), ssl_keyfile=str(key_path))


if __name__ == '__main__':
    main()
