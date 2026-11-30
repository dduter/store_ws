"""Mobile-friendly FastAPI web server for live & photo YOLOv8 testing from a phone."""

from __future__ import annotations

import argparse
import base64
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch
import uvicorn
from fastapi import FastAPI, File, Form, UploadFile, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, JSONResponse
from PIL import Image as PilImage
from PIL import ImageDraw, ImageFont
from ultralytics import YOLO

_STORE_VISION_ROOT = Path("/home/ms-04/store_ws/src/store_vision")
if str(_STORE_VISION_ROOT) not in sys.path:
    sys.path.insert(0, str(_STORE_VISION_ROOT))

from store_vision.core.catalog_utils import infer_drink_posture
from store_vision.core.contamination_detector import ContaminationDetector
from store_vision.core.vision_vlm import VlmInspector, crop_roi_bgr

_CLASS_DISPLAY_KO = {
    "drink_front": "토마토주스",
    "pepero_almond_front": "빼빼로",
    "postick_front": "포스틱",
    "product_back": "뒷면",
    "vest": "조끼",
}

_STATUS_DISPLAY_KO = {
    "Normal": "정상",
    "Expired": "만료",
    "MarkerContaminated": "오염",
    "Unreadable": "판독불가",
    "Unjudgeable": "판정불가",
    "NeedsReorientation": "뒷면",
}

_FONT_CANDIDATES = (
    "/usr/share/fonts/truetype/nanum/NanumBarunGothicBold.ttf",
    "/usr/share/fonts/truetype/nanum/NanumSquareB.ttf",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
)


def _load_korean_font(size: int = 18) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for path in _FONT_CANDIDATES:
        if Path(path).exists():
            try:
                return ImageFont.truetype(path, size=size)
            except OSError:
                continue
    return ImageFont.load_default()

_PRIMARY_WEIGHTS = Path("/home/ms-04/store_ws/config/weights/products_yolov8n.pt")
_FALLBACK_WEIGHTS = Path("/home/ms-04/datasets/best.pt")
_BEST_WEIGHTS_PATH = _PRIMARY_WEIGHTS if _PRIMARY_WEIGHTS.exists() else _FALLBACK_WEIGHTS
_REF_IMAGES_DIR = Path("/home/ms-04/store_ws/config/ref_images")

MODEL_REGISTRY: dict[str, dict[str, str]] = {
    "best": {
        "label": f"4종 통합 모델 ({_BEST_WEIGHTS_PATH})",
        "path": str(_BEST_WEIGHTS_PATH),
    },
}

DEFAULT_MODEL_KEY = "best"
CERT_DIR = Path("/home/ms-04/store_ws/.certs")

app = FastAPI(title="StoreBot Mobile YOLO Live Tester")

_device = "cuda:0" if torch.cuda.is_available() else "cpu"
_models: dict[str, YOLO] = {}


def _load_dotenv_if_present() -> None:
    env_path = Path(__file__).resolve().parents[1] / ".env"
    if not env_path.is_file() or os.environ.get("OPENAI_API_KEY"):
        return
    for line in env_path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line and not line.startswith("#") and "=" in line:
            k, v = line.split("=", 1)
            k, v = k.strip(), v.strip().strip('"').strip("'")
            if k and k not in os.environ:
                os.environ[k] = v


_load_dotenv_if_present()


def load_models() -> dict[str, YOLO]:
    """Load all available models listed in MODEL_REGISTRY."""
    if not _models:
        for key, info in MODEL_REGISTRY.items():
            path = Path(info["path"])
            if path.exists():
                _models[key] = YOLO(str(path))
    return _models


@app.on_event("startup")
def _warmup() -> None:
    models = load_models()
    dummy = np.zeros((640, 640, 3), dtype=np.uint8)
    for model in models.values():
        model.predict(dummy, device=_device, verbose=False)


def _run_inference(img: np.ndarray, model_key: str, conf: float) -> tuple[list[dict], float]:
    """Run YOLO inference on a BGR image and return detections + elapsed ms."""
    models = load_models()
    target_keys = list(models.keys()) if model_key == "all" else [model_key]
    target_keys = [k for k in target_keys if k in models]
    if not target_keys:
        raise ValueError(f"Unknown model: {model_key}")

    t0 = time.perf_counter()
    detections: list[dict] = []
    h, w = img.shape[:2]
    for key in target_keys:
        model = models[key]
        res = model.predict(img, conf=conf, device=_device, verbose=False)[0]
        if res.boxes is not None:
            for box in res.boxes:
                cls_id = int(box.cls[0].item())
                cls_name = str(model.names.get(cls_id, cls_id))
                xyxy = [round(float(v), 1) for v in box.xyxy[0].tolist()]
                x1_c = max(0, int(round(xyxy[0])))
                y1_c = max(0, int(round(xyxy[1])))
                x2_c = min(w, int(round(xyxy[2])))
                y2_c = min(h, int(round(xyxy[3])))
                posture_ko = ""
                if cls_name in ("drink_front", "drink"):
                    posture = infer_drink_posture([x1_c, y1_c, x2_c, y2_c], 500.0, 500.0, 500.0, view_zone="shelf_front")
                    posture_ko = "세워짐" if posture == "drink_standing" else "누워짐"
                detections.append(
                    {
                        "model_key": key,
                        "class_id": cls_id,
                        "class_name": cls_name,
                        "display_name": _CLASS_DISPLAY_KO.get(cls_name, cls_name),
                        "posture_ko": posture_ko,
                        "conf": round(float(box.conf[0].item()), 4),
                        "bbox_xyxy": xyxy,
                        "is_contaminated": False,
                    }
                )
    elapsed_ms = round((time.perf_counter() - t0) * 1000, 1)
    detections.sort(key=lambda x: x["conf"], reverse=True)
    return detections, elapsed_ms


HTML_PAGE = """<!DOCTYPE html>
<html lang="ko">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no" />
  <title>StoreBot YOLO 실시간 테스터</title>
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
    .model-tabs {
      display: grid; grid-template-columns: repeat(2, 1fr); gap: 8px; margin-bottom: 10px;
    }
    .tab-btn {
      padding: 9px 6px; border-radius: 10px; border: 1px solid #334155;
      background: #0f172a; color: #cbd5e1; font-weight: 700; font-size: 0.82rem;
      cursor: pointer;
    }
    .tab-btn.active {
      background: #0284c7; color: #fff; border-color: #38bdf8;
    }
    .mode-row {
      display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin-bottom: 10px;
    }
    .btn {
      display: flex; align-items: center; justify-content: center; gap: 6px;
      padding: 12px 10px; border-radius: 12px; font-weight: 700; font-size: 0.95rem;
      border: none; cursor: pointer; text-align: center;
    }
    .btn-live { background: #16a34a; color: #fff; }
    .btn-live.running { background: #dc2626; }
    .btn-flip { background: #334155; color: #f8fafc; }
    .btn-cam { background: #2563eb; color: #fff; }
    .btn-gal { background: #334155; color: #f8fafc; }
    input[type="file"] { display: none; }
    .slider-wrap { margin-top: 8px; display: flex; align-items: center; gap: 10px; }
    input[type="range"] { flex: 1; }
    .badge {
      display: inline-block; padding: 3px 8px; border-radius: 999px;
      font-size: 0.76rem; font-weight: 600; background: #0f172a; color: #38bdf8;
      border: 1px solid #1e40af;
    }
    .badge.fps { color: #4ade80; border-color: #166534; }
    #status { margin-top: 8px; font-size: 0.86rem; color: #cbd5e1; }
    .video-stage {
      position: relative; width: 100%; border-radius: 12px; overflow: hidden;
      background: #020617; border: 1px solid #475569; margin-top: 8px;
      display: none;
    }
    .video-stage video {
      width: 100%; height: auto; display: block;
    }
    .video-stage canvas {
      position: absolute; top: 0; left: 0; width: 100%; height: 100%;
      pointer-events: none;
    }
    #preview {
      width: 100%; border-radius: 10px; display: none; margin-top: 10px;
      border: 1px solid #475569;
    }
    .det-item {
      display: flex; justify-content: space-between; align-items: center;
      padding: 7px 10px; border-radius: 8px; background: #0f172a; margin-top: 6px;
      font-size: 0.88rem;
    }
    .det-name { font-weight: 700; color: #4ade80; }
    .det-model { font-size: 0.72rem; color: #94a3b8; margin-left: 6px; }
    .det-conf { font-weight: 600; color: #facc15; }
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
    <h1>📦 StoreBot 실시간 YOLO 테스터</h1>
    <div class="sub">
      <span class="badge" id="deviceBadge">-</span>
      <span class="badge" id="modelsBadge">로딩 중...</span>
      <span class="badge fps" id="fpsBadge">대기 중</span>
    </div>

    <div class="card">
      <div class="mode-row">
        <button class="btn btn-live" id="liveBtn">🎥 실시간 시작</button>
        <button class="btn btn-flip" id="flipBtn">🔄 전/후면 전환</button>
      </div>

      <div class="mode-row" style="margin-bottom:4px;">
        <label class="btn btn-cam">
          📷 사진 찍기
          <input id="camInput" type="file" accept="image/*" capture="environment" />
        </label>
        <label class="btn btn-gal">
          🖼️ 앨범 선택
          <input id="galInput" type="file" accept="image/*" />
        </label>
      </div>

      <div class="mode-row" style="margin-top:8px;margin-bottom:4px;">
        <button class="btn" id="vlmBtn" style="flex:1;background:#0ea5e9;color:#0f172a;">📅 VLM 유통기한+오염 검수</button>
      </div>

      <div class="slider-wrap">
        <span style="font-size:0.82rem;color:#cbd5e1;">신뢰도:</span>
        <input id="confSlider" type="range" min="0.15" max="0.85" step="0.05" value="0.40" />
        <strong id="confVal">0.40</strong>
      </div>
      <div id="status">🎥 실시간 시작을 누르면 카메라 화면 위에 바로 박스가 표시됩니다.</div>
    </div>

    <div class="card" id="resultCard" style="display:none;">
      <div style="display:flex;justify-content:space-between;align-items:center;">
        <strong id="resultTitle">실시간 검출</strong>
        <span id="latencyBadge" class="badge">-</span>
      </div>
      <div class="video-stage" id="videoStage">
        <video id="video" autoplay playsinline muted></video>
        <canvas id="overlay"></canvas>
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
    const liveBtn = document.getElementById("liveBtn");
    const flipBtn = document.getElementById("flipBtn");
    const vlmBtn = document.getElementById("vlmBtn");
    const confSlider = document.getElementById("confSlider");
    const confVal = document.getElementById("confVal");
    const statusEl = document.getElementById("status");
    const resultCard = document.getElementById("resultCard");
    const resultTitle = document.getElementById("resultTitle");
    const videoStage = document.getElementById("videoStage");
    const video = document.getElementById("video");
    const overlay = document.getElementById("overlay");
    const preview = document.getElementById("preview");
    const detList = document.getElementById("detList");
    const latencyBadge = document.getElementById("latencyBadge");
    const fpsBadge = document.getElementById("fpsBadge");
    const tabBtns = document.querySelectorAll(".tab-btn");

    const CLASS_DISPLAY_KO = {
      postick_front: "포스틱",
      pepero_almond_front: "빼빼로",
      drink_front: "토마토주스",
      product_back: "뒷면",
      vest: "조끼",
      ciga: "담배",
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
      front: "#22c55e",   // 앞면 / 정상: 초록
      back: "#f97316",    // 뒷면: 주황
      contam: "#ef4444",  // 오염: 빨강
      expired: "#3b82f6", // 유통기한 만료: 파랑
    };

    function getStatusColor(d) {
      const vlmStatus = d.vlm_status || "";
      if (d.class_name === "product_back" || vlmStatus === "NeedsReorientation") return STATUS_COLORS.back;
      if (Boolean(d.is_contaminated) || vlmStatus === "MarkerContaminated") return STATUS_COLORS.contam;
      if (vlmStatus === "Expired") return STATUS_COLORS.expired;
      return STATUS_COLORS.front;
    }

    let selectedModel = "best";
    let lastBlob = null;
    let stream = null;
    let ws = null;
    let isLive = false;
    let useHttpLive = false;
    let inFlight = false;
    let facingMode = "environment";
    let frameTimes = [];
    const sendCanvas = document.createElement("canvas");
    const sendCtx = sendCanvas.getContext("2d");

    tabBtns.forEach((btn) => {
      btn.addEventListener("click", () => {
        tabBtns.forEach((b) => b.classList.remove("active"));
        btn.classList.add("active");
        selectedModel = btn.dataset.model;
        if (ws && ws.readyState === WebSocket.OPEN) {
          ws.send(JSON.stringify({ model_key: selectedModel, conf: Number(confSlider.value) }));
        }
        if (!isLive && lastBlob) runPredict(lastBlob);
      });
    });

    confSlider.addEventListener("input", () => {
      confVal.textContent = Number(confSlider.value).toFixed(2);
      if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ model_key: selectedModel, conf: Number(confSlider.value) }));
      }
    });
    confSlider.addEventListener("change", () => {
      if (!isLive && lastBlob) runPredict(lastBlob);
    });

    async function loadHealth() {
      try {
        const res = await fetch("/health");
        const data = await res.json();
        document.getElementById("deviceBadge").textContent = data.device.toUpperCase();
        const keys = Object.keys(data.models || {});
        document.getElementById("modelsBadge").textContent = `모델 ${keys.length}개 로드됨`;
        const allNames = [];
        for (const [k, info] of Object.entries(data.models || {})) {
          for (const cls of Object.values(info.classes || {})) {
            allNames.push(`[${k}] ${cls}`);
          }
        }
        document.getElementById("classSummary").textContent = `학습된 클래스 목록 (${allNames.length}종)`;
        document.getElementById("classList").innerHTML = allNames
          .map((n) => `<span class="class-chip">${n}</span>`)
          .join("");
      } catch (e) {
        statusEl.textContent = "서버 상태 확인 실패: " + e;
      }
    }

    function renderDetList(detections) {
      if (!detections || detections.length === 0) {
        detList.innerHTML = "";
        return;
      }
      detList.innerHTML = detections
        .map((d) => {
          const dispName = d.display_name || CLASS_DISPLAY_KO[d.class_name] || d.class_name;
          const postureTag = d.posture_ko ? `(${d.posture_ko})` : "";
          const vlmStatus = d.vlm_status || "";
          const expRaw = d.expiration_raw ? ` ${d.expiration_raw}` : "";
          const isContam = Boolean(d.is_contaminated) || vlmStatus === "MarkerContaminated";
          let statusTag;
          if (d.class_name === "product_back") {
            statusTag = "[뒷면]";
          } else if (vlmStatus) {
            const stKo = STATUS_DISPLAY_KO[vlmStatus] || vlmStatus;
            statusTag = `[${stKo}${expRaw}]`;
          } else {
            statusTag = "[앞면]";
          }
          const nameColor = getStatusColor(d);
          const subText = vlmStatus ? `${d.class_name} · ${d.disposal_reason || "VLM 검수"}` : `${d.class_name} · 1단계 앞뒤 구분`;
          return `<div class="det-item"><div><span class="det-name" style="color:${nameColor}">${dispName}${postureTag} ${statusTag}</span><span class="det-model">${subText}</span></div><span class="det-conf">${(d.conf * 100).toFixed(1)}%</span></div>`;
        })
        .join("");
    }

    function drawOverlay(detections, srcW, srcH) {
      const w = video.clientWidth;
      const h = video.clientHeight;
      if (!w || !h) return;
      if (overlay.width !== w || overlay.height !== h) {
        overlay.width = w;
        overlay.height = h;
      }
      const ctx = overlay.getContext("2d");
      ctx.clearRect(0, 0, w, h);

      const scaleX = w / srcW;
      const scaleY = h / srcH;

      for (const d of detections) {
        const [x1, y1, x2, y2] = d.bbox_xyxy;
        const bx = x1 * scaleX;
        const by = y1 * scaleY;
        const bw = (x2 - x1) * scaleX;
        const bh = (y2 - y1) * scaleY;
        const isContam = Boolean(d.is_contaminated);
        const color = getStatusColor(d);

        ctx.strokeStyle = color;
        ctx.lineWidth = 3;
        ctx.strokeRect(bx, by, bw, bh);

        const dispName = d.display_name || CLASS_DISPLAY_KO[d.class_name] || d.class_name;
        const postureTag = d.posture_ko ? `(${d.posture_ko})` : "";
        const tag = d.class_name === "product_back" ? "뒷면" : "앞면";
        const label = `${dispName}${postureTag} [${tag}] ${(d.conf * 100).toFixed(0)}%`;
        ctx.font = "bold 14px -apple-system, sans-serif";
        const tw = ctx.measureText(label).width + 10;
        const th = 22;
        const ly = Math.max(by - th, 0);

        ctx.fillStyle = color;
        ctx.fillRect(bx, ly, tw, th);
        ctx.fillStyle = "#0f172a";
        ctx.fillText(label, bx + 5, ly + 16);
      }
    }

    function sendNextFrame() {
      if (!isLive || inFlight) return;
      if (!useHttpLive && (!ws || ws.readyState !== WebSocket.OPEN)) return;
      if (!video.videoWidth || !video.videoHeight) {
        requestAnimationFrame(sendNextFrame);
        return;
      }

      const maxDim = 640;
      let sw = video.videoWidth;
      let sh = video.videoHeight;
      if (sw > maxDim || sh > maxDim) {
        if (sw >= sh) {
          sh = Math.round((sh * maxDim) / sw);
          sw = maxDim;
        } else {
          sw = Math.round((sw * maxDim) / sh);
          sh = maxDim;
        }
      }
      sendCanvas.width = sw;
      sendCanvas.height = sh;
      sendCtx.drawImage(video, 0, 0, sw, sh);

      inFlight = true;
      sendCanvas.toBlob(
        async (blob) => {
          if (!blob || !isLive) {
            inFlight = false;
            return;
          }
          if (useHttpLive) {
            try {
              const form = new FormData();
              form.append("file", blob, "frame.jpg");
              form.append("conf", confSlider.value);
              form.append("model_key", selectedModel);
              form.append("draw", "false");
              const res = await fetch("/predict", { method: "POST", body: form });
              const data = await res.json();
              inFlight = false;
              if (!isLive) return;
              const now = performance.now();
              frameTimes.push(now);
              while (frameTimes.length > 0 && now - frameTimes[0] > 1000) frameTimes.shift();
              fpsBadge.textContent = `${frameTimes.length} FPS`;
              latencyBadge.textContent = `${data.inference_ms} ms`;
              drawOverlay(data.detections || [], sw, sh);
              renderDetList(data.detections || []);
              if (isLive) requestAnimationFrame(sendNextFrame);
            } catch (err) {
              inFlight = false;
              if (isLive) setTimeout(() => requestAnimationFrame(sendNextFrame), 300);
            }
            return;
          }
          if (!ws || ws.readyState !== WebSocket.OPEN) {
            inFlight = false;
            return;
          }
          blob.arrayBuffer().then((buf) => {
            if (ws && ws.readyState === WebSocket.OPEN) {
              ws.send(buf);
            } else {
              inFlight = false;
            }
          });
        },
        "image/jpeg",
        0.72
      );
    }

    function startHttpLiveFallback() {
      if (!isLive && !stream) return;
      useHttpLive = true;
      isLive = true;
      inFlight = false;
      frameTimes = [];
      liveBtn.textContent = "⏹ 실시간 중지";
      liveBtn.classList.add("running");
      statusEl.textContent = "✅ 실시간 YOLO 동작 중 (HTTP 모드)";
      sendNextFrame();
    }

    async function startLive() {
      if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
        statusEl.textContent = "⚠️ 실시간 카메라는 HTTPS 접속이 필요합니다. 주소창이 https:// 인지 확인해주세요.";
        return;
      }
      try {
        stream = await navigator.mediaDevices.getUserMedia({
          video: { facingMode, width: { ideal: 1280 }, height: { ideal: 720 } },
          audio: false,
        });
      } catch (err) {
        statusEl.textContent = "카메라 권한 오류: " + err.message;
        return;
      }

      video.srcObject = stream;
      await video.play();

      preview.style.display = "none";
      videoStage.style.display = "block";
      resultCard.style.display = "block";
      resultTitle.textContent = "🎥 실시간 검출";
      useHttpLive = false;

      const proto = location.protocol === "https:" ? "wss:" : "ws:";
      ws = new WebSocket(`${proto}//${location.host}/ws/predict`);
      const wsTimer = setTimeout(() => {
        if (ws && ws.readyState !== WebSocket.OPEN) {
          try { ws.close(); } catch (_) {}
          ws = null;
          startHttpLiveFallback();
        }
      }, 1500);
      ws.onopen = () => {
        clearTimeout(wsTimer);
        isLive = true;
        inFlight = false;
        frameTimes = [];
        liveBtn.textContent = "⏹ 실시간 중지";
        liveBtn.classList.add("running");
        statusEl.textContent = "✅ 실시간 YOLO 동작 중";
        ws.send(JSON.stringify({ model_key: selectedModel, conf: Number(confSlider.value) }));
        sendNextFrame();
      };
      ws.onerror = () => {
        clearTimeout(wsTimer);
        if (!isLive && stream && !useHttpLive) {
          startHttpLiveFallback();
        }
      };
      ws.onmessage = (ev) => {
        inFlight = false;
        const data = JSON.parse(ev.data);
        if (data.error) {
          statusEl.textContent = "오류: " + data.error;
          return;
        }
        const now = performance.now();
        frameTimes.push(now);
        while (frameTimes.length > 0 && now - frameTimes[0] > 1000) frameTimes.shift();
        fpsBadge.textContent = `${frameTimes.length} FPS`;
        latencyBadge.textContent = `${data.inference_ms} ms`;

        drawOverlay(data.detections, data.width, data.height);
        renderDetList(data.detections);

        if (isLive) {
          requestAnimationFrame(sendNextFrame);
        }
      };
      ws.onclose = () => {
        if (isLive) stopLive();
      };
    }

    function stopLive() {
      isLive = false;
      inFlight = false;
      if (ws) {
        try { ws.close(); } catch (_) {}
        ws = null;
      }
      if (stream) {
        stream.getTracks().forEach((t) => t.stop());
        stream = null;
      }
      liveBtn.textContent = "🎥 실시간 시작";
      liveBtn.classList.remove("running");
      fpsBadge.textContent = "대기 중";
      statusEl.textContent = "실시간 스트림이 중지되었습니다.";
    }

    liveBtn.addEventListener("click", () => {
      if (isLive) stopLive();
      else startLive();
    });

    flipBtn.addEventListener("click", async () => {
      facingMode = facingMode === "environment" ? "user" : "environment";
      if (isLive) {
        stopLive();
        await startLive();
      } else {
        statusEl.textContent = `카메라 방향 전환됨: ${facingMode === "environment" ? "후면" : "전면"}`;
      }
    });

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
          canvas.toBlob((blob) => resolve(blob), "image/jpeg", 0.88);
        };
        img.onerror = reject;
        img.src = url;
      });
    }

    async function runPredict(blob, runVlm = false) {
      if (isLive) stopLive();
      statusEl.textContent = runVlm ? "⏳ YOLO + GPT-4o VLM 유통기한 검수 중..." : "⏳ GPU 추론 중...";
      const form = new FormData();
      form.append("file", blob, "capture.jpg");
      form.append("conf", confSlider.value);
      form.append("model_key", selectedModel);
      form.append("run_vlm", runVlm ? "true" : "false");

      try {
        const res = await fetch("/predict", { method: "POST", body: form });
        const data = await res.json();
        if (!res.ok) {
          statusEl.textContent = "오류: " + (data.error || res.statusText);
          return;
        }
        videoStage.style.display = "none";
        resultCard.style.display = "block";
        resultTitle.textContent = "📷 사진 검출 결과";
        preview.style.display = "block";
        preview.src = "data:image/jpeg;base64," + data.image_b64;
        latencyBadge.textContent = `${data.inference_ms} ms`;

        if (data.detections.length === 0) {
          statusEl.textContent = "검출된 상품이 없습니다. 신뢰도 기준을 낮추거나 더 가까이 찍어보세요.";
          detList.innerHTML = "";
        } else {
          statusEl.textContent = `✅ ${data.detections.length}개 인식 완료`;
          renderDetList(data.detections);
        }
      } catch (e) {
        statusEl.textContent = "전송 오류: " + e;
      }
    }

    vlmBtn.addEventListener("click", () => {
      if (isLive && video.videoWidth && video.videoHeight) {
        sendCanvas.width = video.videoWidth;
        sendCanvas.height = video.videoHeight;
        sendCtx.drawImage(video, 0, 0, video.videoWidth, video.videoHeight);
        sendCanvas.toBlob((blob) => {
          if (blob) {
            lastBlob = blob;
            runPredict(blob, true);
          }
        }, "image/jpeg", 0.90);
        return;
      }
      if (lastBlob) {
        runPredict(lastBlob, true);
      } else {
        statusEl.textContent = "먼저 실시간 시작 또는 사진 찍기/앨범 선택으로 이미지를 올려주세요.";
      }
    });

    async function handleFile(e) {
      const file = e.target.files?.[0];
      if (!file) return;
      statusEl.textContent = "📐 이미지 최적화 중...";
      lastBlob = await resizeImage(file);
      await runPredict(lastBlob);
      e.target.value = "";
    }

    camInput.addEventListener("change", handleFile);
    galInput.addEventListener("change", handleFile);
    loadHealth();
  </script>
</body>
</html>
"""


@app.get("/", response_class=HTMLResponse)
def index() -> str:
    return HTML_PAGE


@app.get("/health")
def health() -> JSONResponse:
    models = load_models()
    return JSONResponse(
        {
            "status": "ok",
            "device": _device,
            "models": {
                key: {
                    "label": MODEL_REGISTRY[key]["label"],
                    "classes": model.names,
                }
                for key, model in models.items()
            },
        }
    )


def _draw_boxes(img: np.ndarray, detections: list[dict]) -> np.ndarray:
    """Draw bounding boxes with fixed 4-color spec (front/normal=green, back=orange, contam=red, expired=blue)."""
    canvas = img.copy()
    labels_to_draw: list[tuple[int, int, str, tuple[int, int, int]]] = []
    for det in detections:
        x1, y1, x2, y2 = [int(round(v)) for v in det["bbox_xyxy"]]
        vlm_status = det.get("vlm_status", "")
        exp_raw = det.get("expiration_raw", "")
        is_contam = bool(det.get("is_contaminated", False)) or vlm_status == "MarkerContaminated"
        if det["class_name"] == "product_back" or vlm_status == "NeedsReorientation":
            color = (22, 115, 249)   # 주황 (#f97316)
        elif is_contam:
            color = (68, 68, 239)    # 빨강 (#ef4444)
        elif vlm_status == "Expired":
            color = (246, 130, 59)   # 파랑 (#3b82f6)
        else:
            color = (94, 197, 34)    # 초록 (#22c55e)

        disp_name = det.get("display_name") or _CLASS_DISPLAY_KO.get(det["class_name"], det["class_name"])
        posture_tag = f"({det['posture_ko']})" if det.get("posture_ko") else ""
        if det["class_name"] == "product_back":
            tag = "뒷면"
        elif vlm_status:
            st_ko = _STATUS_DISPLAY_KO.get(vlm_status, vlm_status)
            tag = f"{st_ko} {exp_raw}".strip()
        else:
            tag = "앞면"
        label = f"{disp_name}{posture_tag} [{tag}] {det['conf'] * 100:.0f}%"
        cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 3)
        labels_to_draw.append((x1, y1, label, color))

    if not labels_to_draw:
        return canvas

    pil_img = PilImage.fromarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
    draw = ImageDraw.Draw(pil_img)
    font = _load_korean_font(18)
    for x1, y1, label, bgr in labels_to_draw:
        rgb = (bgr[2], bgr[1], bgr[0])
        bbox = draw.textbbox((0, 0), label, font=font)
        tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
        y_top = max(y1 - th - 10, 0)
        draw.rectangle([x1, y_top, x1 + tw + 10, y_top + th + 8], fill=rgb)
        draw.text((x1 + 5, y_top + 3), label, font=font, fill=(15, 23, 42))
    return cv2.cvtColor(np.array(pil_img), cv2.COLOR_RGB2BGR)


_vlm_inspector = VlmInspector(model="gpt-4o")


@app.post("/predict")
async def predict(
    file: UploadFile = File(...),
    conf: float = Form(0.40),
    model_key: str = Form(DEFAULT_MODEL_KEY),
    run_vlm: bool = Form(False),
    draw: bool = Form(True),
) -> JSONResponse:
    raw = await file.read()
    arr = np.frombuffer(raw, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None:
        return JSONResponse({"error": "Invalid image file"}, status_code=400)

    try:
        detections, elapsed_ms = _run_inference(img, model_key, conf)
    except ValueError as exc:
        return JSONResponse({"error": str(exc)}, status_code=400)

    if run_vlm and detections:
        vlm_tasks = []
        for idx, det in enumerate(detections):
            if det["class_name"] == "product_back":
                det["vlm_status"] = "NeedsReorientation"
                det["expiration_raw"] = ""
                det["disposal_reason"] = ""
            else:
                roi = crop_roi_bgr(img, det["bbox_xyxy"], pad_ratio=0.05)
                vlm_tasks.append((idx, roi, det["class_name"]))
        if vlm_tasks:
            vlm_results = _vlm_inspector.inspect_batch_parallel(vlm_tasks, max_workers=4)
            for idx, vres in vlm_results.items():
                detections[idx]["vlm_status"] = vres.status
                detections[idx]["expiration_raw"] = vres.expiration_raw
                detections[idx]["disposal_reason"] = vres.disposal_reason
                if vres.is_contaminated:
                    detections[idx]["is_contaminated"] = True

    image_b64 = ""
    if draw:
        annotated = _draw_boxes(img, detections)
        ok, buf = cv2.imencode(".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
        if not ok:
            return JSONResponse({"error": "Failed to encode output image"}, status_code=500)
        image_b64 = base64.b64encode(buf.tobytes()).decode("ascii")

    return JSONResponse(
        {
            "inference_ms": elapsed_ms,
            "detections": detections,
            "image_b64": image_b64,
        }
    )


@app.websocket("/ws/predict")
async def ws_predict(websocket: WebSocket) -> None:
    await websocket.accept()
    model_key = DEFAULT_MODEL_KEY
    conf = 0.40
    try:
        while True:
            msg = await websocket.receive()
            if msg.get("type") == "websocket.disconnect":
                break
            if msg.get("text") is not None:
                cfg = json.loads(msg["text"])
                model_key = str(cfg.get("model_key", model_key))
                conf = float(cfg.get("conf", conf))
                continue
            raw = msg.get("bytes")
            if not raw:
                continue
            arr = np.frombuffer(raw, dtype=np.uint8)
            img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if img is None:
                await websocket.send_json({"error": "Invalid frame"})
                continue
            h, w = img.shape[:2]
            detections, elapsed_ms = _run_inference(img, model_key, conf)
            await websocket.send_json(
                {
                    "inference_ms": elapsed_ms,
                    "width": w,
                    "height": h,
                    "detections": detections,
                }
            )
    except WebSocketDisconnect:
        pass


def ensure_self_signed_cert() -> tuple[Path, Path]:
    """Generate a self-signed TLS certificate for mobile getUserMedia HTTPS access."""
    CERT_DIR.mkdir(parents=True, exist_ok=True)
    cert_path = CERT_DIR / "cert.pem"
    key_path = CERT_DIR / "key.pem"
    if not (cert_path.exists() and key_path.exists()):
        subprocess.run(
            [
                "openssl",
                "req",
                "-x509",
                "-newkey",
                "rsa:2048",
                "-keyout",
                str(key_path),
                "-out",
                str(cert_path),
                "-days",
                "365",
                "-nodes",
                "-subj",
                "/CN=storebot-yolo",
            ],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    return cert_path, key_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Run mobile YOLO live tester.")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--http", action="store_true", help="Disable HTTPS (live camera blocked on LAN IP)")
    args = parser.parse_args()

    if args.http:
        uvicorn.run(app, host=args.host, port=args.port)
    else:
        cert_path, key_path = ensure_self_signed_cert()
        uvicorn.run(
            app,
            host=args.host,
            port=args.port,
            ssl_certfile=str(cert_path),
            ssl_keyfile=str(key_path),
        )


if __name__ == "__main__":
    main()
