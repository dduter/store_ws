import json
import math
from collections import deque
from copy import deepcopy
from dataclasses import dataclass
from datetime import datetime, timezone
from threading import RLock
from time import monotonic

import cv2
import numpy as np


def parse_vest_payload(raw: str) -> tuple[bool, float, str]:
    value = raw.strip().lower()
    if value in ("true", "1"):
        return True, 1.0, "vision"
    if value in ("false", "0"):
        return False, 0.0, "vision"
    try:
        payload = json.loads(raw)
    except (ValueError, RecursionError):
        return False, 0.0, "vision"
    if not isinstance(payload, dict) or type(payload.get("detected")) is not bool:
        return False, 0.0, "vision"
    confidence = payload.get("confidence", 0.0)
    if type(confidence) not in (int, float) or not 0 <= confidence <= 1:
        confidence = 0.0
    source = payload.get("source")
    return payload["detected"], float(confidence), source if isinstance(source, str) and source else "vision"


def parse_vest_boxes(raw: str) -> list[dict]:
    try:
        payload = json.loads(raw)
    except (ValueError, TypeError, RecursionError):
        return []
    if not isinstance(payload, dict) or not isinstance(payload.get("boxes"), list):
        return []
    boxes = []
    for item in payload["boxes"]:
        if not isinstance(item, dict):
            continue
        coords = item.get("bbox_px")
        if not isinstance(coords, list) or len(coords) != 4:
            continue
        if not all(type(v) in (int, float) and math.isfinite(v) for v in coords):
            continue
        conf = item.get("conf", 0.0)
        conf_val = float(conf) if type(conf) in (int, float) and math.isfinite(conf) else 0.0
        cls_name = item.get("class_name") if isinstance(item.get("class_name"), str) else "vest"
        boxes.append({
            "class_name": cls_name.strip() or "vest",
            "conf": max(0.0, min(1.0, conf_val)),
            "bbox_px": [int(round(v)) for v in coords],
        })
    return boxes


def parse_yolo_boxes(raw: str) -> list[dict]:
    """/store/yolo_detections JSON에서 상품 YOLO 바운딩 박스 목록을 파싱한다."""
    try:
        payload = json.loads(raw)
    except (ValueError, TypeError, RecursionError):
        return []
    if not isinstance(payload, dict) or not isinstance(payload.get("detections"), list):
        return []
    boxes = []
    for item in payload["detections"]:
        if not isinstance(item, dict):
            continue
        cls_name = str(item.get("class_name", "")).strip()
        if not cls_name or cls_name.lower() in ("vest", "fluorescent_vest"):
            continue
        coords = item.get("bbox_px")
        if not isinstance(coords, list) or len(coords) != 4:
            continue
        if not all(type(v) in (int, float) and math.isfinite(v) for v in coords):
            continue
        conf = item.get("conf", 0.0)
        conf_val = float(conf) if type(conf) in (int, float) and math.isfinite(conf) else 0.0
        boxes.append({
            "class_name": cls_name,
            "conf": max(0.0, min(1.0, conf_val)),
            "bbox_px": [int(round(v)) for v in coords],
        })
    return boxes


def parse_vlm_boxes(raw: str) -> list[dict]:
    """/store/vlm_inspection_debug JSON에서 유통기한·오염 검수 결과를 파싱한다."""
    try:
        payload = json.loads(raw)
    except (ValueError, TypeError, RecursionError):
        return []
    if not isinstance(payload, dict) or not isinstance(payload.get("products"), list):
        return []
    boxes = []
    for item in payload["products"]:
        if not isinstance(item, dict):
            continue
        coords = item.get("bbox_px")
        if not isinstance(coords, list) or len(coords) != 4:
            continue
        if not all(type(v) in (int, float) and math.isfinite(v) for v in coords):
            continue
        cls_name = str(item.get("yolo_class", "") or "product").strip()
        boxes.append({
            "class_name": cls_name,
            "conf": None,
            "bbox_px": [int(round(v)) for v in coords],
            "status": str(item.get("status", "") or "").strip(),
            "expiration_raw": str(item.get("expiration_raw", "") or "").strip(),
            "disposal_reason": str(item.get("disposal_reason", "") or "").strip(),
        })
    return boxes


def _bbox_iou(a: list[int], b: list[int]) -> float:
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, ix2 - ix1) * max(0, iy2 - iy1)
    if inter <= 0:
        return 0.0
    area_a = max(1, (a[2] - a[0]) * (a[3] - a[1]))
    area_b = max(1, (b[2] - b[0]) * (b[3] - b[1]))
    return inter / float(area_a + area_b - inter)


def merge_yolo_and_vlm_boxes(yolo_boxes: list[dict], vlm_boxes: list[dict]) -> list[dict]:
    """실시간 YOLO 박스에 최신 VLM 유통기한·오염 판독 결과를 IoU/근접 매칭해 합친다."""
    if not vlm_boxes:
        return [dict(b) for b in yolo_boxes]
    matched_vlm: set[int] = set()
    merged: list[dict] = []
    for ybox in yolo_boxes:
        item = dict(ybox)
        best_idx, best_score = -1, 0.0
        ycx = (ybox["bbox_px"][0] + ybox["bbox_px"][2]) / 2.0
        ycy = (ybox["bbox_px"][1] + ybox["bbox_px"][3]) / 2.0
        for idx, vbox in enumerate(vlm_boxes):
            if idx in matched_vlm:
                continue
            iou = _bbox_iou(ybox["bbox_px"], vbox["bbox_px"])
            vcx = (vbox["bbox_px"][0] + vbox["bbox_px"][2]) / 2.0
            vcy = (vbox["bbox_px"][1] + vbox["bbox_px"][3]) / 2.0
            dist = math.hypot(ycx - vcx, ycy - vcy)
            same_cls = ybox["class_name"].lower() == vbox["class_name"].lower()
            score = iou if iou >= 0.2 else ((0.19 - dist / 1000.0) if (same_cls and dist <= 120.0) else 0.0)
            if score > best_score:
                best_idx, best_score = idx, score
        if best_idx >= 0:
            matched_vlm.add(best_idx)
            vbox = vlm_boxes[best_idx]
            item["status"] = vbox.get("status", "")
            item["expiration_raw"] = vbox.get("expiration_raw", "")
            item["disposal_reason"] = vbox.get("disposal_reason", "")
        merged.append(item)
    for idx, vbox in enumerate(vlm_boxes):
        if idx not in matched_vlm:
            merged.append(dict(vbox))
    return merged


class StateStore:
    def __init__(self, stale_timeout_sec=6.0):
        self._lock = RLock()
        self._version = 0
        self._stale_timeout = stale_timeout_sec
        self._mode = "CUSTOMER"
        self._remote_override = False
        self._emergency_stop = False
        self._mode_topic_seen = False
        self._ui_events = deque(maxlen=50)
        self._health = {}
        self._vest_status = {"detected": False, "confidence": 0.0, "source": ""}
        self._vest_received = None
        self._voice_state = {"state": "idle", "source": "", "text": "", "duration_sec": 0.0, "message": ""}
        self._voice_received = None
        self._remote_request = {"active": False, "item": "", "message": "", "requested_at": ""}
        self._remote_request_stage = "idle"
        self._payload = {
            "inventory": [], "disposal_history": [], "agent_log": [],
            "kg_graph": {"nodes": [], "links": [], "stats": {}},
        }

    @property
    def version(self):
        with self._lock:
            return self._version

    @property
    def remote_override(self):
        with self._lock:
            return self._remote_override

    @property
    def emergency_stop(self):
        with self._lock:
            return self._emergency_stop

    def update_snapshot(self, payload):
        try:
            # JSON에 허용되지 않는 NaN, Infinity, 범위 초과 실수를 걸러냅니다.
            parsed = json.loads(payload)
            json.dumps(parsed, allow_nan=False, ensure_ascii=False).encode("utf-8")
        except (ValueError, TypeError, RecursionError):
            return
        if not isinstance(parsed, dict):
            return
        with self._lock:
            changed = False
            for key in ("inventory", "disposal_history", "agent_log"):
                value = parsed.get(key)
                if isinstance(value, list) and value != self._payload[key]:
                    self._payload[key] = value
                    changed = True
            graph = parsed.get("kg_graph")
            if isinstance(graph, dict):
                current = self._payload["kg_graph"]
                for key, kind in (("nodes", list), ("links", list), ("stats", dict)):
                    value = graph.get(key)
                    if isinstance(value, kind) and value != current[key]:
                        current[key] = value
                        changed = True
            mode = parsed.get("mode")
            if not self._mode_topic_seen and isinstance(mode, str) and mode.strip():
                changed |= self._set("_mode", mode.strip())
            self._version += int(changed)

    def _set(self, field, value):
        if getattr(self, field) == value:
            return False
        setattr(self, field, value)
        return True

    def set_mode(self, mode):
        if mode.strip():
            with self._lock:
                self._mode_topic_seen = True
                self._version += int(self._set("_mode", mode.strip()))

    def set_remote_override(self, enabled):
        with self._lock:
            self._version += int(self._set("_remote_override", enabled))

    def set_emergency_stop(self, stop):
        with self._lock:
            self._version += int(self._set("_emergency_stop", stop))

    def record_event(self, action, message):
        with self._lock:
            self._ui_events.append({
                "action": action, "message": message,
                "time": datetime.now(timezone.utc).isoformat(),
            })
            self._version += 1

    def update_node_health(self, node_name, alive, state, message, stamp):
        with self._lock:
            self._health[node_name] = (monotonic(), {
                "node_name": node_name, "alive": alive, "state": state,
                "message": message, "stamp": deepcopy(stamp),
            })
            self._version += 1

    def update_vest_detection(self, detected: bool, confidence: float, source: str = "vision"):
        with self._lock:
            self._vest_status = {"detected": detected, "confidence": confidence, "source": source}
            self._vest_received = monotonic()
            self._version += 1

    def update_voice_state(self, raw: str):
        try:
            payload = json.loads(raw) if isinstance(raw, str) else raw
        except (ValueError, TypeError, RecursionError):
            return
        if not isinstance(payload, dict):
            return
        state = str(payload.get("state", "idle") or "idle").strip().lower()
        if state not in ("idle", "listening", "transcribing", "processing", "done", "empty", "error"):
            state = "idle"
        duration = payload.get("duration_sec", 0.0)
        try:
            duration_val = float(duration) if math.isfinite(float(duration)) else 0.0
        except (TypeError, ValueError):
            duration_val = 0.0
        with self._lock:
            self._voice_state = {
                "state": state,
                "source": str(payload.get("source", "") or ""),
                "text": str(payload.get("text", "") or ""),
                "duration_sec": max(0.0, duration_val),
                "message": str(payload.get("message", "") or ""),
            }
            self._voice_received = monotonic()
            self._version += 1

    def set_remote_request(self, active: bool, item: str = "", message: str = "", stage: str = ""):
        resolved_stage = stage if stage in ("idle", "requested", "approved", "completed") else ("requested" if active else "idle")
        with self._lock:
            self._remote_request_stage = resolved_stage
            self._remote_request = {
                "active": active,
                "item": item if active else "",
                "message": message if active else "",
                "requested_at": datetime.now(timezone.utc).isoformat() if active else "",
            }
            self._version += 1

    def snapshot(self):
        with self._lock:
            now = monotonic()
            health = {}
            for name, (received, status) in self._health.items():
                age = now - received
                health[name] = {
                    **deepcopy(status), "age_sec": age, "stale": age > self._stale_timeout,
                }
            vest_age = now - self._vest_received if self._vest_received is not None else None
            voice = dict(self._voice_state)
            voice_age = now - self._voice_received if self._voice_received is not None else None
            if voice["state"] in ("listening", "transcribing") and voice_age is not None and voice_age > 15.0:
                voice = {"state": "idle", "source": "", "text": "", "duration_sec": 0.0, "message": ""}
            elif voice["state"] == "processing" and voice_age is not None and voice_age > 300.0:
                voice = {"state": "idle", "source": "", "text": "", "duration_sec": 0.0, "message": ""}
            elif voice["state"] in ("done", "empty", "error") and voice_age is not None and voice_age > 4.0:
                voice = {"state": "idle", "source": "", "text": "", "duration_sec": 0.0, "message": ""}
            voice["age_sec"] = voice_age
            orch = health.get("orchestrator")
            emp_rem = None
            emp_task = False
            if (
                not self._remote_override
                and self._mode == "EMPLOYEE"
                and orch
                and not orch.get("stale")
            ):
                msg_str = str(orch.get("message") or "")
                for token in msg_str.split():
                    if token.startswith("rem="):
                        try:
                            val = float(token[4:])
                            if math.isfinite(val):
                                emp_rem = max(0.0, val)
                        except ValueError:
                            pass
                    elif token.startswith("task="):
                        emp_task = token[5:].lower() == "true"
            return {
                "vest_status": {
                    **self._vest_status, "age_sec": vest_age,
                    "live": vest_age is not None and vest_age <= self._stale_timeout,
                },
                "employee_timer": {
                    "remaining_sec": emp_rem,
                    "task_active": emp_task,
                },
                "voice_state": voice,
                "remote_request": dict(self._remote_request),
                "remote_request_stage": self._remote_request_stage,
                **deepcopy(self._payload), "version": self._version,
                "mode": "REMOTE" if self._remote_override else self._mode,
                "remote_override": self._remote_override,
                "emergency_stop": self._emergency_stop,
                "ui_events": deepcopy(list(self._ui_events)), "node_health": health,
            }


@dataclass(frozen=True)
class Frame:
    jpeg: bytes
    timestamp: float
    counter: int
    fps: float


class FrameBuffer:
    CAMERAS = ("realsense", "webcam")
    STALE_SEC = 3.0

    def __init__(self):
        self._lock = RLock()
        self._frames = {}

    def update(self, camera_name, jpeg):
        with self._lock:
            now = monotonic()
            previous = self._frames.get(camera_name)
            counter, fps = 1, 0.0
            if previous:
                counter = previous.counter + 1
                elapsed = now - previous.timestamp
                if 0 < elapsed <= self.STALE_SEC:
                    fps = 1 / elapsed
                    if previous.fps:
                        fps = 0.8 * previous.fps + 0.2 * fps
            self._frames[camera_name] = Frame(bytes(jpeg), now, counter, fps)

    def latest(self, camera_name):
        with self._lock:
            return self._frames.get(camera_name)

    def status(self):
        with self._lock:
            now = monotonic()
            result = {}
            for name in self.CAMERAS:
                frame = self._frames.get(name)
                age = now - frame.timestamp if frame else None
                live = age is not None and age <= self.STALE_SEC
                result[name] = {
                    "live": live, "fps": round(frame.fps, 1) if live else 0.0,
                    "age_sec": age, "counter": frame.counter if frame else 0,
                }
            return result


_ENCODINGS = {
    "rgb8": (3, cv2.COLOR_RGB2BGR), "bgr8": (3, None),
    "rgba8": (4, cv2.COLOR_RGBA2BGR), "bgra8": (4, cv2.COLOR_BGRA2BGR),
    "mono8": (1, None),
}


_STATUS_COLORS_BGR = {
    "NORMAL": (106, 235, 172),
    "EXPIRED": (140, 129, 255),
    "MARKERCONTAMINATED": (70, 130, 255),
    "UNREADABLE": (110, 193, 255),
    "UNJUDGEABLE": (110, 193, 255),
    "NEEDSREORIENTATION": (240, 216, 98),
}


def _format_vlm_tag(status: str, expiration_raw: str) -> str:
    key = status.strip().upper()
    exp = expiration_raw.strip()
    if key == "EXPIRED":
        return f"EXPIRED {exp}".strip()
    if key == "MARKERCONTAMINATED":
        return f"CONTAMINATED {exp}".strip()
    if key == "NORMAL":
        return f"OK {exp}".strip()
    if key in ("UNREADABLE", "UNJUDGEABLE"):
        return "UNREADABLE"
    if key == "NEEDSREORIENTATION":
        return "BACKSIDE"
    return f"{status} {exp}".strip()


def _draw_detection_boxes(image: np.ndarray, boxes: list[dict]) -> np.ndarray:
    canvas = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR) if image.ndim == 2 else image.copy()
    h, w = canvas.shape[:2]
    for box in boxes:
        x1, y1, x2, y2 = box["bbox_px"]
        x1, y1 = max(0, min(w - 1, x1)), max(0, min(h - 1, y1))
        x2, y2 = max(0, min(w - 1, x2)), max(0, min(h - 1, y2))
        if x2 <= x1 or y2 <= y1:
            continue
        status = str(box.get("status", "") or "").strip()
        exp = str(box.get("expiration_raw", "") or "").strip()
        color = _STATUS_COLORS_BGR.get(status.upper(), (106, 235, 172)) if status else (106, 235, 172)
        cv2.rectangle(canvas, (x1, y1), (x2, y2), color, 2)
        conf = box.get("conf")
        label = f"{box['class_name']} {conf * 100:.0f}%" if isinstance(conf, (int, float)) else str(box["class_name"])
        if status:
            tag = _format_vlm_tag(status, exp)
            if tag:
                label = f"{label} | {tag}"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 2)
        ty = max(th + 6, y1)
        cv2.rectangle(canvas, (x1, ty - th - 6), (min(w - 1, x1 + tw + 8), ty), color, -1)
        cv2.putText(canvas, label, (x1 + 4, ty - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (10, 17, 27), 2, cv2.LINE_AA)
    return canvas


def ros_image_to_jpeg(width, height, encoding, data, max_width=640, quality=75, *, step=None, boxes=None):
    if min(width, height, max_width) <= 0 or encoding not in _ENCODINGS:
        return None
    channels, conversion = _ENCODINGS[encoding]
    row_bytes = width * channels
    try:
        pixels = np.frombuffer(data, dtype=np.uint8)
        if step is None:
            step, remainder = divmod(pixels.size, height)
            if remainder:
                return None
        if step < row_bytes or step * height != pixels.size:
            return None
        image = pixels.reshape(height, step)[:, :row_bytes]
        if channels > 1:
            image = image.reshape(height, width, channels)
        if conversion is not None:
            image = cv2.cvtColor(image, conversion)
        if boxes:
            image = _draw_detection_boxes(image, boxes)
        if width > max_width:
            image = cv2.resize(
                image, (max_width, max(1, round(height * max_width / width))),
                interpolation=cv2.INTER_AREA,
            )
        ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, quality])
        return encoded.tobytes() if ok else None
    except (cv2.error, TypeError, ValueError, OverflowError, BufferError):
        return None


def make_placeholder_jpeg(title, subtitle, width=640, height=360):
    image = np.full((height, width, 3), (29, 23, 16), dtype=np.uint8)
    for x in range(0, width, 32):
        cv2.line(image, (x, 0), (x, height), (42, 34, 25), 1)
    for y in range(0, height, 32):
        cv2.line(image, (0, y), (width, y), (42, 34, 25), 1)
    font = cv2.FONT_HERSHEY_SIMPLEX
    cv2.circle(image, (width // 2, int(height * 0.34)), max(2, height // 45), (212, 174, 73), 2)
    for value, scale, baseline, color in (
        (title, 0.85, 0.52, (239, 229, 210)), (subtitle, 0.55, 0.64, (178, 158, 133)),
    ):
        label = value.encode("ascii", "ignore").decode()[:100]
        text_width = cv2.getTextSize(label, font, scale, 1)[0][0]
        scale *= min(1, width * 0.9 / max(1, text_width))
        text_width = cv2.getTextSize(label, font, scale, 1)[0][0]
        cv2.putText(image, label, ((width - text_width) // 2, int(height * baseline)),
                    font, scale, color, 1, cv2.LINE_AA)
    return cv2.imencode(".jpg", image)[1].tobytes()
