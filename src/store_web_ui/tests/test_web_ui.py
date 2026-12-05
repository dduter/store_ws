import asyncio
import importlib
import json
import sys
from datetime import datetime, timedelta
from threading import get_ident
from pathlib import Path
from unittest.mock import Mock

import cv2
import httpx
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from store_web_ui.core import state_store as core
from store_web_ui.server import create_app


class ApiClient:
    def __init__(self, app):
        self.app = app

    def request(self, method, path, **kwargs):
        async def send():
            transport = httpx.ASGITransport(app=self.app)
            async with httpx.AsyncClient(transport=transport, base_url="http://test") as client:
                return await client.request(method, path, **kwargs)

        # 샌드박스에서 asyncio.run의 기본 실행기 종료 대기가 멈출 수 있습니다.
        loop = asyncio.new_event_loop()
        try:
            return loop.run_until_complete(asyncio.wait_for(send(), 2))
        finally:
            loop.close()

    def get(self, path):
        return self.request("GET", path)

    def post(self, path, **kwargs):
        return self.request("POST", path, **kwargs)


@pytest.fixture
def dashboard():
    state = core.StateStore()
    frames = core.FrameBuffer()
    bridge = Mock()
    bridge.verify_remote_key.return_value = (True, "승인되었습니다.")
    app = create_app(state, bridge, frames)
    return ApiClient(app), state, bridge, frames, app


def decode(jpeg):
    return cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)


def test_state_merge_and_isolation():
    state = core.StateStore()
    state.update_snapshot('{"mode":"EMPLOYEE","inventory":[{"track_id":"a"}],"kg_graph":{"nodes":[{"id":"a"}]}}')
    original = state.snapshot()
    for payload in ("{", "[]", '{"inventory":null}', '{"mode":4}', '{"inventory":[1e999]}'):
        state.update_snapshot(payload)
    assert state.snapshot() == original
    state.update_snapshot('{"kg_graph":{"stats":{"catalog_count":1}}}')
    view = state.snapshot()
    assert view["inventory"] == [{"track_id": "a"}]
    assert view["kg_graph"] == {"nodes": [{"id": "a"}], "links": [], "stats": {"catalog_count": 1}}
    view["inventory"].clear()
    assert state.snapshot()["inventory"]
    state.set_mode("CUSTOMER")
    state.update_snapshot('{"mode":"EMPLOYEE"}')
    state.set_remote_override(True)
    assert state.snapshot()["mode"] == "REMOTE"
    state.set_remote_override(False)
    assert state.snapshot()["mode"] == "CUSTOMER"
    assert state.version > original["version"]


def test_stale_health(monkeypatch):
    state = core.StateStore(stale_timeout_sec=6)
    monkeypatch.setattr(core, "monotonic", lambda: 100.0)
    state.update_node_health("test", True, "OK", "정상", {"sec": 9, "nanosec": 0})
    assert state.snapshot()["node_health"]["test"]["stale"] is False
    version = state.version
    monkeypatch.setattr(core, "monotonic", lambda: 106.25)
    health = state.snapshot()["node_health"]["test"]
    assert health["stale"] is True
    assert health["age_sec"] == 6.25
    assert health["stamp"]["sec"] == 9
    assert state.version == version


@pytest.mark.parametrize(("raw", "expected"), [
    (" TRUE ", (True, 1.0, "vision")),
    ("1", (True, 1.0, "vision")),
    ("false", (False, 0.0, "vision")),
    ("0", (False, 0.0, "vision")),
    ('{"detected":true,"confidence":0.99,"source":"web_ui_sim"}', (True, 0.99, "web_ui_sim")),
    ('{"detected":false,"confidence":0}', (False, 0.0, "vision")),
    ('{"detected":"false","confidence":1}', (False, 0.0, "vision")),
    ('{"detected":true,"confidence":NaN}', (True, 0.0, "vision")),
    ('{"detected":true,"confidence":1e999}', (True, 0.0, "vision")),
    ("{", (False, 0.0, "vision")),
    ("[]", (False, 0.0, "vision")),
])
def test_parse_vest_payload(raw, expected):
    assert core.parse_vest_payload(raw) == expected


def test_vest_detection_liveness(monkeypatch):
    state = core.StateStore(stale_timeout_sec=6)
    assert state.snapshot()["vest_status"] == {
        "detected": False, "confidence": 0.0, "source": "", "live": False, "age_sec": None,
    }
    monkeypatch.setattr(core, "monotonic", lambda: 100.0)
    state.update_vest_detection(True, 0.99, "web_ui_sim")
    assert state.version == 1
    assert state.snapshot()["vest_status"] == {
        "detected": True, "confidence": 0.99, "source": "web_ui_sim", "live": True, "age_sec": 0.0,
    }
    monkeypatch.setattr(core, "monotonic", lambda: 106.0)
    assert state.snapshot()["vest_status"]["live"] is True
    monkeypatch.setattr(core, "monotonic", lambda: 106.25)
    vest = state.snapshot()["vest_status"]
    assert vest["live"] is False and vest["age_sec"] == 6.25
    assert state.version == 1
    state.update_vest_detection(False, 0.0)
    assert state.version == 2
    assert state.snapshot()["vest_status"] == {
        "detected": False, "confidence": 0.0, "source": "vision", "live": True, "age_sec": 0.0,
    }


def test_remote_request_state():
    state = core.StateStore()
    empty = {"active": False, "item": "", "message": "", "requested_at": ""}
    assert state.snapshot()["remote_request"] == empty
    state.set_remote_request(True, "담배", "요청")
    request = state.snapshot()["remote_request"]
    assert request == {"active": True, "item": "담배", "message": "요청", "requested_at": request["requested_at"]}
    assert datetime.fromisoformat(request["requested_at"]).utcoffset() == timedelta(0)
    request["item"] = ""
    assert state.snapshot()["remote_request"]["item"] == "담배"
    state.set_remote_request(False, "담배", "요청")
    assert state.version == 2
    assert state.snapshot()["remote_request"] == empty


@pytest.mark.parametrize(("encoding", "pixel", "expected"), [
    ("rgb8", [220, 80, 20], [20, 80, 220]),
    ("bgr8", [20, 80, 220], [20, 80, 220]),
    ("rgba8", [220, 80, 20, 255], [20, 80, 220]),
    ("bgra8", [20, 80, 220, 255], [20, 80, 220]),
    ("mono8", [90], [90, 90, 90]),
])
def test_image_color_stride_and_resize(encoding, pixel, expected):
    row = bytes(pixel * 16 + [255] * 5)
    jpeg = core.ros_image_to_jpeg(16, 8, encoding, row * 8, max_width=8, step=len(row))
    image = decode(jpeg)
    assert image.shape == (4, 8, 3)
    np.testing.assert_allclose(image[2, 3], expected, atol=3)


@pytest.mark.parametrize(("width", "height", "encoding", "size", "step"), [
    (0, 2, "bgr8", 0, 0), (2, -1, "bgr8", 0, 6),
    (2, 2, "unknown", 12, 6), (2, 2, "bgr8", 10, 5),
    (2, 2, "bgr8", 12, 7), (2, 2, "bgr8", 13, None),
])
def test_invalid_image(width, height, encoding, size, step):
    assert core.ros_image_to_jpeg(width, height, encoding, bytes(size), step=step) is None


def test_frame_status(monkeypatch):
    buffer = core.FrameBuffer()
    monkeypatch.setattr(core, "monotonic", lambda: 20)
    buffer.update("webcam", b"one")
    monkeypatch.setattr(core, "monotonic", lambda: 20.125)
    buffer.update("webcam", b"two")
    assert buffer.latest("webcam").jpeg == b"two"
    assert buffer.status()["webcam"] == {"counter": 2, "live": True, "age_sec": 0, "fps": 8}
    monkeypatch.setattr(core, "monotonic", lambda: 24)
    assert buffer.status()["webcam"]["live"] is False


def test_index_static_and_state(dashboard):
    client, state, *_ = dashboard
    html = client.get("/").text
    assert "24시 무인편의점" in html
    assert 'data-vector="0,1,0"' in html and 'data-vector="0,-1,0"' in html
    assert "http://" not in html and "https://" not in html
    for element_id in (
        "view-customer", "view-admin", "customer-command-form", "customer-ptt", "admin-ptt",
        "cigarette-request", "request-dot",
    ):
        assert f'id="{element_id}"' in html
    assert 'id="auto-follow" type="checkbox" checked' in html
    for name in ("app.js", "style.css"):
        assert client.get(f"/static/{name}").status_code == 200
    state.set_mode("EMPLOYEE")
    body = client.get("/api/state").json()
    assert body["mode"] == "EMPLOYEE"
    assert set(body["cameras"]) == {"realsense", "webcam"}


def test_text_and_estop(dashboard):
    client, state, bridge, *_ = dashboard
    assert client.post("/api/text_cmd", json={"text": "  \n "}).status_code == 400
    assert client.post("/api/text_cmd", json={"text": "  빼빼로 하나 줘  "}).json() == {
        "ok": True, "text": "빼빼로 하나 줘",
    }
    bridge.publish_text_cmd.assert_called_once_with("빼빼로 하나 줘")
    assert client.post("/api/emergency_stop", json={"stop": 1}).status_code == 422
    for stop in (True, False):
        assert client.post("/api/emergency_stop", json={"stop": stop}).json() == {
            "ok": True, "emergency_stop": stop,
        }
        bridge.publish_emergency_stop.assert_called_with(stop)
        assert state.snapshot()["emergency_stop"] is stop
    assert [event["action"] for event in state.snapshot()["ui_events"]] == [
        "text_cmd", "emergency_stop", "emergency_stop",
    ]


def test_voice_ptt(dashboard):
    client, state, bridge, *_ = dashboard
    assert client.post("/api/voice/ptt").json() == {"ok": True}
    bridge.publish_ptt_trigger.assert_called_once_with()
    event = state.snapshot()["ui_events"][-1]
    assert (event["action"], event["message"]) == ("voice_ptt", "음성 입력(PTT) 시작 요청")


def test_remote_request_api(dashboard):
    client, state, bridge, *_ = dashboard
    path = "/api/remote_request"
    for invalid in ([], {}, {"active": 1}, {"active": True, "item": 1},
                    {"active": True, "message": None}, {"active": True, "send_text_cmd": "true"}):
        assert client.post(path, json=invalid).status_code == 422
    assert state.version == 0
    bridge.publish_text_cmd.assert_not_called()
    response = client.post(path, json={
        "active": True, "item": "담배", "message": "고객 요청", "send_text_cmd": True,
    }).json()
    request = state.snapshot()["remote_request"]
    assert response == {"ok": True, "remote_request": request}
    assert request["active"] is True and request["message"] == "고객 요청"
    bridge.publish_text_cmd.assert_called_once_with("담배 하나 주세요")
    assert client.post(path, json={"active": False, "send_text_cmd": True}).json() == {
        "ok": True, "remote_request": {"active": False, "item": "", "message": "", "requested_at": ""},
    }
    bridge.publish_text_cmd.assert_called_once()
    assert client.post(path, json={"active": True, "send_text_cmd": True}).json()["remote_request"]["item"] == "담배"
    bridge.publish_text_cmd.assert_called_with("담배 하나 주세요")


def test_vest_simulate_api(dashboard):
    client, state, bridge, *_ = dashboard
    path = "/api/vest_simulate"
    caller = get_ident()
    worker_threads = []
    bridge.publish_vest_simulation.side_effect = lambda detected: worker_threads.append(get_ident())
    for invalid in ({}, {"detected": 1}, {"detected": "true"}):
        assert client.post(path, json=invalid).status_code == 422
    assert state.version == 0
    bridge.publish_vest_simulation.assert_not_called()
    for detected, confidence in ((True, 0.99), (False, 0.0)):
        assert client.post(path, json={"detected": detected}).json() == {"ok": True, "detected": detected}
        bridge.publish_vest_simulation.assert_called_with(detected)
        vest = state.snapshot()["vest_status"]
        assert vest["detected"] is detected and vest["confidence"] == confidence
        assert vest["live"] is True and vest["source"] == "web_ui_sim"
        assert state.snapshot()["ui_events"][-1]["action"] == "vest_sim"
    assert len(worker_threads) == 2 and all(worker != caller for worker in worker_threads)


def test_vest_simulate_disabled_in_production_mode():
    state = core.StateStore()
    frames = core.FrameBuffer()
    bridge = Mock()
    client = ApiClient(create_app(state, bridge, frames, allow_vest_simulation=False))
    assert client.get("/api/state").json()["allow_vest_simulation"] is False
    assert client.post("/api/vest_simulate", json={"detected": True}).status_code == 403
    bridge.publish_vest_simulation.assert_not_called()


def test_remote_verify(dashboard):
    client, state, bridge, *_ = dashboard
    body = {"admin_key": "test-secret", "enable_remote": True}
    resp = client.post("/api/remote/verify", json=body).json()
    assert resp["granted"] is True and resp["reason"] == "승인되었습니다."
    assert isinstance(resp["remote_token"], str) and len(resp["remote_token"]) >= 16
    bridge.verify_remote_key.assert_called_once_with("test-secret", True)
    assert "test-secret" not in str(state.snapshot())
    assert state.snapshot()["remote_override"] is False
    bridge.verify_remote_key.return_value = (False, "거절")
    assert client.post("/api/remote/verify", json=body).json() == {
        "granted": False, "reason": "거절", "remote_token": None,
    }
    assert client.post("/api/remote/verify", json={**body, "enable_remote": "true"}).status_code == 422


def test_hand_cmd(dashboard):
    client, state, bridge, *_ = dashboard
    url = "/api/remote/hand_cmd"
    command = {"dx_px": 20, "dy_px": 0, "dz_px": 0, "stop": False}
    assert client.post(url, json=command).status_code == 409
    state.set_remote_override(True)
    # 관리자 웹 인증 토큰 없이는 원격 조작을 차단합니다.
    assert client.post(url, json=command).status_code == 403
    token = client.post("/api/remote/verify", json={"admin_key": "k", "enable_remote": True}).json()["remote_token"]
    headers = {"X-Remote-Token": token}
    assert client.post(url, json=command, headers={"X-Remote-Token": "wrong"}).status_code == 403
    for invalid in ({"dx_px": "20"}, {"dy_px": True}, {"gripper_closed": 0}, {"stop": "false"}):
        assert client.post(url, json={**command, **invalid}, headers=headers).status_code == 422
    for value in ("NaN", "Infinity", "1e999"):
        response = client.post(url, content=f'{{"dx_px":{value},"dy_px":0,"dz_px":0}}', headers=headers)
        assert response.status_code in (400, 422)
    bridge.publish_hand_cmd.assert_not_called()
    assert client.post(url, json={**command, "gripper_closed": True}, headers=headers).json() == {"ok": True}
    bridge.publish_hand_cmd.assert_called_once_with(20.0, 0.0, 0.0, gripper_closed=True, stop=False)
    state.set_emergency_stop(True)
    assert client.post(url, json=command, headers=headers).status_code == 409
    assert client.post(url, json={**command, "dx_px": 0, "stop": True}, headers=headers).status_code == 200
    bridge.publish_hand_cmd.assert_called_with(0.0, 0.0, 0.0, gripper_closed=None, stop=True)


def test_websocket_initial_changed_and_periodic(dashboard):
    _, state, _, _, app = dashboard
    state.update_node_health("test", True, "OK", "", {})

    async def exercise():
        incoming, outgoing = asyncio.Queue(), asyncio.Queue()
        await incoming.put({"type": "websocket.connect"})
        scope = {
            "type": "websocket", "path": "/ws/state", "root_path": "",
            "scheme": "ws", "headers": [], "query_string": b"", "subprotocols": [],
        }
        task = asyncio.create_task(app(scope, incoming.get, outgoing.put))
        try:
            assert (await asyncio.wait_for(outgoing.get(), 2))["type"] == "websocket.accept"

            async def next_snapshot():
                message = await asyncio.wait_for(outgoing.get(), 2)
                return json.loads(message["text"])

            initial = await next_snapshot()
            assert initial["mode"] == "CUSTOMER"
            state.set_emergency_stop(True)
            updated = await next_snapshot()
            assert updated["version"] > initial["version"]
            assert updated["emergency_stop"] is True
            periodic = await next_snapshot()
            assert periodic["version"] == updated["version"]
            assert periodic["node_health"]["test"]["age_sec"] > updated["node_health"]["test"]["age_sec"]
        finally:
            await incoming.put({"type": "websocket.disconnect", "code": 1000})
            await asyncio.wait_for(task, 2)

    asyncio.run(exercise())


@pytest.mark.parametrize("frame_status", ["idle", "live", "stale"])
def test_mjpeg_stream(dashboard, monkeypatch, frame_status):
    client, _, _, frames, app = dashboard
    assert client.get("/stream/unknown").status_code == 404
    live = core.make_placeholder_jpeg("LIVE", "", width=64, height=36)
    if frame_status != "idle":
        frames.update("realsense", live)
    if frame_status == "stale":
        server = importlib.import_module("store_web_ui.server")
        monkeypatch.setattr(server, "monotonic", lambda: frames.latest("realsense").timestamp + 4)

    async def first_part():
        # 무한 응답을 버퍼링하지 않고 첫 프레임 전송 직후 ASGI 연결을 닫습니다.
        messages = []
        sent_frame = asyncio.Event()

        async def receive():
            await sent_frame.wait()
            return {"type": "http.disconnect"}

        async def send(message):
            messages.append(message)
            if message.get("body"):
                sent_frame.set()

        scope = {
            "type": "http", "asgi": {"version": "3.0", "spec_version": "2.3"},
            "http_version": "1.1", "method": "GET", "path": "/stream/realsense",
            "root_path": "", "query_string": b"", "headers": [],
        }
        await asyncio.wait_for(app(scope, receive, send), timeout=2)
        return messages

    start, part = asyncio.run(first_part())
    assert start["status"] == 200
    assert b"multipart/x-mixed-replace; boundary=frame" == dict(start["headers"])[b"content-type"]
    headers, data = part["body"].split(b"\r\n\r\n", 1)
    assert headers.startswith(b"--frame\r\nContent-Type: image/jpeg")
    assert data.endswith(b"\r\n")
    assert decode(data[:-2]).shape == ((36, 64, 3) if frame_status == "live" else (360, 640, 3))


def test_hand_cmd_websocket(dashboard):
    client, state, bridge, _, app = dashboard
    state.set_remote_override(True)
    token = client.post("/api/remote/verify", json={"admin_key": "k", "enable_remote": True}).json()["remote_token"]

    async def exercise():
        incoming, outgoing = asyncio.Queue(), asyncio.Queue()
        await incoming.put({"type": "websocket.connect"})
        scope = {
            "type": "websocket", "path": "/ws/remote/hand_cmd", "root_path": "",
            "scheme": "ws", "headers": [], "query_string": f"token={token}".encode("ascii"),
            "subprotocols": [],
        }
        task = asyncio.create_task(app(scope, incoming.get, outgoing.put))
        try:
            assert (await asyncio.wait_for(outgoing.get(), 2))["type"] == "websocket.accept"

            await incoming.put({
                "type": "websocket.receive",
                "text": json.dumps({"dx_px": 15, "dy_px": -10, "dz_px": 0, "gripper_closed": False, "stop": False}),
            })
            reply = json.loads((await asyncio.wait_for(outgoing.get(), 2))["text"])
            assert reply == {"ok": True}
            bridge.publish_hand_cmd.assert_called_with(15.0, -10.0, 0.0, gripper_closed=False, stop=False)

            await incoming.put({
                "type": "websocket.receive",
                "text": json.dumps({"token": "wrong", "dx_px": 5, "dy_px": 0, "dz_px": 0, "stop": False}),
            })
            denied = json.loads((await asyncio.wait_for(outgoing.get(), 2))["text"])
            assert denied["ok"] is False and denied["status"] == 403

            await incoming.put({"type": "websocket.receive", "text": "{bad-json"})
            bad = json.loads((await asyncio.wait_for(outgoing.get(), 2))["text"])
            assert bad["ok"] is False and bad["status"] == 400
        finally:
            await incoming.put({"type": "websocket.disconnect", "code": 1000})
            await asyncio.wait_for(task, 2)

    asyncio.run(exercise())
    bridge.publish_hand_cmd.assert_called_with(0.0, 0.0, 0.0, gripper_closed=None, stop=True)


def test_hand_teleop_ui_elements_present(dashboard):
    client, *_ = dashboard
    html = client.get("/").text
    for element_id in (
        "hand-cam-toggle", "hand-video", "hand-canvas", "hand-telemetry",
        "admin-gate", "admin-workspace", "gate-auth-box", "gate-form", "gate-manual-toggle", "admin-lock",
    ):
        assert f'id="{element_id}"' in html
    assert html.index('id="realsense"') < html.index('id="hand-canvas"')


def test_parse_vest_boxes_and_draw_overlay():
    raw = json.dumps({
        "detected": True,
        "confidence": 0.91,
        "boxes": [
            {"class_name": "vest", "conf": 0.91, "bbox_px": [10, 12, 50, 52]},
            {"class_name": "bad", "bbox_px": [1, 2]},
        ],
    })
    boxes = core.parse_vest_boxes(raw)
    assert boxes == [{"class_name": "vest", "conf": 0.91, "bbox_px": [10, 12, 50, 52]}]
    blank = np.zeros((64, 64, 3), dtype=np.uint8)
    jpeg = core.ros_image_to_jpeg(64, 64, "bgr8", blank.tobytes(), boxes=boxes)
    decoded = decode(jpeg)
    assert decoded.shape == (64, 64, 3)
    assert decoded.sum() > 0


def test_yolo_vlm_overlay_and_customer_realsense_ui(dashboard):
    client, *_ = dashboard
    html = client.get("/").text
    assert 'id="customer-realsense"' in html
    assert 'src="/stream/realsense_customer"' in html
    assert 'id="admin-key"' not in html

    yolo_raw = json.dumps({
        "detections": [
            {"class_name": "pepero_almond_front", "conf": 0.95, "bbox_px": [10, 10, 110, 110]},
            {"class_name": "vest", "conf": 0.99, "bbox_px": [0, 0, 20, 20]},
        ]
    })
    vlm_raw = json.dumps({
        "products": [
            {
                "yolo_class": "pepero_almond_front",
                "bbox_px": [12, 12, 108, 108],
                "status": "Expired",
                "expiration_raw": "2024.06.03",
                "disposal_reason": "expired:2024.06.03",
            }
        ]
    })
    yolo_boxes = core.parse_yolo_boxes(yolo_raw)
    vlm_boxes = core.parse_vlm_boxes(vlm_raw)
    assert len(yolo_boxes) == 1 and yolo_boxes[0]["class_name"] == "pepero_almond_front"
    merged = core.merge_yolo_and_vlm_boxes(yolo_boxes, vlm_boxes)
    assert merged[0]["status"] == "Expired" and merged[0]["expiration_raw"] == "2024.06.03"

    blank = np.zeros((160, 240, 3), dtype=np.uint8)
    cust_jpeg = core.ros_image_to_jpeg(240, 160, "bgr8", blank.tobytes(), boxes=yolo_boxes)
    admin_jpeg = core.ros_image_to_jpeg(240, 160, "bgr8", blank.tobytes(), boxes=merged)
    assert cust_jpeg and admin_jpeg and cust_jpeg != admin_jpeg


def test_remote_verify_allows_keyless_toggle(dashboard):
    client, _, bridge, *_ = dashboard
    resp = client.post("/api/remote/verify", json={"enable_remote": True})
    assert resp.status_code == 200
    assert resp.json()["granted"] is True
    bridge.verify_remote_key.assert_called_once_with("", True)


def test_employee_pointcloud_endpoint_and_viewer_panel():
    from store_web_ui.core.pointcloud_builder import PointCloudBuffer, extract_joint_angles_rad

    state = core.StateStore()
    frames = core.FrameBuffer()
    bridge = Mock()
    pc = PointCloudBuffer()
    client = ApiClient(create_app(state, bridge, frames, pointcloud_buffer=pc))

    html = client.get("/").text
    assert 'id="pointcloud-canvas"' in html
    assert 'class="store-vision-grid"' in html
    meshes_resp = client.get("/static/robot_meshes.json")
    assert meshes_resp.status_code == 200
    meshes = meshes_resp.json()
    assert "link_0" in meshes and "rg2_base" in meshes and "rg2_inner_finger" in meshes

    # 초기 상태(Depth 미수신): 3D 로봇 링크 체인 + 매장 설비(폐기상자/구매쇼핑백/진열대) 포함
    init_res = client.get("/api/pointcloud").json()
    assert init_res["ok"] is True
    assert init_res["live_depth"] is False
    assert len(init_res["links_mm"]) == 8
    assert len(init_res["link_frames"]) == 7
    assert "disposal_box" in init_res["zones"] and "checkout_bag" in init_res["zones"]
    assert len(init_res["zones"]["shelves"]) == 3

    # 순서가 뒤섞인 JointState 이름 정렬 + RGB-D 프레임 + 3D 파지 마커 반영 검증
    ordered = extract_joint_angles_rad(
        ["joint_3", "joint_1", "joint_6", "joint_2", "joint_5", "joint_4"],
        [1.57, 0.0, 0.0, 0.0, 1.57, 0.0],
    )
    assert ordered == [0.0, 0.0, 1.57, 0.0, 1.57, 0.0]
    pc.update_joints_rad(ordered)
    pc.update_intrinsics(300.0, 300.0, 60.0, 40.0)
    rgb = np.full((80, 120, 3), (40, 180, 90), dtype=np.uint8)
    depth = np.full((80, 120), 520, dtype=np.uint16)
    pc.update_color_ros(120, 80, "rgb8", rgb.tobytes())
    pc.update_depth_ros(120, 80, "16UC1", depth.tobytes())
    pc.update_markers(json.dumps({
        "markers": [{
            "track_id": "det_0",
            "label": "아몬드 빼빼로",
            "yolo_class": "pepero_almond_front",
            "is_backside": False,
            "depth_layer": 2,
            "pose_mm": [260.0, -470.0, -34.0, 0.0],
            "dims_mm": [88.0, 162.0, 23.0],
            "grasp_point_mm": [260.0, -470.0, -34.0],
        }]
    }))

    live_res = client.get("/api/pointcloud").json()
    assert live_res["live_depth"] is True
    assert live_res["live_joints"] is True
    assert live_res["count"] > 0
    assert len(live_res["pts_b64"]) > 0
    assert len(live_res["markers"]) == 1
    assert live_res["markers"][0]["depth_layer"] == 2


def test_employee_expiry_auto_reload_and_handcam_toggle_ui(dashboard):
    client, state, *_ = dashboard
    html = client.get("/").text
    assert '<button id="hand-cam-toggle" type="button">' in html
    assert 'id="employee-expiry-banner"' in html
    assert 'id="vest-pip-img"' in html
    assert 'id="vest-pip-video"' in html
    assert 'id="remote-toggle-btn"' in html
    assert 'id="realsense-fullscreen-btn"' in html
    assert 'id="admin-mode-remote"' not in html
    assert 'class="remote-ar-stage"' in html
    assert 'class="remote-guide-list"' in html
    assert "폐기 박스 전달해줘" not in html
    js = client.get("/static/app.js").text
    assert "triggerVestGateReload" in js
    assert "renderEmployeeExpiryAlarm" in js
    assert "formatCustomerProgress" in js
    assert "yaw: Math.PI * 1.5" in js
    assert "ctx.clearRect(0, 0, width, height)" in js
    assert 'sessionStorage.setItem("reloadToVestGate", "1")' in js
    assert "location.reload()" in js

    state.set_mode("EMPLOYEE")
    state.update_node_health("orchestrator", True, "OK", "mode=EMPLOYEE rem=24.5 task=false", {"sec": 1, "nanosec": 0})
    snap = client.get("/api/state").json()
    assert snap["employee_timer"] == {"remaining_sec": 24.5, "task_active": False}

    pc_init = client.get("/api/pointcloud").json()
    ib = pc_init["zones"]["inbound_box"]
    disp = pc_init["zones"]["disposal_box"]
    assert abs((disp["x_range"][1] - disp["x_range"][0]) - (ib["x_range"][1] - ib["x_range"][0])) <= 0.2
    assert disp["y_range"] == ib["y_range"]
    # 기본 초기 로봇팔 자세가 홈자세(TCP X≈367mm, Y≈0mm)인지 검증
    tcp_pt = pc_init["links_mm"][-1]
    assert 340.0 <= tcp_pt[0] <= 410.0 and abs(tcp_pt[1]) <= 20.0
    assert "remote_safety" in pc_init["zones"]
    assert 'id="verify-cam-box"' in html and 'id="approve-remote-request"' in html
    assert 'id="pc-toggle-restricted"' in html

    # 담배 요청 -> 승인 -> 판매완료(/api/remote/complete_sale) 상태 전이 검증
    client.post("/api/remote_request", json={"active": True, "stage": "requested", "item": "담배", "message": "요청"})
    assert "const remoteOk = await setRemoteModeForTab(true);" in js

    # 3D 뷰어 캐시가 동일 개수의 마커 좌표 변경을 즉시 반영하는지 검증
    import json as _json
    from store_web_ui.core.pointcloud_builder import PointCloudBuffer
    pc_builder = PointCloudBuffer()
    pc_builder.update_markers(_json.dumps({"markers": [{
        "track_id": "det_1", "pose_mm": [200.0, -450.0, -50.0, 0.0], "grasp_point_mm": [200.0, -450.0, -50.0],
    }]}))
    p1 = pc_builder.build_payload()
    assert p1["markers"][0]["track_id"] == "det_1" and p1["markers"][0]["grasp_point_mm"][0] == 200.0
    pc_builder.update_markers(_json.dumps({"markers": [{
        "track_id": "det_2", "pose_mm": [300.0, -460.0, -40.0, 0.0], "grasp_point_mm": [300.0, -460.0, -40.0],
    }]}))
    p2 = pc_builder.build_payload()
    assert p2["markers"][0]["track_id"] == "det_2" and p2["markers"][0]["grasp_point_mm"][0] == 300.0
    assert client.get("/api/state").json()["remote_request_stage"] == "requested"
    client.post("/api/remote_request", json={"active": True, "stage": "approved", "item": "담배", "message": "승인"})
    assert client.get("/api/state").json()["remote_request_stage"] == "approved"
    r3 = client.post("/api/remote/complete_sale", json={}).json()
    assert r3["ok"] is True and r3["remote_request"]["active"] is False and r3["remote_request_stage"] == "completed"


def test_customer_scanned_pointcloud_viewer_and_api_source():
    from store_web_ui.core.pointcloud_builder import PointCloudBuffer

    state = core.StateStore()
    frames = core.FrameBuffer()
    bridge = Mock()
    pc = PointCloudBuffer()
    client = ApiClient(create_app(state, bridge, frames, pointcloud_buffer=pc))

    html = client.get("/").text
    assert 'id="customer-pointcloud-canvas"' in html
    assert 'id="customer-pointcloud-status"' in html
    assert 'class="customer-vision-grid"' in html

    # 스캔 전 auto 요청은 live depth 미수신 시 none 반환
    before = client.get("/api/pointcloud?source=auto").json()
    assert before["has_scan"] is False
    assert before["point_source"] == "none"

    # /store/world_3d_snapshot 스캔 누적 포인트 클라우드 반영 검증
    pc.update_scanned_world(json.dumps({
        "version": 1,
        "zone": "inbound",
        "view_count": 3,
        "total_points": 2,
        "points": [
            [210.0, -470.0, -52.0, 220, 40, 30],
            [230.0, -455.0, -10.0, 30, 180, 90],
        ],
        "objects": [{
            "id": "obj_0",
            "class_name": "drink_lying",
            "label": "토마토주스",
            "center": [220.0, -460.0, -32.0],
            "dims": [63.0, 208.0, 63.0],
            "depth_layer": 2,
        }],
    }))

    scan_res = client.get("/api/pointcloud?source=scan").json()
    assert scan_res["has_scan"] is True
    assert scan_res["point_source"] == "scan"
    assert scan_res["count"] == 2
    assert scan_res["scan_zone"] == "inbound"
    assert scan_res["scan_views"] == 3
    assert len(scan_res["pts_b64"]) > 0
    assert scan_res["markers"][0]["label"] == "토마토주스"

    auto_res = client.get("/api/pointcloud?source=auto").json()
    assert auto_res["point_source"] == "scan"
    assert auto_res["count"] == 2

    # 직원 모드 live 기본 요청은 여전히 live 상태 유지
    live_res = client.get("/api/pointcloud").json()
    assert live_res["point_source"] == "none"
    assert live_res["has_scan"] is True


def test_pointcloud_hides_detected_product_cuboids():
    state = core.StateStore()
    frames = core.FrameBuffer()
    bridge = Mock()
    client = ApiClient(create_app(state, bridge, frames))

    js = client.get("/static/app.js").text
    assert "orientedBoxCorners" not in js
    marker_block = js.split("for (const m of pcMarkers)", 1)[1].split("// 5)", 1)[0]
    assert "drawBoxWireframe" not in marker_block
    assert "drawLine3D" in marker_block
    assert "lblPt" in marker_block
    assert "drawBoxWireframe" in js  # 입고상자·진열대 설비 와이어프레임은 유지
