import json
import os
from pathlib import Path
from threading import Event, Thread
from time import monotonic

import rclpy
import uvicorn
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, String
from store_interfaces.msg import NodeHealth
from store_interfaces.srv import VerifyRemoteKey

from .core.pointcloud_builder import PointCloudBuffer, extract_joint_angles_rad
from .core.state_store import (
    FrameBuffer,
    StateStore,
    merge_yolo_and_vlm_boxes,
    parse_vest_boxes,
    parse_vest_payload,
    parse_vlm_boxes,
    parse_yolo_boxes,
    ros_image_to_jpeg,
)
from .server import create_app


class WebUiNode(Node):
    def __init__(self):
        super().__init__("web_ui_node")
        self._host = self.declare_parameter("host", "0.0.0.0").value
        self._port = self.declare_parameter("port", 8080).value
        stale_timeout = self.declare_parameter("stale_timeout_sec", 6.0).value
        self._jpeg_quality = self.declare_parameter("jpeg_quality", 75).value
        self._max_width = self.declare_parameter("stream_max_width", 640).value
        heartbeat_period = self.declare_parameter("heartbeat_period_sec", 2.0).value
        allow_vest_sim = bool(self.declare_parameter("allow_vest_simulation", True).value)
        use_https = bool(self.declare_parameter("use_https", False).value)
        ssl_certfile = str(self.declare_parameter("ssl_certfile", "").value).strip()
        ssl_keyfile = str(self.declare_parameter("ssl_keyfile", "").value).strip()
        if use_https and (not ssl_certfile or not ssl_keyfile):
            for base in (Path.cwd(), *Path(__file__).resolve().parents):
                cert_candidate = base / ".certs" / "cert.pem"
                key_candidate = base / ".certs" / "key.pem"
                if cert_candidate.is_file() and key_candidate.is_file():
                    ssl_certfile = str(cert_candidate)
                    ssl_keyfile = str(key_candidate)
                    break
        self._scheme = "https" if (ssl_certfile and ssl_keyfile) else "http"
        self._state = StateStore(stale_timeout)
        self._frames = FrameBuffer()
        self._pointcloud = PointCloudBuffer()
        self._vest_boxes = []
        self._vest_boxes_at = 0.0
        self._yolo_boxes = []
        self._yolo_boxes_at = 0.0
        self._vlm_boxes = []
        self._vlm_boxes_at = 0.0
        self._last_granted_key = os.environ.get("REMOTE_ADMIN_KEY", "")
        self._shutdown = Event()
        self._callbacks = ReentrantCallbackGroup()
        self._text_pub = self.create_publisher(String, "/store/text_cmd", 10)
        self._ptt_pub = self.create_publisher(Bool, "/store/voice/ptt_trigger", 10)
        self._vest_pub = self.create_publisher(String, "/store/vision/vest_detected", 10)
        self._stop_pub = self.create_publisher(Bool, "/store/emergency_stop", 10)
        self._hand_pub = self.create_publisher(String, "/store/remote/hand_cmd", 1)
        self._health_pub = self.create_publisher(NodeHealth, "/store/node_health", 10)
        self._verify_client = self.create_client(
            VerifyRemoteKey, "/store/verify_remote_key", callback_group=self._callbacks,
        )

        override_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        for kind, topic, handler, qos in (
            (String, "/store/ui_snapshot", lambda msg: self._state.update_snapshot(msg.data), 10),
            (String, "/store/voice/state", lambda msg: self._state.update_voice_state(msg.data), 10),
            (String, "/store/vision/vest_detected", self._on_vest_detected, 10),
            (String, "/store/yolo_detections", self._on_yolo_detections, 10),
            (String, "/store/vlm_inspection_debug", self._on_vlm_debug, 10),
            (String, "/store/vision/grasp_3d_markers", lambda msg: self._pointcloud.update_markers(msg.data), 10),
            (String, "/store/world_3d_snapshot", lambda msg: self._pointcloud.update_scanned_world(msg.data), override_qos),
            (NodeHealth, "/store/node_health", self._on_health, 10),
            (String, "/store/mode/state", lambda msg: self._state.set_mode(msg.data), 10),
            (Bool, "/store/mode/remote_override",
             lambda msg: self._state.set_remote_override(msg.data), override_qos),
            (Bool, "/store/emergency_stop", lambda msg: self._state.set_emergency_stop(msg.data), 10),
        ):
            self.create_subscription(kind, topic, handler, qos)
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for name, topic in (
            ("realsense", "/camera/color/image_raw"), ("webcam", "/webcam/image_raw"),
        ):
            self.create_subscription(
                Image, topic, lambda msg, camera=name: self._on_image(camera, msg),
                image_qos, callback_group=MutuallyExclusiveCallbackGroup(),
            )
        self.create_subscription(
            Image,
            "/camera/aligned_depth_to_color/image_raw",
            self._on_depth_image,
            image_qos,
            callback_group=MutuallyExclusiveCallbackGroup(),
        )
        self.create_subscription(
            CameraInfo,
            "/camera/color/camera_info",
            self._on_camera_info,
            image_qos,
            callback_group=self._callbacks,
        )
        for j_topic in ("/dsr01/joint_states", "/joint_states"):
            self.create_subscription(
                JointState,
                j_topic,
                self._on_joint_states,
                image_qos,
                callback_group=self._callbacks,
            )
        for g_topic in ("/onrobot_joint_states", "/gripper_joint_states"):
            self.create_subscription(
                JointState,
                g_topic,
                self._on_gripper_joint_states,
                image_qos,
                callback_group=self._callbacks,
            )
        self.create_timer(heartbeat_period, self._heartbeat, callback_group=self._callbacks)

        app = create_app(
            self._state,
            self,
            self._frames,
            allow_vest_simulation=allow_vest_sim,
            pointcloud_buffer=self._pointcloud,
        )
        uvicorn_kwargs = {
            "host": self._host,
            "port": self._port,
            "log_level": "warning",
            "access_log": False,
            "timeout_graceful_shutdown": 1,
        }
        if self._scheme == "https":
            uvicorn_kwargs["ssl_certfile"] = ssl_certfile
            uvicorn_kwargs["ssl_keyfile"] = ssl_keyfile
        self._server = uvicorn.Server(uvicorn.Config(app, **uvicorn_kwargs))
        self._http_thread = Thread(target=self._run_http, name="store-web-ui", daemon=True)

    def start_http(self):
        self._http_thread.start()

    def _run_http(self):
        try:
            self._server.run()
        except (SystemExit, OSError):
            self.get_logger().error(f"웹 서버를 시작할 수 없습니다 ({self._host}:{self._port}).")

    def stop_http(self):
        self._shutdown.set()
        self._server.should_exit = True
        if self._http_thread.ident is not None:
            self._http_thread.join(timeout=3.0)

    def _heartbeat(self):
        self._health_pub.publish(NodeHealth(
            node_name=self.get_name(), alive=True, state="OK",
            message=f"{self._scheme}={self._host}:{self._port}", stamp=self.get_clock().now().to_msg(),
        ))

    def _on_health(self, msg):
        self._state.update_node_health(msg.node_name, msg.alive, msg.state, msg.message, {
            "sec": msg.stamp.sec, "nanosec": msg.stamp.nanosec,
        })

    def _on_image(self, name, msg):
        now = monotonic()
        if name == "realsense":
            if self._state.remote_override:
                # 원격 담배 판매 시 지연이 전혀 없도록 박스 합성·중복 인코딩 없이 즉시 원본 프레임을 송출한다.
                fast_jpeg = ros_image_to_jpeg(
                    msg.width, msg.height, msg.encoding, msg.data, self._max_width,
                    self._jpeg_quality, step=msg.step, boxes=None,
                )
                if fast_jpeg is not None:
                    self._frames.update("realsense", fast_jpeg)
                    self._frames.update("realsense_customer", fast_jpeg)
                return
            self._pointcloud.update_color_ros(msg.width, msg.height, msg.encoding, msg.data, step=msg.step)
            yolo_boxes = self._yolo_boxes if (now - self._yolo_boxes_at) <= 2.0 else []
            customer_jpeg = ros_image_to_jpeg(
                msg.width, msg.height, msg.encoding, msg.data, self._max_width,
                self._jpeg_quality, step=msg.step, boxes=yolo_boxes or None,
            )
            if customer_jpeg is not None:
                self._frames.update("realsense_customer", customer_jpeg)
            vlm_active = bool(self._vlm_boxes) and (now - self._vlm_boxes_at) <= 45.0
            if vlm_active:
                admin_boxes = merge_yolo_and_vlm_boxes(yolo_boxes, self._vlm_boxes)
                admin_jpeg = ros_image_to_jpeg(
                    msg.width, msg.height, msg.encoding, msg.data, self._max_width,
                    self._jpeg_quality, step=msg.step, boxes=admin_boxes or None,
                )
                if admin_jpeg is not None:
                    self._frames.update("realsense", admin_jpeg)
            elif customer_jpeg is not None:
                self._frames.update("realsense", customer_jpeg)
            return
        boxes = (
            self._vest_boxes
            if (name == "webcam" and not self._state.remote_override and (now - self._vest_boxes_at) <= 1.5)
            else None
        )
        jpeg = ros_image_to_jpeg(
            msg.width, msg.height, msg.encoding, msg.data, self._max_width,
            self._jpeg_quality, step=msg.step, boxes=boxes,
        )
        if jpeg is not None:
            self._frames.update(name, jpeg)

    def _on_vest_detected(self, msg):
        self._state.update_vest_detection(*parse_vest_payload(msg.data))
        self._vest_boxes = parse_vest_boxes(msg.data)
        self._vest_boxes_at = monotonic()

    def _on_yolo_detections(self, msg):
        self._yolo_boxes = parse_yolo_boxes(msg.data)
        self._yolo_boxes_at = monotonic()

    def _on_vlm_debug(self, msg):
        boxes = parse_vlm_boxes(msg.data)
        if boxes:
            self._vlm_boxes = boxes
            self._vlm_boxes_at = monotonic()

    def _on_depth_image(self, msg):
        self._pointcloud.update_depth_ros(msg.width, msg.height, msg.encoding, msg.data, step=msg.step)

    def _on_camera_info(self, msg):
        if len(msg.k) >= 6:
            self._pointcloud.update_intrinsics(msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _on_joint_states(self, msg):
        joints_rad = extract_joint_angles_rad(msg.name, msg.position)
        if joints_rad is not None:
            self._pointcloud.update_joints_rad(joints_rad)
        for name, pos in zip(msg.name, msg.position):
            if "finger_joint" in str(name):
                self._pointcloud.update_finger_rad(float(pos))
                break

    def _on_gripper_joint_states(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if "finger_joint" in str(name):
                self._pointcloud.update_finger_rad(float(pos))
                return
        if msg.position:
            self._pointcloud.update_finger_rad(float(msg.position[0]))

    def publish_ptt_trigger(self):
        self._ptt_pub.publish(Bool(data=True))

    def publish_vest_simulation(self, detected: bool, frames: int = 5) -> bool:
        if not detected:
            # 직원 모드의 5초 미감지 조건을 충족할 때까지 대기하되, 대기 중 새 조끼 감지가 들어오면 중단합니다.
            for _ in range(2):
                view = self._state.snapshot()
                vest = view["vest_status"]
                if view["mode"] != "EMPLOYEE" or not vest["detected"]:
                    break
                delay = max(0.0, 5.0 - (vest["age_sec"] or 0.0))
                if delay <= 0.0:
                    break
                if self._shutdown.wait(timeout=delay):
                    return False
            view = self._state.snapshot()
            vest = view["vest_status"]
            if view["mode"] == "EMPLOYEE" and vest["detected"] and (vest["age_sec"] or 0.0) < 5.0:
                return False
        payload = json.dumps({
            "detected": detected, "confidence": 0.99 if detected else 0.0, "source": "web_ui_sim",
        })
        for index in range(frames):
            if index and self._shutdown.wait(timeout=0.02):
                return False
            self._vest_pub.publish(String(data=payload))
        return True

    def publish_text_cmd(self, text):
        self._text_pub.publish(String(data=text))

    def publish_emergency_stop(self, stop):
        self._stop_pub.publish(Bool(data=stop))

    def publish_hand_cmd(
        self, dx_px, dy_px, dz_px, gripper_closed=None, stop=False, return_home=False, gripper_immediate=False,
    ):
        command = {"dx_px": dx_px, "dy_px": dy_px, "dz_px": dz_px, "stop": stop}
        # 기존 원격 노드는 그리퍼 유지 시 필드 생략을 요구합니다.
        if gripper_closed is not None:
            command["gripper_closed"] = gripper_closed
        if gripper_immediate:
            command["gripper_immediate"] = True
        if return_home:
            command["return_home"] = True
        self._hand_pub.publish(String(data=json.dumps(command, allow_nan=False)))

    def verify_remote_key(self, admin_key, enable_remote):
        if not self._verify_client.service_is_ready():
            return False, "원격 키 검증 서비스가 준비되지 않았습니다."
        effective_key = admin_key or self._last_granted_key or os.environ.get("REMOTE_ADMIN_KEY", "")
        try:
            future = self._verify_client.call_async(
                VerifyRemoteKey.Request(admin_key=effective_key, enable_remote=enable_remote),
            )
            completed = Event()
            future.add_done_callback(lambda _: completed.set())
            if not completed.wait(timeout=3.0):
                self._verify_client.remove_pending_request(future)
                future.cancel()
                return False, "원격 키 검증 응답 시간이 초과되었습니다. 현재 원격 모드 상태를 확인하세요."
            response = future.result()
        except Exception:
            return False, "원격 키 검증 서비스 호출에 실패했습니다."
        if response.granted and effective_key:
            self._last_granted_key = effective_key
        return response.granted, response.reason.replace(effective_key, "****") if effective_key else response.reason

    def deactivate_remote(self):
        effective_key = self._last_granted_key or os.environ.get("REMOTE_ADMIN_KEY", "")
        if not effective_key:
            return False, "저장된 원격 인증 키가 없습니다."
        return self.verify_remote_key(effective_key, False)


def main(args=None):
    rclpy.init(args=args)
    executor = MultiThreadedExecutor(num_threads=4)
    node = None
    try:
        node = WebUiNode()
        executor.add_node(node)
        node.start_http()
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop_http()
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
