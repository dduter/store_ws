"""매장 전체 의사결정 두뇌 ROS 2 오케스트레이터 노드."""

from __future__ import annotations

import json
from pathlib import Path
import threading
import time
from typing import Any

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from store_interfaces.action import ExecuteRobotTask
from store_interfaces.msg import NodeHealth
from store_interfaces.srv import ScanWorkspace
from store_llm_agent.core.action_domain import ActionDomain, RobotActionStep
from store_llm_agent.core.kg_manager import KGManager
from store_llm_agent.core.llm_parser import LLMParser
from store_llm_agent.core.mode_fsm import ModeFSM
from store_llm_agent.core.paths import find_workspace_root
from store_llm_agent.core.voice_tts import SpeechTTS
from store_llm_agent.core.pipeline_engine import (
    StorePipelineEngine,
    load_buffer_slots,
    load_display_tiers,
    load_flip_zone,
    load_zone_bounds,
)
from store_llm_agent.core.scene_explorer import SceneExplorer
from store_llm_agent.core.symbolic_planner import SymbolicPlanner
from store_llm_agent.core.task_formalizer import TaskFormalizer

WS_ROOT = find_workspace_root(__file__)


def parse_text_payload(raw: str, default_source: str) -> tuple[str, str]:
    """단순 문자열 또는 JSON({"text": "...", "source": "..."})을 모두 파싱한다."""
    stripped = (raw or "").strip()
    if stripped.startswith("{"):
        try:
            data = json.loads(stripped)
            if isinstance(data, dict) and "text" in data:
                return str(data["text"]).strip(), str(data.get("source", default_source))
        except json.JSONDecodeError:
            pass
    return stripped, default_source


def parse_vest_payload(raw: str) -> tuple[bool, float]:
    """/store/vision/vest_detected 페이로드(JSON 또는 'true'/'false')를 파싱한다."""
    stripped = (raw or "").strip()
    if stripped.startswith("{"):
        try:
            data = json.loads(stripped)
            if isinstance(data, dict):
                raw_det = data.get("detected", data.get("vest_detected", False))
                raw_conf = data.get("confidence", data.get("conf", data.get("max_conf", 0.0)))
                return bool(raw_det), float(0.0 if raw_conf is None else raw_conf)
        except (json.JSONDecodeError, ValueError, TypeError):
            return False, 0.0
    lowered = stripped.lower()
    if lowered in ("true", "1", "yes"):
        return True, 1.0
    return False, 0.0


class OrchestratorNode(Node):
    """ModeFSM + KGManager + LLMParser + RuleValidator + InboundPlanner 통합 ROS 2 노드."""

    def __init__(self) -> None:
        super().__init__("orchestrator")
        self._cb_group = ReentrantCallbackGroup()

        self.declare_parameter("ontology_path", str(WS_ROOT / "config" / "ontology" / "store_ontology.ttl"))
        self.declare_parameter("catalog_path", str(WS_ROOT / "config" / "products_catalog.yaml"))
        self.declare_parameter("zones_path", str(WS_ROOT / "config" / "workspace_zones.yaml"))
        self.declare_parameter("scan_timeout_sec", 45.0)
        self.declare_parameter("action_timeout_sec", 90.0)
        self.declare_parameter("enable_front_scan", True)
        self.declare_parameter("enable_closeup_inspect", True)
        self.declare_parameter("run_vlm_inspection", True)
        self.declare_parameter("enable_tts", True)
        self.declare_parameter("inbound_flip_zone_trial", False)
        self.declare_parameter("employee_timeout_sec", 5.0)
        self.declare_parameter("auto_global_scan_on_boot", True)
        self.declare_parameter("auto_global_scan_delay_sec", 2.0)

        ont_path = self.get_parameter("ontology_path").get_parameter_value().string_value
        cat_path = self.get_parameter("catalog_path").get_parameter_value().string_value
        zones_path = self.get_parameter("zones_path").get_parameter_value().string_value
        self._scan_timeout = self.get_parameter("scan_timeout_sec").get_parameter_value().double_value
        self._action_timeout = self.get_parameter("action_timeout_sec").get_parameter_value().double_value
        self._run_vlm_inspection = self.get_parameter("run_vlm_inspection").get_parameter_value().bool_value
        self._enable_tts = self.get_parameter("enable_tts").get_parameter_value().bool_value
        self._tts = SpeechTTS() if self._enable_tts else None

        self._kg = KGManager()
        self._kg.load_initial_graph(ont_path, cat_path, zones_yaml=zones_path)
        self._fsm = ModeFSM(
            required_vest_frames=1,
            vest_conf_threshold=0.30,
            employee_timeout_sec=self.get_parameter("employee_timeout_sec").value,
        )
        self._parser = LLMParser()
        display_tiers = load_display_tiers(zones_path)
        self._formalizer = TaskFormalizer()
        self._domain = ActionDomain(
            display_tiers=display_tiers,
            buffer_slots=load_buffer_slots(zones_path),
            zone_bounds=load_zone_bounds(zones_path),
            flip_zone=load_flip_zone(zones_path),
        )
        self._planner = SymbolicPlanner()
        self._scene_explorer = SceneExplorer()

        self._engine = StorePipelineEngine(
            kg_manager=self._kg,
            mode_fsm=self._fsm,
            llm_parser=self._parser,
            task_formalizer=self._formalizer,
            action_domain=self._domain,
            symbolic_planner=self._planner,
            scan_fn=self._call_scan_workspace,
            execute_action_fn=self._call_execute_robot_task,
            inbound_flip_zone_trial=self.get_parameter("inbound_flip_zone_trial").value,
            display_tiers=display_tiers,
            scene_explorer=self._scene_explorer,
            enable_front_scan=self.get_parameter("enable_front_scan").get_parameter_value().bool_value,
            enable_closeup_inspect=self.get_parameter("enable_closeup_inspect").get_parameter_value().bool_value,
        )

        self._cmd_lock = threading.Lock()
        self._active_goal_handle: Any = None
        self._emergency_stopped = False
        self._last_busy_tts_ts = 0.0
        self._auto_global_scan_on_boot = bool(
            self.get_parameter("auto_global_scan_on_boot").get_parameter_value().bool_value
        )
        self._auto_global_scan_delay_sec = max(
            0.0, float(self.get_parameter("auto_global_scan_delay_sec").get_parameter_value().double_value)
        )
        self._boot_scan_started = False
        self._boot_scan_done = False
        self._world_snapshot_seen = False

        # Publishers
        self._pub_mode = self.create_publisher(String, "/store/mode/state", 10)
        self._pub_ui = self.create_publisher(String, "/store/ui_snapshot", 10)
        self._pub_voice_state = self.create_publisher(String, "/store/voice/state", 10)
        self._pub_health = self.create_publisher(NodeHealth, "/store/node_health", 10)

        # Subscriptions
        self.create_subscription(
            String, "/store/voice/transcript", self._on_voice_cmd, 10, callback_group=self._cb_group
        )
        self.create_subscription(
            String, "/store/text_cmd", self._on_text_cmd, 10, callback_group=self._cb_group
        )
        self.create_subscription(
            String, "/store/vision/vest_detected", self._on_vest_detected, 10, callback_group=self._cb_group
        )
        self.create_subscription(
            Bool, "/store/emergency_stop", self._on_emergency_stop, 10, callback_group=self._cb_group
        )
        remote_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            Bool, "/store/mode/remote_override", self._on_remote_override, remote_qos, callback_group=self._cb_group
        )
        self.create_subscription(
            String, "/store/world_3d_snapshot", self._on_world_snapshot, remote_qos, callback_group=self._cb_group
        )

        # Service & Action Clients
        self._scan_client = self.create_client(
            ScanWorkspace, "/store/scan_workspace", callback_group=self._cb_group
        )
        self._robot_client = ActionClient(
            self, ExecuteRobotTask, "/store/execute_robot_task", callback_group=self._cb_group
        )

        self._boot_scan_timer = (
            self.create_timer(1.0, self._check_boot_global_scan, callback_group=self._cb_group)
            if self._auto_global_scan_on_boot
            else None
        )
        self.create_timer(1.0, self._publish_health, callback_group=self._cb_group)
        self._publish_mode()
        self._publish_ui_snapshot()
        self.get_logger().info("orchestrator 노드 초기화 완료")

    def _on_world_snapshot(self, msg: String) -> None:
        if msg.data:
            self._world_snapshot_seen = True

    def _check_boot_global_scan(self) -> None:
        if (
            not self._auto_global_scan_on_boot
            or self._boot_scan_started
            or self._boot_scan_done
            or self._world_snapshot_seen
        ):
            if self._boot_scan_timer is not None and (self._boot_scan_done or self._world_snapshot_seen):
                self._boot_scan_timer.cancel()
            return
        if self._emergency_stopped or self._fsm.mode == "REMOTE":
            return
        if not (self._scan_client.service_is_ready() and self._robot_client.server_is_ready()):
            return
        self._boot_scan_started = True
        if self._boot_scan_timer is not None:
            self._boot_scan_timer.cancel()
        threading.Thread(target=self._run_boot_global_scan, name="boot-global-scan", daemon=True).start()

    def _run_boot_global_scan(self) -> None:
        try:
            if self._auto_global_scan_delay_sec > 0.0:
                time.sleep(self._auto_global_scan_delay_sec)
            if self._emergency_stopped or self._fsm.mode == "REMOTE" or self._world_snapshot_seen:
                self._boot_scan_done = True
                return
            if not self._cmd_lock.acquire(blocking=False):
                self.get_logger().info("[BOOT_GLOBAL_SCAN] 사용자 작업이 선행 실행되어 초기 전체 스캔을 건너뜁니다.")
                self._boot_scan_done = True
                return
            try:
                self.get_logger().info("[BOOT_GLOBAL_SCAN] 초기 UI 3D 월드 구축용 1회 전체 스캔(home -> scan_global_pose -> home)을 시작합니다.")
                for step in (
                    RobotActionStep(action_type="home", reason="초기 전체 스캔 전 홈 위치 이동"),
                    RobotActionStep(action_type="scan_global_pose", reason="UI 포인트 클라우드 전체 월드 1회 스캔"),
                    RobotActionStep(action_type="home", reason="초기 전체 스캔 완료 후 홈 복귀"),
                ):
                    if self._emergency_stopped or self._fsm.mode == "REMOTE":
                        break
                    ok, msg = self._call_execute_robot_task(step)
                    if not ok:
                        self.get_logger().warning(f"[BOOT_GLOBAL_SCAN] {step.action_type} 중단/실패: {msg}")
                        break
                else:
                    self.get_logger().info("[BOOT_GLOBAL_SCAN] 초기 전체 3D 스캔 완료 (/store/world_3d_snapshot 갱신됨)")
            finally:
                self._boot_scan_done = True
                self._cmd_lock.release()
                self._publish_ui_snapshot()
        except Exception as exc:
            self._boot_scan_done = True
            self.get_logger().warning(f"[BOOT_GLOBAL_SCAN] 실행 중 예외: {exc}")

    def _publish_mode(self) -> None:
        msg = String()
        msg.data = self._fsm.mode
        self._pub_mode.publish(msg)

    def _publish_ui_snapshot(self) -> None:
        msg = String()
        msg.data = json.dumps(self._engine.build_ui_snapshot(), ensure_ascii=False)
        self._pub_ui.publish(msg)

    def _publish_health(self) -> None:
        prev_mode = self._fsm.mode
        new_mode = self._fsm.check_employee_timeout()
        if new_mode != prev_mode:
            self.get_logger().info(f"모드 자동 전환(유휴 만료): {prev_mode} -> {new_mode}")
            if new_mode == "CUSTOMER" and self._tts is not None:
                self._tts.speak_async("직원 모드가 만료되어 직원 인증 대기 상태로 전환되었습니다.")
            self._publish_mode()
            self._publish_ui_snapshot()
        rem = self._fsm.employee_remaining_sec()
        if (
            rem is not None
            and not self._fsm.task_active
            and 0.0 < rem <= 30.0
            and self._fsm.employee_timeout_sec >= 30.0
            and not self._fsm._expiry_warned
        ):
            self._fsm._expiry_warned = True
            warn_msg = f"직원 모드 만료 {int(round(rem))}초 전입니다. 연장하려면 카메라에 조끼를 비춰 주세요."
            self.get_logger().info(f"[직원 만료 사전 알림] {warn_msg}")
            if self._tts is not None:
                self._tts.speak_async(warn_msg)
        msg = NodeHealth()
        msg.node_name = "orchestrator"
        msg.alive = True
        msg.state = "WARN" if self._emergency_stopped else "OK"
        extra = f" rem={rem:.1f} task={'true' if self._fsm.task_active else 'false'}" if rem is not None else ""
        msg.message = f"mode={self._fsm.mode}{extra}"
        msg.stamp = self.get_clock().now().to_msg()
        self._pub_health.publish(msg)

    def _cancel_active_goal(self, reason: str) -> None:
        handle = self._active_goal_handle
        if handle is not None:
            self.get_logger().warn(f"진행 중인 로봇 Action 취소 요청: {reason}")
            handle.cancel_goal_async()
            self._active_goal_handle = None

    def _on_emergency_stop(self, msg: Bool) -> None:
        self._emergency_stopped = bool(msg.data)
        if self._emergency_stopped:
            self._cancel_active_goal("emergency_stop")

    def _on_remote_override(self, msg: Bool) -> None:
        prev_mode = self._fsm.mode
        if msg.data:
            self._fsm.enter_remote()
            self._cancel_active_goal("REMOTE 모드 진입")
        else:
            self._fsm.exit_remote()
        if self._fsm.mode != prev_mode and self._tts is not None:
            if self._fsm.mode == "REMOTE":
                self._tts.speak_async("원격 손 제어 모드가 시작되었습니다.")
            else:
                self._tts.speak_async("원격 제어 모드를 종료합니다.")
        self._publish_mode()
        self._publish_ui_snapshot()

    def _on_vest_detected(self, msg: String) -> None:
        prev_mode = self._fsm.mode
        detected, conf = parse_vest_payload(msg.data)
        # CLI/수동 발행(source != "vision")으로 detected=true가 들어오면 웹캠 false 프레임 간섭 없이 즉시 전환합니다.
        is_vision_stream = '"source"' in (msg.data or "") and '"vision"' in (msg.data or "")
        if detected and conf >= self._fsm.vest_conf_threshold and not is_vision_stream:
            new_mode = self._fsm.set_employee_mode(True)
        else:
            new_mode = self._fsm.update_vest_detection(detected, conf)
        if new_mode != prev_mode:
            self.get_logger().info(f"모드 자동 전환: {prev_mode} -> {new_mode}")
            if new_mode == "EMPLOYEE":
                notice = self._engine.consume_employee_disposal_notice()
                if notice:
                    self.get_logger().info(f"[직원 전환 폐기 안내] {notice}")
                    if self._tts is not None:
                        self._tts.speak_async(f"직원 모드로 전환되었습니다. {notice}")
                elif self._tts is not None:
                    self._tts.speak_async("직원 조끼가 인증되어 직원 모드로 전환되었습니다.")
            elif new_mode == "CUSTOMER" and self._tts is not None:
                self._tts.speak_async("직원 모드가 만료되어 직원 인증 대기 상태로 전환되었습니다.")
            self._publish_mode()
            self._publish_ui_snapshot()

    def _on_voice_cmd(self, msg: String) -> None:
        text, src = parse_text_payload(msg.data, default_source="voice")
        self._dispatch_command(text, src)

    def _on_text_cmd(self, msg: String) -> None:
        text, src = parse_text_payload(msg.data, default_source="text")
        self._dispatch_command(text, src)

    def _publish_voice_state(self, state: str, *, source: str = "", text: str = "", message: str = "") -> None:
        if not hasattr(self, "_pub_voice_state") or self._pub_voice_state is None:
            return
        msg = String()
        msg.data = json.dumps(
            {"state": state, "source": source, "text": text, "duration_sec": 0.0, "message": message},
            ensure_ascii=False,
        )
        self._pub_voice_state.publish(msg)

    def _dispatch_command(self, text: str, source: str) -> None:
        if not text:
            return
        if self._emergency_stopped:
            self.get_logger().warn("비상정지 상태이므로 명령을 무시합니다.")
            self._publish_voice_state("error", source=source, text=text, message="비상정지 상태입니다. 해제 후 다시 말씀해 주세요.")
            return
        if not self._cmd_lock.acquire(blocking=False):
            busy_msg = f"현재 이전 작업을 진행 중이므로 새 명령('{text}')을 건너뜁니다. 완료 후 다시 말씀해 주세요."
            self.get_logger().warn(busy_msg)
            if hasattr(self._engine, "_agent_logs"):
                self._engine._agent_logs.append(f"[BUSY] {busy_msg}")
            self._publish_ui_snapshot()
            now = time.monotonic()
            if self._tts is not None and (now - self._last_busy_tts_ts) >= 3.0:
                self._last_busy_tts_ts = now
                self._tts.speak_async("현재 이전 작업을 진행 중입니다. 완료 후 다시 말씀해 주세요.")
            return
        started_in_employee = self._fsm.mode == "EMPLOYEE"
        if started_in_employee:
            # 만료 직전에 지시된 직원 명령(폐기·입고·검수 등)이 LLM 의도 파싱 도중 만료로 끊기지 않도록 즉시 보호한다.
            self._fsm.set_task_active(True)
        try:
            self._publish_voice_state("processing", source=source, text=text)
            if self._tts is not None and "담배" not in text:
                low_txt = text.replace(" ", "")
                if any(k in low_txt for k in ("입고", "정리")):
                    self._tts.speak_async("네, 입고 상품 정리를 시작합니다.")
                elif any(k in low_txt for k in ("폐기", "유통기한", "검수", "검사")):
                    self._tts.speak_async("네, 매대 검수 및 폐기 확인을 시작합니다.")
                elif any(k in low_txt for k in ("빼빼로", "포스틱", "토마토", "주스", "음료", "과자", "줘", "주세요", "주문")):
                    self._tts.speak_async("네, 요청하신 상품을 확인하고 준비하겠습니다.")
            if started_in_employee and hasattr(self._engine, "kg") and not self._engine.kg.has_observed_display():
                self._ensure_display_ontology_synced()
            trace = self._engine.handle_command(text, source=source)
            self.get_logger().info(
                f"명령 처리 종료: success={trace.success}, actions={[a.action_type for a in trace.executed_actions]}, msg={trace.message}"
            )
            if self._tts is not None and trace.message:
                self._tts.speak_async(trace.message)
            self._publish_voice_state("done", source=source, text=text, message=str(trace.message or ""))
            self._publish_mode()
            self._publish_ui_snapshot()
        except Exception as exc:
            self._publish_voice_state("error", source=source, text=text, message=str(exc))
            raise
        finally:
            if started_in_employee or self._fsm.task_active:
                self._fsm.set_task_active(False)
            self._cmd_lock.release()

    def _call_scan_workspace(self, zone: str, run_vlm: bool) -> tuple[bool, str, list[Any], list[Any]]:
        if not self._scan_client.wait_for_service(timeout_sec=3.0):
            return False, "ScanWorkspace 서비스 서버를 찾을 수 없습니다.", [], []

        req = ScanWorkspace.Request()
        req.zone = zone
        req.run_vlm_inspection = bool(run_vlm and self._run_vlm_inspection)

        done_evt = threading.Event()
        future = self._scan_client.call_async(req)
        future.add_done_callback(lambda _: done_evt.set())
        if not done_evt.wait(timeout=self._scan_timeout):
            return False, "ScanWorkspace 응답 타임아웃", [], []

        resp = future.result()
        if resp is None:
            return False, "ScanWorkspace 빈 응답", [], []
        return bool(resp.success), str(resp.error_code), list(resp.products), list(resp.containers)

    def _sync_ontology_from_global_scan(self) -> bool:
        ok, err, products, containers = self._call_scan_workspace("global_cached", False)
        if not ok:
            self.get_logger().warning(f"[GLOBAL_SCAN_KG] 전체 스캔 온톨로지 동기화 실패: {err}")
            return False
        self._engine.kg.sync_from_scan(products, containers, observed_zone="all")
        self._engine._last_products = list(products)
        self._engine._last_containers = list(containers)
        self.get_logger().info(
            f"[GLOBAL_SCAN_KG] 전체 스캔 온톨로지 동기화 완료 (상품 {len(products)}개, 컨테이너 {len(containers)}개)"
        )
        self._publish_ui_snapshot()
        return True

    def _ensure_display_ontology_synced(self) -> bool:
        if not (self._scan_client.service_is_ready() and self._robot_client.server_is_ready()):
            return False
        ok, err = self._call_execute_robot_task(
            RobotActionStep(action_type="scan_pose", reason="기존 진열대 점유 상태 확인용 선행 스캔")
        )
        if not ok:
            self.get_logger().warning(f"[DISPLAY_SYNC_PRE] scan_pose 이동 실패: {err}")
            return False
        s_ok, s_err, products, containers = self._call_scan_workspace("display", False)
        if not s_ok:
            self.get_logger().warning(f"[DISPLAY_SYNC_PRE] ScanWorkspace(display) 실패: {s_err}")
            return False
        self._engine.kg.sync_from_scan(products, containers, observed_zone="display")
        self._engine._last_products = list(products)
        self._engine._last_containers = list(containers)
        self.get_logger().info(
            f"[DISPLAY_SYNC_PRE] 진열대 점유 상태 선행 동기화 완료 (상품 {len(products)}개)"
        )
        self._publish_ui_snapshot()
        return True

    def _call_execute_robot_task(self, step: RobotActionStep) -> tuple[bool, str]:
        if self._emergency_stopped or self._fsm.mode == "REMOTE":
            return False, "CANCELED"
        if not self._robot_client.wait_for_server(timeout_sec=3.0):
            return False, "ExecuteRobotTask 액션 서버를 찾을 수 없습니다."

        self.get_logger().info(f"로봇 단계 {step.action_type} | {step.reason}")
        goal = ExecuteRobotTask.Goal()
        goal.action_type = step.action_type
        goal.target_pose = [float(v) for v in step.target_pose[:4]]
        goal.dest_pose = [float(v) for v in step.dest_pose[:4]]
        goal.product_category = step.product_category
        goal.grasp_width_mm = float(step.grasp_width_mm)
        goal.grasp_force_n = float(step.grasp_force_n)
        gp = getattr(step, "grasp_point_base", None) or [0.0, 0.0, 0.0, 0.0]
        goal.grasp_point_base = [float(v) for v in list(gp)[:4]]
        av = getattr(step, "approach_vec", None) or [0.0, 0.0, 0.0]
        goal.approach_vec = [float(v) for v in list(av)[:3]]

        goal_evt = threading.Event()
        timed_out = threading.Event()
        send_future = self._robot_client.send_goal_async(goal)

        def _on_goal_sent(fut):
            goal_evt.set()
            if timed_out.is_set():
                try:
                    late_handle = fut.result()
                    if late_handle is not None and late_handle.accepted:
                        self.get_logger().warning("[GOAL_LATE_CANCEL] 수락 타임아웃 후 늦게 수락된 로봇 Goal 즉시 취소")
                        late_handle.cancel_goal_async()
                except Exception:
                    pass

        send_future.add_done_callback(_on_goal_sent)
        if not goal_evt.wait(timeout=5.0):
            timed_out.set()
            if send_future.done():
                _on_goal_sent(send_future)
            return False, "Action Goal 수락 타임아웃"

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return False, "Action Goal 거절됨"

        self._active_goal_handle = goal_handle
        res_evt = threading.Event()
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(lambda _: res_evt.set())
        finished = res_evt.wait(timeout=self._action_timeout)
        self._active_goal_handle = None

        if not finished:
            goal_handle.cancel_goal_async()
            return False, "Action 실행 타임아웃"

        wrapped = res_future.result()
        if wrapped is None:
            return False, "Action 결과 누락"
        res = wrapped.result
        if res.stopped_for_safety or not res.success:
            return False, str(res.error_code or "ROBOT_EXEC_FAILED")
        if step.action_type == "scan_global_pose":
            self._sync_ontology_from_global_scan()
        return True, str(res.error_code or "OK")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OrchestratorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
