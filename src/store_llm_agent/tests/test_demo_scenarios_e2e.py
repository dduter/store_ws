"""실전 시연 시나리오 E2E 검증 스위트 (단품 1~3 반복 & 전 품목 일괄 1~3 + 고객모드 + 재고/폐기이력 정합성).

검증 범위:
1. 단품 시나리오: 포스틱 -> 토마토주스 -> 아몬드 빼빼로 순으로 각 상품마다
   (1) 직원모드: 입고상자 -> 진열대 (뒷면 Flip Zone 반전 포함)
   (2) 직원모드: 진열대 -> 폐기함 (불량품 검수·폐기)
   (3) 정상 상품 재진열 후 고객모드 전환: 진열대 -> 구매쇼핑백
   매 단계 직후 웹 UI inventory / disposal_history / kg_graph 및 ExecutorNode 안전 실행 검증.
2. 전 품목 일괄 시나리오: 6개 혼재(앞/뒤·1~2층·벽 밀착) 일괄 입고 -> 불량 3개 일괄 폐기 -> 고객모드 정상 3개 일괄 구매.
3. 고객모드 불량 재고 비폐기(재고 유지) 및 직원모드 전환 시 폐기 알림 검증.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest
import rclpy

from store_interfaces.action import ExecuteRobotTask
from store_llm_agent.core.action_domain import ActionDomain, RobotActionStep, WorldState
from store_llm_agent.core.kg_manager import KGManager
from store_llm_agent.core.llm_parser import ItemCondition, OrderConditions
from store_llm_agent.core.mode_fsm import ModeFSM
from store_llm_agent.core.pipeline_engine import (
    StorePipelineEngine,
    load_buffer_slots,
    load_display_tiers,
    load_flip_zone,
    load_zone_bounds,
)
from store_llm_agent.core.symbolic_planner import SymbolicPlanner
from store_llm_agent.core.task_formalizer import Subgoal, TaskSpec, sanitize_task_spec
from store_robot_control.core.safety_guard import SafetyGuard
from store_robot_control.nodes.executor_node import ExecutorNode

WS_ROOT = Path(__file__).resolve().parents[3]
TTL_PATH = WS_ROOT / "config" / "ontology" / "store_ontology.ttl"
CATALOG_PATH = WS_ROOT / "config" / "products_catalog.yaml"
ZONES_PATH = WS_ROOT / "config" / "workspace_zones.yaml"

CHECKOUT_DROP = [-69.8, -477.4, -40.0]
DISPOSAL_DROP = [520.0, -430.0, -10.0]


def _containers_ok() -> list[dict[str, Any]]:
    return [
        {"container_type": "checkout", "valid": True, "drop_pose_base": list(CHECKOUT_DROP), "confidence": 0.99},
        {"container_type": "disposal", "valid": True, "drop_pose_base": list(DISPOSAL_DROP), "confidence": 0.99},
    ]


@dataclass
class LiveSimItem:
    uid: str
    true_name: str
    true_yolo: str
    pose_mm: list[float]  # [x, y, z, rz]
    is_backside: bool = False
    depth_layer: int = 1
    true_status: str = "Normal"
    far_status: str | None = None
    expiration_raw: str = "2027.12.31"
    disposal_reason: str = ""


class StatefulStoreHarness:
    """실제 카메라 구역 시야(`det_0..` 매 스캔 재할당, 원거리/근접 VLM 분리)와 ExecutorNode를 결합한 시연 시뮬레이터."""

    def __init__(self, executor_node: ExecutorNode) -> None:
        self.executor_node = executor_node
        self.kg = KGManager(enable_owlrl=True)
        self.kg.load_initial_graph(TTL_PATH, CATALOG_PATH, zones_yaml=ZONES_PATH)
        self.fsm = ModeFSM()
        self.tiers = load_display_tiers(ZONES_PATH)
        self.domain = ActionDomain(
            display_tiers=self.tiers,
            buffer_slots=load_buffer_slots(ZONES_PATH),
            zone_bounds=load_zone_bounds(ZONES_PATH),
            flip_zone=load_flip_zone(ZONES_PATH),
        )
        self.items: list[LiveSimItem] = []
        self.checkout_items: list[LiveSimItem] = []
        self.disposed_items: list[LiveSimItem] = []
        self._last_closeup_target: list[float] | None = None
        self._next_parsed: OrderConditions | None = None

        self.engine = StorePipelineEngine(
            kg_manager=self.kg,
            mode_fsm=self.fsm,
            llm_parser=SimpleNamespace(parse_intent=lambda *_a, **_kw: self._next_parsed),
            task_formalizer=SimpleNamespace(formalize=self._formalize),
            action_domain=self.domain,
            symbolic_planner=SymbolicPlanner(),
            scan_fn=self._scan_workspace,
            execute_action_fn=self._execute_robot_step,
            display_tiers=self.tiers,
            enable_front_scan=False,
            enable_closeup_inspect=True,
        )

    def _item_zone(self, item: LiveSimItem) -> str:
        loc = self.domain.classify_location("", tuple(item.pose_mm), True)
        if loc == "inbound_box":
            return "inbound_box"
        if loc == "flip_zone":
            return "flip_zone"
        if loc.startswith("tier_") or loc == "display_area":
            return "display_area"
        if loc.startswith("buffer_"):
            return "buffer"
        return "unknown"

    def _recompute_inbound_layers(self) -> None:
        ib_items = [it for it in self.items if self._item_zone(it) == "inbound_box"]
        for it in ib_items:
            has_lower = any(
                other.uid != it.uid
                and math.hypot(it.pose_mm[0] - other.pose_mm[0], it.pose_mm[1] - other.pose_mm[1]) <= 120.0
                and (it.pose_mm[2] - other.pose_mm[2]) > 25.0
                for other in ib_items
            )
            it.depth_layer = 2 if has_lower else 1

    def _scan_workspace(self, zone: str, run_vlm: bool) -> tuple[bool, str, list[dict[str, Any]], list[dict[str, Any]]]:
        self._recompute_inbound_layers()
        if zone.startswith("closeup:"):
            if self._last_closeup_target is None:
                return False, "NO_CLOSEUP_TARGET", [], _containers_ok()
            tx, ty = self._last_closeup_target[:2]
            nearest = min(
                (it for it in self.items if self._item_zone(it) == "display_area"),
                key=lambda it: math.hypot(it.pose_mm[0] - tx, it.pose_mm[1] - ty),
                default=None,
            )
            if nearest is None:
                return True, "OK", [], _containers_ok()
            return True, "OK", [{
                "track_id": "closeup_0",
                "product_name": nearest.true_name,
                "yolo_class": nearest.true_yolo,
                "is_backside": False,
                "confidence": 0.98,
                "pose_3d_base": [0.0, 0.0, 0.0, 0.0],
                "grasp_point_base": [0.0, 0.0, 0.0, 0.0],
                "depth_layer": 1,
                "status": nearest.true_status,
                "expiration_raw": nearest.expiration_raw,
                "disposal_reason": nearest.disposal_reason,
            }], _containers_ok()

        visible: list[LiveSimItem] = []
        for it in self.items:
            iz = self._item_zone(it)
            if zone in ("inbound", "inbound_trial") and iz == "inbound_box":
                visible.append(it)
            elif zone == "flip_zone" and iz == "flip_zone":
                visible.append(it)
            elif zone in ("display", "inspect", "all") and iz == "display_area":
                visible.append(it)

        detected: list[dict[str, Any]] = []
        for idx, it in enumerate(visible):
            tid = f"det_{idx}"
            if it.is_backside:
                detected.append({
                    "track_id": tid,
                    "product_name": "",
                    "yolo_class": "product_back",
                    "is_backside": True,
                    "confidence": 0.92,
                    "pose_3d_base": list(it.pose_mm),
                    "grasp_point_base": [0.0, 0.0, 0.0, 0.0],
                    "depth_layer": it.depth_layer,
                    "status": "NeedsReorientation",
                    "expiration_raw": "",
                    "disposal_reason": "",
                })
            else:
                if not run_vlm:
                    obs_status = "Unjudgeable"
                    obs_exp = ""
                    obs_reason = ""
                else:
                    obs_status = it.far_status if it.far_status is not None else it.true_status
                    obs_exp = "" if obs_status == "Unreadable" else it.expiration_raw
                    obs_reason = "unreadable_expiration" if obs_status == "Unreadable" else it.disposal_reason
                detected.append({
                    "track_id": tid,
                    "product_name": it.true_name,
                    "yolo_class": it.true_yolo,
                    "is_backside": False,
                    "confidence": 0.96,
                    "pose_3d_base": list(it.pose_mm),
                    "grasp_point_base": [0.0, 0.0, 0.0, 0.0],
                    "depth_layer": it.depth_layer,
                    "status": obs_status,
                    "expiration_raw": obs_exp,
                    "disposal_reason": obs_reason,
                })
        return True, "OK", detected, _containers_ok()

    def _run_executor_dry_run(self, step: RobotActionStep) -> tuple[bool, str]:
        goal_req = ExecuteRobotTask.Goal()
        goal_req.action_type = step.action_type
        goal_req.product_category = step.product_category or ""
        goal_req.target_pose = [float(v) for v in (step.target_pose or [0.0, 0.0, 0.0, 0.0])[:4]]
        goal_req.dest_pose = [float(v) for v in (step.dest_pose or [0.0, 0.0, 0.0, 0.0])[:4]]
        goal_req.grasp_width_mm = float(step.grasp_width_mm or 0.0)
        goal_req.grasp_force_n = float(step.grasp_force_n or 0.0)
        gp = getattr(step, "grasp_point_base", None) or [0.0, 0.0, 0.0, 0.0]
        goal_req.grasp_point_base = [float(v) for v in list(gp)[:4]]

        handle = SimpleNamespace(
            goal_id=SimpleNamespace(uuid=b"\x00" * 16),
            request=goal_req,
            is_cancel_requested=False,
            publish_feedback=lambda _fb: None,
            succeed=lambda: None,
            abort=lambda: None,
            canceled=lambda: None,
        )
        self.executor_node._active_goal = handle
        self.executor_node._busy = True
        try:
            res = self.executor_node._execute_task(handle)
        finally:
            self.executor_node._active_goal = None
            self.executor_node._busy = False
        if res.stopped_for_safety or not res.success:
            return False, str(res.error_code or "EXEC_FAIL")
        return True, "OK"

    def _execute_robot_step(self, step: RobotActionStep) -> tuple[bool, str]:
        ok, err = self._run_executor_dry_run(step)
        if not ok:
            return False, err

        if step.action_type == "closeup_inspect":
            self._last_closeup_target = list(step.target_pose[:4])
            return True, "OK"

        if step.action_type in ("home", "scan_pose", "scan_inbound_pose", "scan_flip_pose", "scan_front_pose"):
            return True, "OK"

        # align_drink(push_only)는 target_pose=[0,0,0,0]으로 dest_pose 위치에서 밀어넣기만 수행한다.
        if step.action_type in ("align_drink", "align_postick", "align_pepero") and math.hypot(step.target_pose[0], step.target_pose[1]) < 1.0:
            return True, "OK"

        # 3D 근접 매칭으로 실제 물리 월드 객체 상태 갱신
        tx, ty = step.target_pose[0], step.target_pose[1]
        best = min(
            self.items,
            key=lambda it: math.hypot(it.pose_mm[0] - tx, it.pose_mm[1] - ty),
            default=None,
        )
        if best is None or math.hypot(best.pose_mm[0] - tx, best.pose_mm[1] - ty) > 95.0:
            return False, "SIM_TARGET_NOT_FOUND"

        if step.action_type == "reorient":
            best.is_backside = False
            # 실기 back_tilt_vertical_flip 안착 각도 재현(빼빼로 +Y 180° 반전 -> ~175°, 포스틱 ~5°)
            best.pose_mm[3] = 175.0 if best.true_yolo == "pepero_almond_front" else 5.0
            return True, "OK"

        if step.action_type in ("pick_place", "nudge_from_wall", "align_postick", "align_drink", "align_pepero", "move_to_buffer", "restore_from_buffer"):
            dx, dy, dz, drz = (float(step.dest_pose[i]) for i in range(4))
            if math.hypot(dx - CHECKOUT_DROP[0], dy - CHECKOUT_DROP[1]) <= 60.0:
                self.items.remove(best)
                self.checkout_items.append(best)
                return True, "OK"
            if math.hypot(dx - DISPOSAL_DROP[0], dy - DISPOSAL_DROP[1]) <= 60.0:
                self.items.remove(best)
                self.disposed_items.append(best)
                return True, "OK"
            best.pose_mm = [dx, dy, dz, drz]
            best.depth_layer = 1
            return True, "OK"

        return True, "OK"

    def _formalize(
        self,
        parsed: OrderConditions,
        world_state: WorldState,
        catalog: list[dict[str, Any]],
        domain: ActionDomain,
        explorer_context: dict[str, Any] | None = None,
    ) -> tuple[TaskSpec, list[str]]:
        """실제 TaskFormalizer 프롬프트 규칙과 동일한 결정론적 TaskSpec 생성 + sanitize_task_spec 검증."""
        subgoals: list[Subgoal] = []
        unfulfillable = ""

        if parsed.intent == "inbound":
            tier_for_key = {"postick": "tier_1", "drink": "tier_2", "pepero_almond": "tier_3"}
            temp_occupied = set(world_state.occupied_slots)
            for p in world_state.products:
                if p.location != "inbound_box":
                    continue
                if parsed.items and not any(
                    (ic.name and ic.name in p.name) for ic in parsed.items
                ) and not p.is_backside:
                    continue
                if p.is_backside or p.status == "NeedsReorientation":
                    subgoals.append(Subgoal(goal_type="front_facing", track_id=p.track_id, reason="입고 뒷면 뒤집기"))
                else:
                    t_prefix = "tier_2" if p.is_drink else tier_for_key.get(p.robot_product_key, "tier_1")
                    slot = next(
                        (s for s in domain.all_tier_slot_ids if s.startswith(f"{t_prefix}_") and s not in temp_occupied),
                        None,
                    )
                    if slot:
                        temp_occupied.add(slot)
                        subgoals.append(Subgoal(goal_type="on_tier_slot", track_id=p.track_id, target=slot, reason=f"{p.name} {slot} 진열"))

        elif parsed.intent in ("inspect", "dispose"):
            for p in world_state.products:
                if p.location in ("inbound_box", "unknown", "checkout", "disposal"):
                    continue
                if p.status in ("Expired", "MarkerContaminated", "Unreadable"):
                    subgoals.append(Subgoal(goal_type="in_container", track_id=p.track_id, target="disposal", reason=f"{p.name} 불량 폐기"))

        elif parsed.intent == "order":
            used_ids: set[str] = set()
            for req in parsed.items:
                matched = [
                    p for p in world_state.products
                    if p.track_id not in used_ids
                    and p.location not in ("inbound_box", "checkout", "disposal")
                    and (not req.name or req.name == p.name)
                    and p.status == "Normal"
                    and not p.is_backside
                ]
                matched.sort(key=lambda p: p.expiration_raw or "9999.99.99")
                picked = matched[: max(1, req.quantity)]
                for p in picked:
                    used_ids.add(p.track_id)
                    subgoals.append(Subgoal(goal_type="in_container", track_id=p.track_id, target="checkout", reason=f"{p.name} 구매 전달"))
                if len(picked) < max(1, req.quantity):
                    unfulfillable = f"{req.name}의 판매 가능한 정상 재고가 부족합니다."

        raw_spec = TaskSpec(intent=parsed.intent, subgoals=subgoals, unfulfillable_reason=unfulfillable)
        return sanitize_task_spec(raw_spec, world_state, domain)

    def run_cmd(self, text: str, parsed: OrderConditions) -> Any:
        self._next_parsed = parsed
        return self.engine.handle_command(text, source="text")


@pytest.fixture
def sim_harness():
    rclpy.init()
    exec_node = ExecutorNode(
        parameter_overrides=[
            rclpy.parameter.Parameter("dry_run", rclpy.Parameter.Type.BOOL, True),
            rclpy.parameter.Parameter("step_delay_sec", rclpy.Parameter.Type.DOUBLE, 0.0),
            rclpy.parameter.Parameter("blackbox_enabled", rclpy.Parameter.Type.BOOL, False),
        ]
    )
    exec_node._guard = SafetyGuard(ZONES_PATH)
    try:
        yield StatefulStoreHarness(exec_node)
    finally:
        exec_node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize(
    ("prod_name", "yolo_cls", "is_back", "defect_status", "defect_reason"),
    [
        ("포스틱", "postick_front", True, "MarkerContaminated", "black_marker_stain"),
        ("토마토주스", "drink_front", False, "Expired", "expired:2023.06.30"),
        ("아몬드 빼빼로", "pepero_almond_front", True, "Expired", "expired:2024.01.01"),
    ],
)
def test_scenario_single_item_cycle_1_inbound_2_dispose_3_customer_checkout(
    sim_harness: StatefulStoreHarness,
    prod_name: str,
    yolo_cls: str,
    is_back: bool,
    defect_status: str,
    defect_reason: str,
) -> None:
    """단품 하나하나(포스틱 / 토마토주스 / 아몬드 빼빼로) 1.입고->진열, 2.진열->폐기, 3.고객모드 진열->쇼핑백 및 재고 검증."""
    h = sim_harness

    # --- [단계 1] 직원모드: 입고상자 -> 진열대 (불량 예정 상품 1개 입고) ---
    h.fsm.set_employee_mode(True)
    assert h.fsm.mode == "EMPLOYEE"
    h.items = [
        LiveSimItem(
            uid="u1",
            true_name=prod_name,
            true_yolo=yolo_cls,
            pose_mm=[230.0, -485.0, -90.0, 0.0],
            is_backside=is_back,
            true_status=defect_status,
            far_status="Unreadable" if prod_name == "아몬드 빼빼로" else defect_status,
            expiration_raw="2023.06.30" if defect_status == "Expired" else "2027.12.31",
            disposal_reason=defect_reason,
        )
    ]
    tr1 = h.run_cmd(
        f"{prod_name} 입고 정리해줘",
        OrderConditions(intent="inbound", raw_text="입고 정리해줘"),
    )
    assert tr1.success is True, tr1.message
    snap1 = h.engine.build_ui_snapshot()
    assert len(snap1["inventory"]) == 1
    assert snap1["inventory"][0]["name"] == prod_name
    assert snap1["inventory"][0]["location"] == "display_area"
    assert snap1["kg_graph"]["stats"]["instance_count"] == 1

    # --- [단계 2] 직원모드: 진열대 -> 폐기함 ---
    tr2 = h.run_cmd(
        "매대 검수해서 폐기 정리해줘",
        OrderConditions(intent="inspect", raw_text="매대 검수해서 폐기 정리해줘"),
    )
    assert tr2.success is True, tr2.message
    assert len(h.disposed_items) == 1
    snap2 = h.engine.build_ui_snapshot()
    assert snap2["inventory"] == []
    assert snap2["kg_graph"]["stats"]["instance_count"] == 0
    assert len(snap2["disposal_history"]) == 1

    # --- [단계 3 준비] 직원모드에서 정상 상품 1개 입고 진열 ---
    h.items = [
        LiveSimItem(
            uid="u2_normal",
            true_name=prod_name,
            true_yolo=yolo_cls,
            pose_mm=[225.0, -480.0, -90.0, 0.0],
            is_backside=False,
            true_status="Normal",
            far_status="Unreadable" if prod_name == "아몬드 빼빼로" else "Normal",
            expiration_raw="2028.05.30",
        )
    ]
    tr3_prep = h.run_cmd(
        "입고 정리해줘",
        OrderConditions(intent="inbound", raw_text="입고 정리해줘"),
    )
    assert tr3_prep.success is True
    assert len(h.engine.build_ui_snapshot()["inventory"]) == 1

    # --- [단계 3] 고객모드 전환 필수 확인 -> 진열대 -> 구매쇼핑백 ---
    h.fsm.set_employee_mode(False)
    assert h.fsm.mode == "CUSTOMER"

    # 고객모드에서는 직원용 폐기/입고 명령이 차단되는지 함께 확인
    blocked_tr = h.run_cmd(
        "폐기 정리해줘",
        OrderConditions(intent="dispose", raw_text="폐기 정리해줘"),
    )
    assert blocked_tr.success is False
    assert len(h.engine.build_ui_snapshot()["inventory"]) == 1

    # 고객모드 구매 주문 실행
    tr3 = h.run_cmd(
        f"{prod_name} 하나 주세요",
        OrderConditions(
            intent="order",
            items=[ItemCondition(name=prod_name, quantity=1)],
            raw_text=f"{prod_name} 하나 주세요",
        ),
    )
    assert tr3.success is True, tr3.message
    assert len(h.checkout_items) == 1
    assert h.checkout_items[0].true_name == prod_name
    snap3 = h.engine.build_ui_snapshot()
    assert snap3["mode"] == "CUSTOMER"
    assert snap3["inventory"] == []
    assert snap3["kg_graph"]["stats"]["instance_count"] == 0
    assert len(snap3["disposal_history"]) == 1


def test_scenario_all_6_items_batch_inbound_dispose_and_customer_checkout(
    sim_harness: StatefulStoreHarness,
) -> None:
    """전 품목 6개 혼재(앞/뒤·1~2층·벽 밀착) 일괄 입고 -> 불량 3개 일괄 폐기 -> 고객모드 정상 3개 일괄 구매 및 재고 검증."""
    h = sim_harness
    h.fsm.set_employee_mode(True)

    # 입고상자 내 6개 뒤죽박죽 배치 (2층 적층 + 뒷면 2개 + 벽 밀착 빼빼로 1개 포함)
    h.items = [
        # 포스틱 2개 (1개 정상 앞면, 1개 오염 뒷면)
        LiveSimItem("p1", "포스틱", "postick_front", [220.0, -480.0, -55.0, 0.0], is_backside=False, true_status="Normal", expiration_raw="2028.12.31"),
        LiveSimItem("p2_bad", "포스틱", "postick_front", [210.0, -490.0, -100.0, 0.0], is_backside=True, true_status="MarkerContaminated", disposal_reason="black_marker_stain"),
        # 토마토주스 2개 (1개 정상, 1개 만료)
        LiveSimItem("d1", "토마토주스", "drink_front", [310.0, -460.0, -85.0, 90.0], is_backside=False, true_status="Normal", expiration_raw="2027.09.30"),
        LiveSimItem("d2_bad", "토마토주스", "drink_front", [150.0, -520.0, -85.0, 90.0], is_backside=False, true_status="Expired", expiration_raw="2023.06.30", disposal_reason="expired:2023.06.30"),
        # 아몬드 빼빼로 2개 (1개 상자 벽 밀착 정상, 1개 뒷면 만료)
        LiveSimItem("b1_wall", "아몬드 빼빼로", "pepero_almond_front", [80.0, -485.0, -92.0, 0.0], is_backside=False, true_status="Normal", far_status="Unreadable", expiration_raw="2027.11.11"),
        LiveSimItem("b2_bad", "아몬드 빼빼로", "pepero_almond_front", [265.0, -530.0, -92.0, 0.0], is_backside=True, true_status="Expired", far_status="Unreadable", expiration_raw="2024.02.01", disposal_reason="expired:2024.02.01"),
    ]

    # --- [1. 일괄 입고상자 -> 진열대 (EMPLOYEE)] ---
    tr_in = h.run_cmd("입고 정리해줘", OrderConditions(intent="inbound", raw_text="입고 정리해줘"))
    assert tr_in.success is True, tr_in.message
    assert any(a.action_type == "nudge_from_wall" for a in tr_in.executed_actions)
    assert any(a.action_type == "reorient" for a in tr_in.executed_actions)

    snap_in = h.engine.build_ui_snapshot()
    assert len(snap_in["inventory"]) == 6
    assert snap_in["kg_graph"]["stats"]["instance_count"] == 6
    by_name = {}
    for row in snap_in["inventory"]:
        assert row["location"] == "display_area"
        by_name[row["name"]] = by_name.get(row["name"], 0) + 1
    assert by_name == {"포스틱": 2, "토마토주스": 2, "아몬드 빼빼로": 2}
    # 6개 모두 서로 다른 슬롯(XY 거리 > 80mm)에 겹침 없이 배치되었는지 검증
    for i in range(len(h.items)):
        for j in range(i + 1, len(h.items)):
            d = math.hypot(h.items[i].pose_mm[0] - h.items[j].pose_mm[0], h.items[i].pose_mm[1] - h.items[j].pose_mm[1])
            assert d > 80.0, f"슬롯 중복 발생: {h.items[i]} vs {h.items[j]}"

    # --- [2. 일괄 진열대 -> 폐기함 (EMPLOYEE)] ---
    tr_disp = h.run_cmd(
        "매대 검수해서 폐기 정리해줘",
        OrderConditions(intent="inspect", raw_text="매대 검수해서 폐기 정리해줘"),
    )
    assert tr_disp.success is True, tr_disp.message
    assert {it.uid for it in h.disposed_items} == {"p2_bad", "d2_bad", "b2_bad"}

    snap_disp = h.engine.build_ui_snapshot()
    assert len(snap_disp["inventory"]) == 3
    assert snap_disp["kg_graph"]["stats"]["instance_count"] == 3
    assert len(snap_disp["disposal_history"]) == 3
    rem_names = sorted(row["name"] for row in snap_disp["inventory"])
    assert rem_names == sorted(["포스틱", "토마토주스", "아몬드 빼빼로"])

    # --- [3. 고객모드 전환 -> 남은 정상 3종 일괄 구매쇼핑백] ---
    h.fsm.set_employee_mode(False)
    assert h.fsm.mode == "CUSTOMER"

    tr_buy = h.run_cmd(
        "포스틱 하나, 토마토주스 하나, 아몬드 빼빼로 하나 주세요",
        OrderConditions(
            intent="order",
            items=[
                ItemCondition(name="포스틱", quantity=1),
                ItemCondition(name="토마토주스", quantity=1),
                ItemCondition(name="아몬드 빼빼로", quantity=1),
            ],
            raw_text="포스틱 하나, 토마토주스 하나, 아몬드 빼빼로 하나 주세요",
        ),
    )
    assert tr_buy.success is True, tr_buy.message
    assert {it.uid for it in h.checkout_items} == {"p1", "d1", "b1_wall"}

    snap_buy = h.engine.build_ui_snapshot()
    assert snap_buy["mode"] == "CUSTOMER"
    assert snap_buy["inventory"] == []
    assert snap_buy["kg_graph"]["stats"]["instance_count"] == 0
    assert len(snap_buy["disposal_history"]) == 3


def test_scenario_customer_mode_never_disposes_and_preserves_inventory_until_employee(
    sim_harness: StatefulStoreHarness,
) -> None:
    """고객모드에서 유통기한 만료 상품 주문 시 폐기 동작을 하지 않고 재고를 보존하며 직원 전환 시 알림을 띄운다."""
    h = sim_harness
    h.items = [
        LiveSimItem(
            "exp_pep", "아몬드 빼빼로", "pepero_almond_front",
            list(h.tiers["tier_3"][0]), is_backside=False,
            true_status="Expired", far_status="Unreadable",
            expiration_raw="2023.12.31", disposal_reason="expired:2023.12.31",
        ),
        LiveSimItem(
            "ok_drink", "토마토주스", "drink_front",
            list(h.tiers["tier_2"][0]), is_backside=False,
            true_status="Normal", expiration_raw="2027.09.30",
        ),
    ]
    h.fsm.set_employee_mode(False)
    assert h.fsm.mode == "CUSTOMER"

    tr_order = h.run_cmd(
        "아몬드 빼빼로 하나 주세요",
        OrderConditions(
            intent="order",
            items=[ItemCondition(name="아몬드 빼빼로", quantity=1)],
            raw_text="아몬드 빼빼로 하나 주세요",
        ),
    )
    assert tr_order.success is False
    assert h.disposed_items == []
    assert h.checkout_items == []
    # 고객모드에서는 물리 폐기를 하지 않았으므로 매대 물리 재고 2개(만료 1, 정상 1)가 거짓 삭제되지 않고 유지됨
    snap_cust = h.engine.build_ui_snapshot()
    assert len(snap_cust["inventory"]) == 2

    # 직원모드 전환 시 폐기 필요 상품 알림 생성 확인
    h.fsm.set_employee_mode(True)
    notice = h.engine.consume_employee_disposal_notice()
    assert "아몬드 빼빼로" in notice

    # 직원이 실제 폐기 실행 후 재고가 정상 토마토주스 1개로 정확히 차감됨
    tr_emp_disp = h.run_cmd(
        "폐기할 상품 정리해줘",
        OrderConditions(intent="inspect", raw_text="폐기할 상품 정리해줘"),
    )
    assert tr_emp_disp.success is True
    assert len(h.disposed_items) == 1
    snap_after = h.engine.build_ui_snapshot()
    assert len(snap_after["inventory"]) == 1
    assert snap_after["inventory"][0]["name"] == "토마토주스"


def test_scenario_continuous_session_3_products_sequential_1_2_3(
    sim_harness: StatefulStoreHarness,
) -> None:
    """노드 재시작 없이 한 세션에서 포스틱(1->2->3) -> 토마토주스(1->2->3) -> 아몬드 빼빼로(1->2->3) 연속 실행 및 누적 이력 검증."""
    h = sim_harness
    sequence = [
        ("포스틱", "postick_front", True, "MarkerContaminated", "black_marker_stain"),
        ("토마토주스", "drink_front", False, "Expired", "expired:2023.06.30"),
        ("아몬드 빼빼로", "pepero_almond_front", True, "Expired", "expired:2024.01.01"),
    ]
    expected_disposals = 0
    expected_checkouts = 0

    for idx, (prod_name, yolo_cls, is_back, defect_status, defect_reason) in enumerate(sequence, 1):
        # 1) 직원모드 입고 -> 진열대
        h.fsm.set_employee_mode(True)
        h.items = [
            LiveSimItem(
                uid=f"seq_bad_{idx}",
                true_name=prod_name,
                true_yolo=yolo_cls,
                pose_mm=[230.0, -485.0, -90.0, 0.0],
                is_backside=is_back,
                true_status=defect_status,
                far_status="Unreadable" if prod_name == "아몬드 빼빼로" else defect_status,
                expiration_raw="2023.06.30" if defect_status == "Expired" else "2027.12.31",
                disposal_reason=defect_reason,
            )
        ]
        assert h.run_cmd("입고 정리해줘", OrderConditions(intent="inbound", raw_text="입고 정리해줘")).success is True
        snap_in = h.engine.build_ui_snapshot()
        assert [r["name"] for r in snap_in["inventory"]] == [prod_name]
        assert snap_in["kg_graph"]["stats"]["instance_count"] == 1

        # 2) 직원모드 진열대 -> 폐기함
        assert h.run_cmd("폐기 정리해줘", OrderConditions(intent="inspect", raw_text="폐기 정리해줘")).success is True
        expected_disposals += 1
        snap_disp = h.engine.build_ui_snapshot()
        assert snap_disp["inventory"] == []
        assert snap_disp["kg_graph"]["stats"]["instance_count"] == 0
        assert len(snap_disp["disposal_history"]) == expected_disposals

        # 3) 정상 단품 재진열(직원모드) -> 고객모드 전환 후 구매쇼핑백
        h.items = [
            LiveSimItem(
                uid=f"seq_ok_{idx}",
                true_name=prod_name,
                true_yolo=yolo_cls,
                pose_mm=[225.0, -480.0, -90.0, 0.0],
                is_backside=False,
                true_status="Normal",
                far_status="Unreadable" if prod_name == "아몬드 빼빼로" else "Normal",
                expiration_raw="2028.08.31",
            )
        ]
        assert h.run_cmd("입고 정리해줘", OrderConditions(intent="inbound", raw_text="입고 정리해줘")).success is True
        assert [r["name"] for r in h.engine.build_ui_snapshot()["inventory"]] == [prod_name]

        h.fsm.set_employee_mode(False)
        assert h.fsm.mode == "CUSTOMER"
        tr_buy = h.run_cmd(
            f"{prod_name} 하나 주세요",
            OrderConditions(
                intent="order",
                items=[ItemCondition(name=prod_name, quantity=1)],
                raw_text=f"{prod_name} 하나 주세요",
            ),
        )
        assert tr_buy.success is True, tr_buy.message
        expected_checkouts += 1
        assert len(h.checkout_items) == expected_checkouts
        snap_buy = h.engine.build_ui_snapshot()
        assert snap_buy["mode"] == "CUSTOMER"
        assert snap_buy["inventory"] == []
        assert snap_buy["kg_graph"]["stats"]["instance_count"] == 0
        assert len(snap_buy["disposal_history"]) == expected_disposals


def test_scenario_tier2_drink_drop_rolls_back_slot_skips_empty_align_and_retries_same_slot(
    sim_harness: StatefulStoreHarness,
) -> None:
    """2단 토마토주스 이송 중 낙하 시 빈 선반 정렬을 생략하고 슬롯/재고를 롤백해 동일 슬롯(tier_2_0)으로 재진열한다."""
    h = sim_harness
    h.fsm.set_employee_mode(True)
    h.items = [
        LiveSimItem(
            uid="d_slip",
            true_name="토마토주스",
            true_yolo="drink_front",
            pose_mm=[151.6, -440.6, -57.4, 180.0],
            is_backside=False,
            true_status="Normal",
            expiration_raw="2027.09.30",
        )
    ]

    orig_execute = h.engine._execute_fn
    pick_calls = 0

    def flaky_execute(step):
        nonlocal pick_calls
        if step.action_type == "pick_place" and step.dest_pose[2] >= 100.0:
            pick_calls += 1
            if pick_calls == 1:
                # 1차 이송 실패(입고상자 내부로 미끄러져 떨어짐) 시뮬레이션: 액션은 OK 반환하되 상품은 입고상자에 남음
                h.items[0].pose_mm = [158.6, -414.5, -55.0, 180.0]
                return True, ""
        return orig_execute(step)

    h.engine._execute_fn = flaky_execute
    trace = h.run_cmd("입고 정리해줘", OrderConditions(intent="inbound", raw_text="입고 정리해줘"))
    assert trace.success is True, trace.message
    assert pick_calls == 2
    align_actions = [a for a in trace.executed_actions if a.action_type == "align_drink"]
    # 1차 실패(빈 선반)에는 align_drink를 실행하지 않고, 2차 실제 안착 후에만 1회 실행
    assert len(align_actions) == 1
    assert align_actions[0].dest_pose[:2] == pytest.approx(h.tiers["tier_2"][0][:2])
    # 재고는 2개가 아니라 정확히 1개(tier_2_0)여야 함
    snap = h.engine.build_ui_snapshot()
    assert [r["name"] for r in snap["inventory"]] == ["토마토주스"]
    assert snap["kg_graph"]["stats"]["instance_count"] == 1
    assert h.items[0].pose_mm[:2] == pytest.approx(h.tiers["tier_2"][0][:2])


def test_scenario_postick_deprioritized_on_same_layer_and_tier1_1_filled_first(
    sim_harness: StatefulStoreHarness,
) -> None:
    """1층 혼재 시 포스틱보다 주스·빼빼로를 먼저 진열하고, 포스틱은 tier_1_1 -> tier_1_0 순으로 채운다."""
    h = sim_harness
    h.fsm.set_employee_mode(True)
    h.items = [
        # 포스틱은 질소 봉지라 Z=-50mm로 가장 높지만 1층(비적층)이므로 빼빼로·주스보다 나중에 처리되어야 함
        LiveSimItem("p_first", "포스틱", "postick_front", [265.0, -455.0, -50.0, 0.0], is_backside=False),
        LiveSimItem("p_second", "포스틱", "postick_front", [345.0, -560.0, -55.0, 0.0], is_backside=False),
        LiveSimItem("d_one", "토마토주스", "drink_front", [130.0, -455.0, -85.0, 90.0], is_backside=False),
        LiveSimItem("b_back", "아몬드 빼빼로", "pepero_almond_front", [130.0, -585.0, -95.0, 0.0], is_backside=True),
    ]
    trace = h.run_cmd("입고 정리해줘", OrderConditions(intent="inbound", raw_text="입고 정리해줘"))
    assert trace.success is True, trace.message

    shelf_picks = [
        a for a in trace.executed_actions
        if a.action_type == "pick_place" and a.dest_pose[0] > 400.0
    ]
    assert len(shelf_picks) == 4
    # 마지막 2개가 포스틱이어야 하며, 첫 포스틱은 tier_1_1, 두 번째 포스틱은 tier_1_0에 놓여야 함
    assert [a.product_category for a in shelf_picks[-2:]] == ["postick", "postick"]
    assert shelf_picks[-2].dest_pose[:2] == pytest.approx(h.tiers["tier_1"][1][:2])
    assert shelf_picks[-1].dest_pose[:2] == pytest.approx(h.tiers["tier_1"][0][:2])


def test_scenario_postick_pepero_and_flip_zone_drop_recover_cleanly(
    sim_harness: StatefulStoreHarness,
) -> None:
    """포스틱(tier_1)·빼빼로(tier_3)·Flip Zone 이송 중 낙하 시 슬롯 롤백 후 재시도해 거짓 재고 없이 완주한다."""
    h = sim_harness
    h.fsm.set_employee_mode(True)
    h.items = [
        LiveSimItem("p_drop", "포스틱", "postick_front", [225.0, -485.0, -60.0, 0.0], is_backside=False),
        LiveSimItem("b_flip_drop", "아몬드 빼빼로", "pepero_almond_front", [145.0, -540.0, -92.0, 0.0], is_backside=True),
    ]

    orig_execute = h.engine._execute_fn
    dropped_once = {"flip": False, "tier_3": False, "tier_1": False}

    def flaky_execute(step):
        if step.action_type == "pick_place":
            dx, dy, dz = step.dest_pose[:3]
            # 1) 입고상자 -> Flip Zone 이송 중 상자로 다시 떨어짐
            if math.hypot(dx - 275.1, dy - 0.1) < 40.0 and not dropped_once["flip"]:
                dropped_once["flip"] = True
                return True, ""
            # 2) Flip Zone -> tier_3_0 이송 중 미끄러짐 (Flip Zone에 그대로 남음)
            if dz > 150.0 and dx > 400.0 and not dropped_once["tier_3"]:
                dropped_once["tier_3"] = True
                return True, ""
            # 3) 입고상자 -> tier_1_1 이송 중 상자에 떨어짐
            if dz < 50.0 and dx > 400.0 and not dropped_once["tier_1"]:
                dropped_once["tier_1"] = True
                return True, ""
        return orig_execute(step)

    h.engine._execute_fn = flaky_execute
    trace = h.run_cmd("입고 정리해줘", OrderConditions(intent="inbound", raw_text="입고 정리해줘"))
    assert trace.success is True, trace.message
    assert dropped_once == {"flip": True, "tier_3": True, "tier_1": True}
    assert any("[FLIP_ZONE_MISSING_RETRY]" in lg for lg in trace.logs)
    assert any("[VERIFY_TIER3_MISSING]" in lg for lg in trace.logs)
    assert any("[ALIGN_TIER1_MISSING]" in lg for lg in trace.logs)
    # 3단 빼빼로는 확인 스캔만 수행하고 위험한 align_pepero는 절대 호출하지 않아야 함
    assert not any(a.action_type == "align_pepero" for a in trace.executed_actions)

    snap = h.engine.build_ui_snapshot()
    assert len(snap["inventory"]) == 2
    assert snap["kg_graph"]["stats"]["instance_count"] == 2
    assert {r["name"] for r in snap["inventory"]} == {"포스틱", "아몬드 빼빼로"}


def test_scenario_standing_pepero_in_flip_zone_tips_flat_and_completes(
    sim_harness: StatefulStoreHarness,
) -> None:
    """Flip Zone에 빼빼로가 세로로 직립(Z=160mm)하더라도 자동으로 눕힌 뒤 뒤집어 3단에 정상 진열한다."""
    h = sim_harness
    h.fsm.set_employee_mode(True)
    h.items = [
        LiveSimItem("b_stand", "아몬드 빼빼로", "pepero_almond_front", [220.0, -500.0, -92.0, 0.0], is_backside=True),
    ]
    orig_execute = h.engine._execute_fn
    stood_up_once = {"done": False}

    def execute_with_standing(step):
        ok, msg = orig_execute(step)
        if not ok:
            return ok, msg
        if step.action_type == "pick_place" and math.hypot(step.dest_pose[0] - 275.1, step.dest_pose[1] - 0.1) < 40.0 and not stood_up_once["done"]:
            stood_up_once["done"] = True
            # Flip Zone 착지 직후 세로로 직립(Z=160mm, product_back 폴백 상태) 재현
            h.items[0].pose_mm = [265.0, -45.0, 160.0, 90.0]
        elif step.action_type == "nudge_from_wall" and h.items and h.items[0].pose_mm[2] >= 95.0:
            # 옆면 밀기(tip_flat)로 평평하게(Z=22mm) 누움
            h.items[0].pose_mm = [275.1, 0.1, 22.0, 0.0]
        return ok, msg

    h.engine._execute_fn = execute_with_standing
    trace = h.run_cmd("입고 정리해줘", OrderConditions(intent="inbound", raw_text="입고 정리해줘"))
    assert trace.success is True, trace.message
    assert any("[FLIP_STANDING_TIP]" in lg for lg in trace.logs)
    snap = h.engine.build_ui_snapshot()
    assert len(snap["inventory"]) == 1
    assert snap["inventory"][0]["name"] == "아몬드 빼빼로"


def test_scenario_lost_flip_zone_item_reports_incomplete_not_false_success(
    sim_harness: StatefulStoreHarness,
) -> None:
    """Flip Zone 이송 중 작업대 밖으로 완전히 이탈해 미검출된 경우 거짓 완료(success=True) 대신 미완료를 보고한다."""
    h = sim_harness
    h.fsm.set_employee_mode(True)
    h.items = [
        LiveSimItem("b_lost", "아몬드 빼빼로", "pepero_almond_front", [220.0, -500.0, -92.0, 0.0], is_backside=True),
    ]
    orig_execute = h.engine._execute_fn

    def execute_vanish_on_flip(step):
        if step.action_type == "pick_place" and math.hypot(step.dest_pose[0] - 275.1, step.dest_pose[1] - 0.1) < 40.0:
            h.items.clear()  # 입고상자와 Flip Zone 모두에서 사라짐
            return True, "OK"
        return orig_execute(step)

    h.engine._execute_fn = execute_vanish_on_flip
    trace = h.run_cmd("입고 정리해줘", OrderConditions(intent="inbound", raw_text="입고 정리해줘"))
    assert trace.success is False
    assert any("[INCOMPLETE_FLIP_DROP]" in lg for lg in trace.logs)


def test_scenario_stacked_cross_and_uncovered_nonpostick_before_postick_tier1_1(
    sim_harness: StatefulStoreHarness,
) -> None:
    """포스틱이 2층에 있어도 옆에 노출된 비포스틱(토마토주스)을 먼저 끝내고, 포스틱은 tier_1_1부터 채운다."""
    h = sim_harness
    h.fsm.set_employee_mode(True)
    h.items = [
        # 빼빼로 위에 포스틱이 2층으로 덮여 있고, 옆에는 아무것도 덮이지 않은 토마토주스(1층)가 있는 상황
        LiveSimItem("b_under", "아몬드 빼빼로", "pepero_almond_front", [150.0, -520.0, -92.0, 0.0], is_backside=True, depth_layer=1),
        LiveSimItem("p_cover", "포스틱", "postick_front", [155.0, -515.0, -35.0, 0.0], is_backside=False, depth_layer=2),
        LiveSimItem("d_free", "토마토주스", "drink_front", [340.0, -470.0, -55.0, 90.0], is_backside=False, depth_layer=1),
    ]
    trace = h.run_cmd("입고 정리해줘", OrderConditions(intent="inbound", raw_text="입고 정리해줘"))
    assert trace.success is True, trace.message
    shelf_picks = [
        a for a in trace.executed_actions
        if a.action_type == "pick_place" and a.dest_pose[0] > 400.0
    ]
    assert len(shelf_picks) == 3
    # 1순위: 노출된 토마토주스(tier_2) -> 2순위: 빼빼로를 덮고 있는 포스틱(tier_1_1, Flip Zone 앞 tier_1_0 비움!) -> 3순위: 빼빼로(tier_3)
    assert shelf_picks[0].product_category in ("drink", "drink_lying")
    assert shelf_picks[1].product_category == "postick"
    assert shelf_picks[1].dest_pose[:2] == pytest.approx(h.tiers["tier_1"][1][:2])
    assert shelf_picks[2].product_category == "pepero_almond"
