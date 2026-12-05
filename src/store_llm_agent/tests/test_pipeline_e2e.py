"""STOREPLAN E2E 시나리오 테스트 (확정 3종 × 각 3개 실물 = 총 9개 상품 + 담배 기준)."""

from pathlib import Path
from types import SimpleNamespace

from store_llm_agent.core.action_domain import ActionDomain
from store_llm_agent.core.kg_manager import KGManager
from store_llm_agent.core.llm_parser import ItemCondition, LLMParser, OrderConditions
from store_llm_agent.core.mode_fsm import ModeFSM
from store_llm_agent.core.pipeline_engine import (
    StorePipelineEngine,
    load_buffer_slots,
    load_display_tiers,
    load_zone_bounds,
)
from store_llm_agent.core.symbolic_planner import SymbolicPlanner
from store_llm_agent.core.task_formalizer import Subgoal, TaskFormalizer, TaskSpec

WS_ROOT = Path(__file__).resolve().parents[3]
TTL_PATH = WS_ROOT / "config" / "ontology" / "store_ontology.ttl"
CATALOG_PATH = WS_ROOT / "config" / "products_catalog.yaml"
ZONES_PATH = WS_ROOT / "config" / "workspace_zones.yaml"


def _make_mock_parser(parsed_obj: OrderConditions) -> LLMParser:
    class _MockCompletions:
        def parse(self, **_kwargs):
            return SimpleNamespace(choices=[SimpleNamespace(message=SimpleNamespace(parsed=parsed_obj))])

    client = SimpleNamespace(beta=SimpleNamespace(chat=SimpleNamespace(completions=_MockCompletions())))
    return LLMParser(client=client)


def _make_mock_formalizer(spec_sequence: list[TaskSpec]) -> TaskFormalizer:
    idx = {"i": 0}

    class _MockCompletions:
        def parse(self, **_kwargs):
            cur = min(idx["i"], len(spec_sequence) - 1)
            idx["i"] += 1
            return SimpleNamespace(choices=[SimpleNamespace(message=SimpleNamespace(parsed=spec_sequence[cur]))])

    client = SimpleNamespace(beta=SimpleNamespace(chat=SimpleNamespace(completions=_MockCompletions())))
    return TaskFormalizer(client=client)


def _containers_ok() -> list[dict]:
    return [
        {"container_type": "checkout", "valid": True, "drop_pose_base": [300.0, -250.0, 80.0], "confidence": 0.99},
        {"container_type": "disposal", "valid": True, "drop_pose_base": [300.0, 250.0, 80.0], "confidence": 0.98},
    ]


def _build_engine(
    parsed_obj: OrderConditions,
    spec_sequence: list[TaskSpec],
    scan_sequence: list[tuple[list[dict], list[dict]]],
    mode_employee: bool = False,
    execute_fn=None,
) -> StorePipelineEngine:
    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH)
    fsm = ModeFSM(required_vest_frames=1)
    if mode_employee:
        fsm.update_vest_detection(True, 0.95, now=1.0)

    idx = {"i": 0}

    def scan_fn(_zone: str, _run_vlm: bool):
        cur = min(idx["i"], len(scan_sequence) - 1)
        idx["i"] += 1
        prods, conts = scan_sequence[cur]
        return True, "OK", prods, conts

    display_tiers = load_display_tiers(ZONES_PATH)
    domain = ActionDomain(
        display_tiers=display_tiers,
        buffer_slots=load_buffer_slots(ZONES_PATH),
        zone_bounds=load_zone_bounds(ZONES_PATH),
    )

    return StorePipelineEngine(
        kg_manager=kg,
        mode_fsm=fsm,
        llm_parser=_make_mock_parser(parsed_obj),
        task_formalizer=_make_mock_formalizer(spec_sequence),
        action_domain=domain,
        symbolic_planner=SymbolicPlanner(),
        scan_fn=scan_fn,
        execute_action_fn=execute_fn or (lambda _step: (True, "OK")),
        display_tiers=display_tiers,
    )


def test_e2e_1_normal_order() -> None:
    parsed = OrderConditions(intent="order", items=[ItemCondition(name="포스틱", quantity=1)])
    specs = [TaskSpec(intent="order", subgoals=[Subgoal(goal_type="in_container", track_id="t1", target="checkout")])]
    scan = [(
        [{
            "track_id": "t1", "product_name": "포스틱", "yolo_class": "postick_front",
            "is_backside": False, "pose_3d_base": [400.0, 100.0, 50.0, 0.0],
            "depth_layer": 1, "status": "Normal",
        }],
        _containers_ok(),
    )]
    engine = _build_engine(parsed, specs, scan)
    trace = engine.handle_command("포스틱 하나 줘", source="voice")

    assert trace.success is True
    assert [a.action_type for a in trace.executed_actions] == ["scan_pose", "pick_place", "home"]
    assert trace.executed_actions[1].product_category == "postick"
    snap = engine.build_ui_snapshot()
    assert set(snap.keys()) == {"mode", "inventory", "disposal_history", "kg_graph", "agent_log"}
    assert snap["inventory"] == []
    assert snap["kg_graph"]["stats"]["instance_count"] == 0


def test_e2e_2_expired_order_with_alternative() -> None:
    # 동일 품목 3개 진열 환경에서 만료된 포스틱(t1)은 폐기통으로, 정상 포스틱(t2)은 결제통으로 이동
    parsed = OrderConditions(
        intent="order",
        items=[ItemCondition(name="포스틱", category="봉지과자", quantity=1)],
    )
    specs = [
        TaskSpec(
            intent="order",
            subgoals=[
                Subgoal(goal_type="in_container", track_id="t1", target="disposal", reason="만료 폐기"),
                Subgoal(goal_type="in_container", track_id="t2", target="checkout", reason="정상 재고 전달"),
            ],
        )
    ]
    scan = [(
        [
            {
                "track_id": "t1", "product_name": "포스틱", "yolo_class": "postick_front",
                "is_backside": False, "pose_3d_base": [400.0, 100.0, 50.0, 0.0],
                "depth_layer": 1, "status": "Expired", "disposal_reason": "유통기한 만료",
            },
            {
                "track_id": "t2", "product_name": "포스틱", "yolo_class": "postick_front",
                "is_backside": False, "pose_3d_base": [450.0, 100.0, 50.0, 0.0],
                "depth_layer": 1, "status": "Normal",
            },
        ],
        _containers_ok(),
    )]
    engine = _build_engine(parsed, specs, scan)
    trace = engine.handle_command("포스틱 줘")

    assert trace.success is True
    assert [a.action_type for a in trace.executed_actions] == [
        "scan_pose", "pick_place", "home"
    ]
    assert trace.executed_actions[1].dest_pose[:3] == [300.0, -250.0, 80.0]  # 결제통만 실행
    notice = engine.consume_employee_disposal_notice()
    assert "포스틱" in notice and "유통기한 만료" in notice
    assert engine.consume_employee_disposal_notice() == ""  # 중복 안내 방지


def test_e2e_3_backside_reorient_then_rescan() -> None:
    parsed = OrderConditions(intent="order", items=[ItemCondition(name="아몬드 빼빼로", quantity=1)])
    specs = [
        TaskSpec(intent="order", subgoals=[Subgoal(goal_type="front_facing", track_id="t3")]),
        TaskSpec(intent="order", subgoals=[Subgoal(goal_type="in_container", track_id="t3", target="checkout")]),
    ]
    scan1 = (
        [{
            "track_id": "t3", "product_name": "", "yolo_class": "product_back",
            "is_backside": True, "pose_3d_base": [400.0, 0.0, 50.0, 0.0],
            "depth_layer": 1, "status": "NeedsReorientation",
        }],
        _containers_ok(),
    )
    scan2 = (
        [{
            "track_id": "t3", "product_name": "아몬드 빼빼로", "yolo_class": "pepero_almond_front",
            "is_backside": False, "pose_3d_base": [400.0, 0.0, 50.0, 0.0],
            "depth_layer": 1, "status": "Normal",
        }],
        _containers_ok(),
    )
    engine = _build_engine(parsed, specs, [scan1, scan2])
    trace = engine.handle_command("빼빼로 줘")

    assert trace.success is True
    assert [a.action_type for a in trace.executed_actions] == [
        "scan_pose", "reorient", "scan_pose", "pick_place", "home"
    ]


def test_e2e_4_customer_blocked_and_employee_dispose() -> None:
    parsed_inspect = OrderConditions(intent="inspect")
    engine_cust = _build_engine(
        parsed_inspect, [TaskSpec(intent="inspect")], [([], _containers_ok())], mode_employee=False
    )
    blocked = engine_cust.handle_command("매대 검수해줘")
    assert blocked.allowed is False
    assert blocked.executed_actions == []

    parsed_dispose = OrderConditions(intent="dispose")
    specs_dispose = [
        TaskSpec(intent="dispose", subgoals=[Subgoal(goal_type="in_container", track_id="t_exp", target="disposal")])
    ]
    scan_expired = [(
        [{
            "track_id": "t_exp", "product_name": "토마토주스", "yolo_class": "drink_front",
            "is_backside": False, "pose_3d_base": [400.0, 100.0, 50.0, 0.0],
            "depth_layer": 1, "status": "Expired", "disposal_reason": "유통기한 만료",
        }],
        _containers_ok(),
    )]
    engine_emp = _build_engine(parsed_dispose, specs_dispose, scan_expired, mode_employee=True)
    res = engine_emp.handle_command("만료된 거 폐기통에 버려줘")
    assert res.success is True
    assert [a.action_type for a in res.executed_actions] == ["scan_pose", "pick_place", "home"]
    assert res.executed_actions[1].dest_pose[:3] == [300.0, 250.0, 80.0]


def test_e2e_5_inbound_2layer_move_and_lifo_restore() -> None:
    parsed = OrderConditions(intent="inbound", items=[ItemCondition(name="아몬드 빼빼로", quantity=1)])
    specs = [
        TaskSpec(intent="inbound", subgoals=[Subgoal(goal_type="unblock_layer", track_id="b1")]),
        TaskSpec(
            intent="inbound",
            subgoals=[
                Subgoal(goal_type="on_tier_slot", track_id="target_a", target="tier_1_0"),
                Subgoal(goal_type="buffer_empty"),
            ],
        ),
    ]
    scan1 = (
        [{
            "track_id": "b1", "product_name": "토마토주스", "yolo_class": "drink_front",
            "is_backside": False, "pose_3d_base": [350.0, -500.0, -40.0, 0.0],
            "depth_layer": 2, "status": "Normal",
        }],
        _containers_ok(),
    )
    scan2 = (
        [
            {
                "track_id": "b1", "product_name": "토마토주스", "yolo_class": "drink_front",
                "is_backside": False, "pose_3d_base": [300.0, -280.0, 40.0, 0.0],
                "depth_layer": 1, "status": "Normal",
            },
            {
                "track_id": "target_a", "product_name": "아몬드 빼빼로", "yolo_class": "pepero_almond_front",
                "is_backside": False, "pose_3d_base": [350.0, -500.0, -70.0, 0.0],
                "depth_layer": 1, "status": "Normal",
            },
        ],
        _containers_ok(),
    )
    engine = _build_engine(parsed, specs, [scan1, scan2], mode_employee=True)
    trace = engine.handle_command("입고 상자에서 빼빼로 꺼내서 1단에 놓아줘")

    assert trace.success is True
    # 입고 정리는 진열대 배치 및 버퍼 복원 완료 후 곧바로 home 복귀로 종료한다
    expected_actions = ["scan_inbound_pose", "move_to_buffer", "scan_inbound_pose", "pick_place", "restore_from_buffer", "home"]
    assert [a.action_type for a in trace.executed_actions] == expected_actions


def test_e2e_6_safety_stop_on_invalid_container() -> None:
    parsed = OrderConditions(intent="order", items=[ItemCondition(name="포스틱", quantity=1)])
    specs = [TaskSpec(intent="order", subgoals=[Subgoal(goal_type="in_container", track_id="t1", target="checkout")])]
    bad_cont = [{"container_type": "checkout", "valid": False, "drop_pose_base": [0.0, 0.0, 0.0], "confidence": 0.1}]
    scan = [(
        [{
            "track_id": "t1", "product_name": "포스틱", "yolo_class": "postick_front",
            "is_backside": False, "pose_3d_base": [400.0, 100.0, 50.0, 0.0],
            "depth_layer": 1, "status": "Normal",
        }],
        bad_cont,
    )]
    engine = _build_engine(parsed, specs, scan)
    trace = engine.handle_command("포스틱 줘")

    assert trace.safety_stop is True
    assert trace.success is False
    assert [a.action_type for a in trace.executed_actions] == ["scan_pose"]


def test_e2e_7_multi_qty_same_species_order_with_reorient_and_rescan() -> None:
    # 동일 품목(포스틱 2개) 복수 주문 + 1개 뒷면 뒤집기 검증
    parsed = OrderConditions(intent="order", items=[ItemCondition(name="포스틱", quantity=2)])
    specs = [
        TaskSpec(
            intent="order",
            subgoals=[
                Subgoal(goal_type="in_container", track_id="t1", target="checkout"),
                Subgoal(goal_type="front_facing", track_id="t2"),
            ],
        ),
        TaskSpec(
            intent="order",
            subgoals=[Subgoal(goal_type="in_container", track_id="t2", target="checkout")],
        ),
    ]
    scan1 = (
        [
            {
                "track_id": "t1", "product_name": "포스틱", "yolo_class": "postick_front",
                "is_backside": False, "pose_3d_base": [400.0, 100.0, 50.0, 0.0],
                "depth_layer": 1, "status": "Normal",
            },
            {
                "track_id": "t2", "product_name": "", "yolo_class": "product_back",
                "is_backside": True, "pose_3d_base": [400.0, 0.0, 50.0, 0.0],
                "depth_layer": 1, "status": "NeedsReorientation",
            },
        ],
        _containers_ok(),
    )
    scan2 = (
        [
            {
                "track_id": "t2", "product_name": "포스틱", "yolo_class": "postick_front",
                "is_backside": False, "pose_3d_base": [400.0, 0.0, 50.0, 0.0],
                "depth_layer": 1, "status": "Normal",
            },
        ],
        _containers_ok(),
    )
    engine = _build_engine(parsed, specs, [scan1, scan2])
    trace = engine.handle_command("포스틱 두 개 줘")

    assert trace.success is True
    assert [a.action_type for a in trace.executed_actions] == [
        "scan_pose", "pick_place", "reorient", "scan_pose", "pick_place", "home"
    ]
    assert trace.executed_actions[1].track_id == "t1"
    assert trace.executed_actions[2].track_id == "t2"
    assert trace.executed_actions[4].track_id == "t2"


def test_e2e_8_out_of_stock_returns_success_false() -> None:
    parsed = OrderConditions(intent="order", items=[ItemCondition(name="토마토주스", quantity=1)])
    specs = [TaskSpec(intent="order", subgoals=[], unfulfillable_reason="토마토주스 품절")]
    scan = [([], _containers_ok())]
    engine = _build_engine(parsed, specs, scan)
    trace = engine.handle_command("토마토주스 하나 줘")

    assert trace.success is False
    assert trace.safety_stop is False
    assert [a.action_type for a in trace.executed_actions] == ["scan_pose", "home"]


def test_e2e_9_remote_auth_product_and_remote_intent_blocked() -> None:
    parsed_tobacco = OrderConditions(intent="order", items=[ItemCondition(name="담배", quantity=1)])
    engine = _build_engine(parsed_tobacco, [TaskSpec(intent="order")], [([], _containers_ok())])
    res_tobacco = engine.handle_command("담배 하나 줘")
    assert res_tobacco.allowed is False
    assert res_tobacco.success is False
    assert res_tobacco.executed_actions == []
    assert "원격 관리자 인증" in res_tobacco.message

    parsed_remote = OrderConditions(intent="remote")
    engine_remote = _build_engine(parsed_remote, [TaskSpec(intent="remote")], [([], _containers_ok())])
    res_remote = engine_remote.handle_command("원격 제어 켜줘")
    assert res_remote.allowed is False
    assert res_remote.success is False
    assert res_remote.executed_actions == []
    assert "verify_remote_key" in res_remote.message


def test_e2e_10_safety_stop_on_j6_limit_violation() -> None:
    parsed = OrderConditions(intent="order", items=[ItemCondition(name="아몬드 빼빼로", quantity=1)])
    specs = [TaskSpec(intent="order", subgoals=[Subgoal(goal_type="in_container", track_id="t1", target="checkout")])]
    scan = [(
        [{
            "track_id": "t1", "product_name": "아몬드 빼빼로", "yolo_class": "pepero_almond_front",
            "is_backside": False, "pose_3d_base": [400.0, 100.0, 50.0, 0.0],
            "depth_layer": 1, "status": "Normal",
        }],
        _containers_ok(),
    )]

    def exec_fail_j6(step):
        if step.action_type == "pick_place":
            return False, "J6_LIMIT_VIOLATION"
        return True, "OK"

    engine = _build_engine(parsed, specs, scan, execute_fn=exec_fail_j6)
    trace = engine.handle_command("빼빼로 줘")
    assert trace.success is False
    assert trace.safety_stop is True


def test_e2e_11_grasp_fail_retries_once_after_rescan_and_out_of_reach_stops() -> None:
    parsed = OrderConditions(intent="order", items=[ItemCondition(name="토마토주스", quantity=1)])
    specs = [
        TaskSpec(intent="order", subgoals=[Subgoal(goal_type="in_container", track_id="t1", target="checkout")]),
        TaskSpec(intent="order", subgoals=[Subgoal(goal_type="in_container", track_id="t1", target="checkout")]),
    ]
    scan = [(
        [{
            "track_id": "t1", "product_name": "토마토주스", "yolo_class": "drink_front",
            "is_backside": False, "pose_3d_base": [400.0, 100.0, 50.0, 0.0],
            "depth_layer": 1, "status": "Normal",
        }],
        _containers_ok(),
    )]

    attempts = {"pick": 0}

    def exec_grasp_once(step):
        if step.action_type == "pick_place":
            attempts["pick"] += 1
            if attempts["pick"] == 1:
                return False, "GRASP_FAIL"
        return True, "OK"

    engine_retry = _build_engine(parsed, specs, scan, execute_fn=exec_grasp_once)
    res_retry = engine_retry.handle_command("토마토주스 줘")
    assert res_retry.success is True
    assert [a.action_type for a in res_retry.executed_actions] == [
        "scan_pose", "pick_place", "scan_pose", "pick_place", "home"
    ]

    engine_fail2 = _build_engine(
        parsed, specs, scan,
        execute_fn=lambda step: (False, "GRASP_FAIL") if step.action_type == "pick_place" else (True, "OK"),
    )
    res_fail2 = engine_fail2.handle_command("토마토주스 줘")
    assert res_fail2.success is False
    assert [a.action_type for a in res_fail2.executed_actions] == [
        "scan_pose", "pick_place", "scan_pose", "pick_place"
    ]

    engine_oor = _build_engine(
        parsed, specs, scan,
        execute_fn=lambda step: (False, "OUT_OF_REACH") if step.action_type == "pick_place" else (True, "OK"),
    )
    res_oor = engine_oor.handle_command("토마토주스 줘")
    assert res_oor.success is False
    assert [a.action_type for a in res_oor.executed_actions] == ["scan_pose", "pick_place"]


def test_e2e_12_inbound_3tier_sorting_with_backside_rescan() -> None:
    parsed = OrderConditions(intent="inbound", sort_by="category", sort_order="asc")
    specs = [
        TaskSpec(
            intent="inbound",
            subgoals=[
                Subgoal(goal_type="on_tier_slot", track_id="in1", target="tier_1_0"),
                Subgoal(goal_type="on_tier_slot", track_id="in4", target="tier_2_0"),
                Subgoal(goal_type="front_facing", track_id="in7"),
            ],
            reasoning="카테고리별 정렬: 1단 아몬드 빼빼로(박스), 2단 포스틱(봉지), 3단 토마토주스",
        ),
        TaskSpec(
            intent="inbound",
            subgoals=[Subgoal(goal_type="on_tier_slot", track_id="in7", target="tier_3_0")],
            reasoning="뒷면 판별 완료(토마토주스) → 3단 배치",
        ),
    ]
    scan1 = (
        [
            {
                "track_id": "in1", "product_name": "아몬드 빼빼로", "yolo_class": "pepero_almond_front",
                "is_backside": False, "pose_3d_base": [150.0, -480.0, -70.0, 0.0], "depth_layer": 1, "status": "Normal",
            },
            {
                "track_id": "in4", "product_name": "포스틱", "yolo_class": "postick_front",
                "is_backside": False, "pose_3d_base": [220.0, -480.0, -70.0, 0.0], "depth_layer": 1, "status": "Normal",
            },
            {
                "track_id": "in7", "product_name": "", "yolo_class": "product_back",
                "is_backside": True, "pose_3d_base": [290.0, -480.0, -70.0, 0.0], "depth_layer": 1,
                "status": "NeedsReorientation",
            },
        ],
        _containers_ok(),
    )
    scan2 = (
        [
            {
                "track_id": "in1", "product_name": "아몬드 빼빼로", "yolo_class": "pepero_almond_front",
                "is_backside": False, "pose_3d_base": [445.5, -6.2, 15.0, 0.0], "depth_layer": 1, "status": "Normal",
            },
            {
                "track_id": "in4", "product_name": "포스틱", "yolo_class": "postick_front",
                "is_backside": False, "pose_3d_base": [663.0, 9.8, 120.0, 0.0], "depth_layer": 1, "status": "Normal",
            },
            {
                "track_id": "in7", "product_name": "토마토주스", "yolo_class": "drink_front",
                "is_backside": False, "pose_3d_base": [290.0, -480.0, -70.0, 0.0], "depth_layer": 1, "status": "Normal",
            },
        ],
        _containers_ok(),
    )

    engine = _build_engine(parsed, specs, [scan1, scan2], mode_employee=True)
    trace = engine.handle_command("카테고리별로 3단 진열대 정리해줘")

    assert trace.success is True
    expected_actions = ["scan_inbound_pose", "pick_place", "pick_place", "reorient", "scan_inbound_pose", "pick_place", "home"]
    assert [a.action_type for a in trace.executed_actions] == expected_actions
    assert trace.executed_actions[5].dest_pose == [498.1, 197.6, 168.3, 180.0]  # tier_3_0


def test_e2e_13_tier3_high_backside_reorient_via_buffer_and_restore() -> None:
    parsed = OrderConditions(intent="inspect")
    specs = [
        TaskSpec(intent="inspect", subgoals=[Subgoal(goal_type="front_facing", track_id="t_high")]),
        TaskSpec(intent="inspect", subgoals=[Subgoal(goal_type="buffer_empty")]),
    ]
    scan1 = (
        [{
            "track_id": "t_high", "product_name": "", "yolo_class": "product_back",
            "is_backside": True, "pose_3d_base": [520.0, 0.0, 240.0, 0.0],  # tier_3_1 (Z=240 > 200)
            "depth_layer": 1, "status": "NeedsReorientation",
        }],
        _containers_ok(),
    )
    scan2 = (
        [{
            "track_id": "t_high", "product_name": "토마토주스", "yolo_class": "drink_front",
            "is_backside": False, "pose_3d_base": [300.0, -280.0, 40.0, 0.0],  # buffer_0
            "depth_layer": 1, "status": "Normal",
        }],
        _containers_ok(),
    )

    engine = _build_engine(parsed, specs, [scan1, scan2], mode_employee=True)
    trace = engine.handle_command("3단 진열대 검수해줘")

    assert trace.success is True
    assert [a.action_type for a in trace.executed_actions] == [
        "scan_pose", "move_to_buffer", "reorient", "scan_pose", "restore_from_buffer", "home"
    ]
    assert trace.executed_actions[4].dest_pose == [520.0, 0.0, 240.0, 0.0]  # 원래 tier_3_1 복원


def test_paths_and_vest_payload_helpers() -> None:
    import pytest
    from store_llm_agent.core.paths import find_workspace_root

    root = find_workspace_root()
    assert (root / "config" / "workspace_zones.yaml").is_file()

    pytest.importorskip("rclpy")
    from store_llm_agent.nodes.orchestrator import parse_vest_payload

    assert parse_vest_payload('{"detected": true, "confidence": 0.91}') == (True, 0.91)
    assert parse_vest_payload('{"detected": true, "conf": 0.88}') == (True, 0.88)


def test_e2e_14_clarification_for_ambiguous_noise_and_followup() -> None:
    # 1) 이해 불가 발화 -> 0스텝 역질문
    parsed_noise = OrderConditions(
        intent="clarify",
        clarification_reason="매장 카탈로그와 무관한 발화",
        clarification_question="말씀하신 내용을 이해하지 못했습니다. 다시 말씀해 주세요.",
    )
    eng_noise = _build_engine(parsed_noise, [TaskSpec(intent="order")], [([], _containers_ok())])
    tr_noise = eng_noise.handle_command("기가 막힐 toys", source="voice")
    assert tr_noise.needs_clarification is True
    assert tr_noise.executed_actions == []
    assert tr_noise.inferred_candidates == []

    # 2) 단일 상품(quantity=1) 상위 카테고리('과자') 다중 매칭 -> 온톨로지 확인질문 후 다음 턴 응답 연동
    calls: list[dict] = []
    responses = [
        OrderConditions(intent="order", items=[ItemCondition(category="과자", quantity=1)]),
        OrderConditions(intent="order", items=[ItemCondition(name="아몬드 빼빼로", quantity=1)]),
    ]

    class _SeqCompletions:
        def parse(self, **kwargs):
            calls.append(kwargs)
            parsed = responses[min(len(calls) - 1, len(responses) - 1)]
            return SimpleNamespace(choices=[SimpleNamespace(message=SimpleNamespace(parsed=parsed))])

    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH)
    tiers = load_display_tiers(ZONES_PATH)
    domain = ActionDomain(
        display_tiers=tiers,
        buffer_slots=load_buffer_slots(ZONES_PATH),
        zone_bounds=load_zone_bounds(ZONES_PATH),
    )
    eng = StorePipelineEngine(
        kg_manager=kg,
        mode_fsm=ModeFSM(),
        llm_parser=LLMParser(client=SimpleNamespace(beta=SimpleNamespace(chat=SimpleNamespace(completions=_SeqCompletions())))),
        task_formalizer=_make_mock_formalizer(
            [TaskSpec(intent="order", subgoals=[Subgoal(goal_type="in_container", track_id="t1", target="checkout")])]
        ),
        action_domain=domain,
        symbolic_planner=SymbolicPlanner(),
        scan_fn=lambda _z, _r: (
            True,
            "OK",
            [{
                "track_id": "t1", "product_name": "아몬드 빼빼로", "yolo_class": "pepero_almond_front",
                "is_backside": False, "pose_3d_base": [400.0, 100.0, 50.0, 0.0],
                "depth_layer": 1, "status": "Normal",
            }],
            _containers_ok(),
        ),
        execute_action_fn=lambda _s: (True, "OK"),
        display_tiers=tiers,
    )

    tr1 = eng.handle_command("과자 하나 줘", source="voice")
    assert tr1.needs_clarification is True
    assert tr1.executed_actions == []
    assert set(tr1.inferred_candidates) == {"포스틱", "아몬드 빼빼로"}

    tr2 = eng.handle_command("아몬드 빼빼로로 줘", source="voice")
    assert tr2.success is True
    assert tr2.needs_clarification is False
    assert [a.action_type for a in tr2.executed_actions] == ["scan_pose", "pick_place", "home"]
    assert "previous_clarification" in calls[1]["messages"][0]["content"]


def test_e2e_cluttered_inbound_det0_reuse_and_flip_zone_preserves_occupied_slots() -> None:
    from store_llm_agent.core.pipeline_engine import load_flip_zone

    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH, zones_yaml=ZONES_PATH)
    fsm = ModeFSM()
    fsm.set_employee_mode(True)
    tiers = load_display_tiers(ZONES_PATH)
    domain = ActionDomain(
        display_tiers=tiers,
        buffer_slots=load_buffer_slots(ZONES_PATH),
        zone_bounds=load_zone_bounds(ZONES_PATH),
        flip_zone=load_flip_zone(ZONES_PATH),
    )

    inbound_scans = iter([
        [
            {
                "track_id": "det_0", "product_name": "포스틱", "yolo_class": "postick_front",
                "is_backside": False, "pose_3d_base": [230.0, -485.0, -60.0, 0.0],
                "depth_layer": 2, "status": "Normal",
            },
            {
                "track_id": "det_1", "product_name": "", "yolo_class": "product_back",
                "is_backside": True, "pose_3d_base": [150.0, -485.0, -95.0, 0.0],
                "depth_layer": 1, "status": "NeedsReorientation",
            },
        ],
        # 첫 상품(det_0) 수거 후 남은 상품이 새 스캔에서 동일 ID 'det_0'으로 들어오는 실기 상황 재현
        [
            {
                "track_id": "det_0", "product_name": "", "yolo_class": "product_back",
                "is_backside": True, "pose_3d_base": [150.0, -485.0, -95.0, 0.0],
                "depth_layer": 1, "status": "NeedsReorientation",
            },
        ],
        [],
    ])
    flip_scans = iter([
        [{
            "track_id": "det_0", "product_name": "", "yolo_class": "product_back",
            "is_backside": True, "pose_3d_base": [250.1, -14.9, 15.0, 0.0],
            "depth_layer": 1, "status": "NeedsReorientation",
        }],
        [{
            "track_id": "det_0", "product_name": "포스틱", "yolo_class": "postick_front",
            "is_backside": False, "pose_3d_base": [250.1, -14.9, 15.0, 0.0],
            "depth_layer": 1, "status": "Normal",
        }],
    ])

    placed_display: list[dict] = []

    def exec_fn(step):
        if step.action_type == "pick_place" and step.dest_pose[0] > 400.0:
            placed_display.append({
                "track_id": f"disp_{len(placed_display)}",
                "product_name": "포스틱",
                "yolo_class": "postick_front",
                "is_backside": False,
                "pose_3d_base": [step.dest_pose[0], step.dest_pose[1], step.dest_pose[2], 90.0],
                "depth_layer": 1,
                "status": "Normal",
            })
        return True, "OK"

    def scan_fn(zone: str, _run_vlm: bool):
        if zone == "inbound":
            return True, "OK", next(inbound_scans, []), _containers_ok()
        if zone == "flip_zone":
            return True, "OK", next(flip_scans, []), _containers_ok()
        # _align_tier_1_postick용 빠른 display 스캔(실제 안착된 포스틱 관측 반환)
        return True, "OK", list(placed_display), _containers_ok()

    specs = [
        TaskSpec(
            intent="inbound",
            subgoals=[
                Subgoal(goal_type="front_facing", track_id="det_1", reason="뒷면 반전"),
                Subgoal(goal_type="on_tier_slot", track_id="det_0", target="tier_1_0", reason="1단 배치"),
            ],
        ),
        TaskSpec(
            intent="inbound",
            subgoals=[Subgoal(goal_type="front_facing", track_id="det_0", reason="뒷면 반전")],
        ),
        TaskSpec(intent="inbound", subgoals=[]),
    ]

    eng = StorePipelineEngine(
        kg_manager=kg,
        mode_fsm=fsm,
        llm_parser=_make_mock_parser(OrderConditions(intent="inbound", raw_text="입고 정리해줘")),
        task_formalizer=_make_mock_formalizer(specs),
        action_domain=domain,
        symbolic_planner=SymbolicPlanner(),
        scan_fn=scan_fn,
        execute_action_fn=exec_fn,
        display_tiers=tiers,
    )
    tr = eng.handle_command("입고 정리해줘", source="text")
    assert tr.success is True
    tier_drops = [
        tuple(round(v, 1) for v in a.dest_pose[:2])
        for a in tr.executed_actions
        if a.action_type == "pick_place" and a.dest_pose[0] > 400.0
    ]
    # Flip Zone 작업 공간 확보를 위해 첫 포스틱은 바깥쪽 tier_1_1(459.3, -202.5)에 먼저 채우고,
    # 두 번째 포스틱은 남은 빈 슬롯 tier_1_0(445.5, -6.2)에 배치되어야 한다.
    assert tier_drops == [(459.3, -202.5), (445.5, -6.2)]
    snap = eng.build_ui_snapshot()
    assert len(snap["inventory"]) == 2


def test_e2e_staged_backside_keeps_inbound_identity_without_overriding_front():
    from store_llm_agent.core.pipeline_engine import load_flip_zone

    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH, zones_yaml=ZONES_PATH)
    fsm = ModeFSM()
    fsm.set_employee_mode(True)
    tiers = load_display_tiers(ZONES_PATH)
    domain = ActionDomain(display_tiers=tiers, zone_bounds=load_zone_bounds(ZONES_PATH),
                          flip_zone=load_flip_zone(ZONES_PATH))
    inbound = [{
        "track_id": "incoming", "product_name": "아몬드 빼빼로", "yolo_class": "product_back",
        "is_backside": True, "status": "NeedsReorientation", "pose_3d_base": [240, -470, -80, 0],
    }]
    staged = iter([
        {
            "track_id": "flip1", "product_name": "drink_standing", "yolo_class": "product_back",
            "is_backside": True, "status": "NeedsReorientation", "pose_3d_base": [275, 0, 40, 0],
        },
        {
            "track_id": "flip2", "product_name": "포스틱", "yolo_class": "postick_front",
            "is_backside": False, "status": "Normal", "pose_3d_base": [275, 0, 35, 0],
        },
    ])
    moves = []
    placed = []

    def scan(zone, _run_vlm):
        if zone == "flip_zone":
            detection = next(staged, None)
            return True, "OK", [detection] if detection else [], _containers_ok()
        if zone == "inbound":
            return True, "OK", inbound, _containers_ok()
        return True, "OK", placed, _containers_ok()

    def execute(step):
        moves.append(step)
        if step.action_type == "pick_place" and step.dest_pose[0] > 400:
            placed.append({
                "track_id": "display", "product_name": "포스틱", "yolo_class": "postick_front",
                "status": "Normal", "pose_3d_base": step.dest_pose,
            })
        return True, "OK"

    engine = StorePipelineEngine(
        kg_manager=kg, mode_fsm=fsm,
        llm_parser=_make_mock_parser(OrderConditions(intent="inbound", raw_text="입고 정리해줘")),
        task_formalizer=_make_mock_formalizer([TaskSpec(intent="inbound", subgoals=[
            Subgoal(goal_type="front_facing", track_id="incoming"),
        ])]),
        action_domain=domain, symbolic_planner=SymbolicPlanner(), scan_fn=scan,
        execute_action_fn=execute, display_tiers=tiers,
    )
    trace = engine.handle_command("입고 정리해줘", source="text")
    assert trace.success, trace.logs
    assert sum("[FLIP_CONTEXT_KEEP]" in line for line in trace.logs) == 1
    assert [step.product_category for step in moves if step.action_type == "reorient"] == ["pepero_almond"]
    assert [step.product_category for step in moves if step.action_type == "pick_place"] == ["pepero_almond", "postick"]


def test_e2e_stacked_lying_drink_rescans_flip_zone_then_uses_tier2():
    from store_llm_agent.core.pipeline_engine import load_flip_zone

    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH, zones_yaml=ZONES_PATH)
    fsm = ModeFSM()
    fsm.set_employee_mode(True)
    tiers = load_display_tiers(ZONES_PATH)
    domain = ActionDomain(display_tiers=tiers, zone_bounds=load_zone_bounds(ZONES_PATH),
                          flip_zone=load_flip_zone(ZONES_PATH))
    drink = {"track_id": "drink", "product_name": "drink_lying", "yolo_class": "drink_front", "status": "Normal"}
    scans = iter([[dict(drink, depth_layer=2, pose_3d_base=[240, -470, -29, 0])], []])
    calls = []

    def scan(zone, _run_vlm):
        calls.append(zone)
        if zone == "inbound":
            products = next(scans, [])
        elif zone == "flip_zone":
            products = [dict(drink, pose_3d_base=[275.1, 0.1, 59, 0])]
        else:
            products = [dict(drink, pose_3d_base=[655, 9.8, 170, 90])]
        return True, "OK", products, _containers_ok()

    engine = StorePipelineEngine(
        kg_manager=kg, mode_fsm=fsm,
        llm_parser=_make_mock_parser(OrderConditions(intent="inbound", raw_text="입고 정리해줘")),
        task_formalizer=_make_mock_formalizer([
            TaskSpec(intent="inbound", subgoals=[Subgoal(goal_type="on_tier_slot", track_id="drink", target="tier_2_0")]),
            TaskSpec(intent="inbound", subgoals=[]),
        ]),
        action_domain=domain, symbolic_planner=SymbolicPlanner(), scan_fn=scan,
        execute_action_fn=lambda step: (True, "OK"), display_tiers=tiers,
    )
    trace = engine.handle_command("입고 정리해줘", source="text")
    assert trace.success, trace.message
    assert calls[:2] == ["inbound", "flip_zone"]
    actions = [step for step in trace.executed_actions if step.action_type in ("pick_place", "reorient")]
    assert [step.action_type for step in actions] == ["pick_place", "pick_place"]
    assert actions[0].dest_pose == [275.1, 0.1, 15.0, 0.0]
    assert actions[1].target_pose == [275.1, 0.1, 59.0, 0.0]
    assert actions[1].dest_pose == tiers["tier_2"][0]
    assert any(step.action_type == "align_drink" for step in trace.executed_actions)


def test_inbound_postick_never_nudges_wall_and_uninspected_back_drink_not_normal() -> None:
    from store_llm_agent.core.pipeline_engine import PipelineTrace, load_flip_zone

    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH, zones_yaml=ZONES_PATH)
    fsm = ModeFSM()
    fsm.set_employee_mode(True)
    tiers = load_display_tiers(ZONES_PATH)
    domain = ActionDomain(
        display_tiers=tiers,
        buffer_slots=load_buffer_slots(ZONES_PATH),
        zone_bounds=load_zone_bounds(ZONES_PATH),
        flip_zone=load_flip_zone(ZONES_PATH),
    )
    # 1) 벽에 바짝 붙은 포스틱도 입고상자에서 nudge_from_wall을 절대 호출하면 안 된다.
    kg.sync_from_scan(
        [{
            "track_id": "p_wall", "product_name": "포스틱", "yolo_class": "postick_front",
            "is_backside": False, "status": "Normal", "depth_layer": 1,
            "pose_3d_base": [45.0, -350.0, -68.0, 0.0],
        }],
        _containers_ok(),
        observed_zone="inbound",
    )
    ws = domain.build_world_state(kg.get_world_state_snapshot(display_tiers=tiers))
    engine = StorePipelineEngine(
        kg_manager=kg, mode_fsm=fsm,
        llm_parser=_make_mock_parser(OrderConditions(intent="inbound")),
        task_formalizer=_make_mock_formalizer([]),
        action_domain=domain, symbolic_planner=SymbolicPlanner(),
        scan_fn=lambda _z, _v: (True, "OK", [], _containers_ok()),
        execute_action_fn=lambda _s: (True, "OK"),
        display_tiers=tiers,
    )
    trace = PipelineTrace(input_text="입고", source="text", mode="EMPLOYEE")
    assert engine._maybe_nudge_wall_item(
        trace,
        [Subgoal(goal_type="on_tier_slot", track_id="p_wall", target="tier_1_1")],
        ws,
        {},
    ) is False

    # 2) ENABLE_DRINK_REORIENT=False일 때 미검수 뒷면 음료는 Normal이 아니라 Unjudgeable로 유지되어야 한다.
    kg.sync_from_scan(
        [{
            "track_id": "d_back", "product_name": "drink_lying", "yolo_class": "product_back",
            "is_backside": True, "status": "NeedsReorientation", "depth_layer": 1,
            "pose_3d_base": [655.0, 9.8, 170.0, 90.0],
        }],
        _containers_ok(),
        observed_zone="all",
    )
    ws_drink = domain.build_world_state(kg.get_world_state_snapshot(display_tiers=tiers))
    drink_state = ws_drink.get_product("d_back")
    assert drink_state is not None
    assert drink_state.is_backside is False
    assert drink_state.status == "Unjudgeable"


def test_flip_zone_never_sends_reorient_when_skewed_over_30_deg() -> None:
    from store_llm_agent.core.pipeline_engine import load_flip_zone

    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH, zones_yaml=ZONES_PATH)
    fsm = ModeFSM()
    fsm.set_employee_mode(True)
    tiers = load_display_tiers(ZONES_PATH)
    domain = ActionDomain(
        display_tiers=tiers,
        buffer_slots=load_buffer_slots(ZONES_PATH),
        zone_bounds=load_zone_bounds(ZONES_PATH),
        flip_zone=load_flip_zone(ZONES_PATH),
    )
    in_scans = iter([
        [{
            "track_id": "p_back", "product_name": "포스틱", "yolo_class": "product_back",
            "robot_product_key": "postick", "is_backside": True, "status": "NeedsReorientation",
            "depth_layer": 1, "pose_3d_base": [182.4, -452.4, -10.8, 1.9],
        }],
        [],
    ])
    # Flip Zone에서 계속 87.4°로 남는 최악 상황: 3회까지 재정렬만 시도하고 INVALID_POSE reorient는 호출하지 않는다.
    flip_item = {
        "track_id": "fz_p", "product_name": "포스틱", "yolo_class": "product_back",
        "is_backside": True, "status": "NeedsReorientation",
        "pose_3d_base": [219.8, -113.3, 51.6, 87.4],
    }

    def scan(zone, _run_vlm):
        if zone == "inbound":
            return True, "OK", next(in_scans, []), _containers_ok()
        return True, "OK", [dict(flip_item)], _containers_ok()

    engine = StorePipelineEngine(
        kg_manager=kg, mode_fsm=fsm,
        llm_parser=_make_mock_parser(OrderConditions(intent="inbound", raw_text="입고 정리해줘")),
        task_formalizer=_make_mock_formalizer([
            TaskSpec(intent="inbound", subgoals=[Subgoal(goal_type="front_facing", track_id="p_back")]),
        ]),
        action_domain=domain, symbolic_planner=SymbolicPlanner(),
        scan_fn=scan, execute_action_fn=lambda _s: (True, "OK"), display_tiers=tiers,
    )
    trace = engine.handle_command("입고 정리해줘", source="text")
    assert not trace.success
    assert "±30°" in trace.message
    assert not any(step.action_type == "reorient" for step in trace.executed_actions)
    assert sum(step.action_type == "pick_place" for step in trace.executed_actions) == 4  # inbound + recenter 3회


def test_orchestrator_boot_global_scan_runs_once_when_ready():
    import threading
    from types import SimpleNamespace
    from store_llm_agent.core.mode_fsm import ModeFSM
    from store_llm_agent.nodes.orchestrator import OrchestratorNode

    executed = []
    timer_cancelled = []
    node = SimpleNamespace(
        _auto_global_scan_on_boot=True,
        _auto_global_scan_delay_sec=0.0,
        _boot_scan_started=False,
        _boot_scan_done=False,
        _world_snapshot_seen=False,
        _boot_scan_timer=SimpleNamespace(cancel=lambda: timer_cancelled.append(True)),
        _emergency_stopped=False,
        _fsm=ModeFSM(),
        _cmd_lock=threading.Lock(),
        _scan_client=SimpleNamespace(service_is_ready=lambda: False),
        _robot_client=SimpleNamespace(server_is_ready=lambda: False),
        _call_execute_robot_task=lambda step: (executed.append(step.action_type), (True, "OK"))[1],
        _publish_ui_snapshot=lambda: None,
        get_logger=lambda: SimpleNamespace(info=lambda _m: None, warning=lambda _m: None),
    )

    # 1) 서비스/액션 미준비 상태에서는 실행하지 않음
    OrchestratorNode._check_boot_global_scan(node)
    assert not node._boot_scan_started and not executed

    # 2) 준비 완료 시 1회 전체 스캔(home -> scan_global_pose -> home) 실행
    node._scan_client = SimpleNamespace(service_is_ready=lambda: True)
    node._robot_client = SimpleNamespace(server_is_ready=lambda: True)
    node._boot_scan_started = True
    OrchestratorNode._run_boot_global_scan(node)
    assert executed == ["home", "scan_global_pose", "home"]
    assert node._boot_scan_done is True

    # 3) 이미 완료되었거나 스냅샷 수신 후에는 재실행하지 않음
    node._boot_scan_started = False
    OrchestratorNode._check_boot_global_scan(node)
    assert executed == ["home", "scan_global_pose", "home"]
    assert timer_cancelled == [True]


def test_flip_zone_follows_scan_front_without_forced_reorient() -> None:
    from store_llm_agent.core.pipeline_engine import load_flip_zone

    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH, zones_yaml=ZONES_PATH)
    fsm = ModeFSM()
    fsm.set_employee_mode(True)
    tiers = load_display_tiers(ZONES_PATH)
    domain = ActionDomain(
        display_tiers=tiers,
        buffer_slots=load_buffer_slots(ZONES_PATH),
        zone_bounds=load_zone_bounds(ZONES_PATH),
        flip_zone=load_flip_zone(ZONES_PATH),
    )
    in_scans = iter([
        [{
            "track_id": "p_in", "product_name": "아몬드 빼빼로", "yolo_class": "product_back",
            "robot_product_key": "pepero_almond", "is_backside": True, "status": "NeedsReorientation",
            "depth_layer": 1, "pose_3d_base": [295.8, -480.4, 12.3, 64.0],
        }],
        [],
    ])
    flip_item = {
        "track_id": "fz_front", "product_name": "아몬드 빼빼로", "yolo_class": "pepero_almond_front",
        "is_backside": False, "status": "Normal",
        "pose_3d_base": [275.0, 0.5, 25.0, -2.0],
    }

    def scan(zone, _run_vlm):
        if zone == "inbound":
            return True, "OK", next(in_scans, []), _containers_ok()
        if zone == "flip_zone":
            return True, "OK", [dict(flip_item)], _containers_ok()
        return True, "OK", [dict(flip_item, pose_3d_base=list(tiers["tier_3"][0]))], _containers_ok()

    engine = StorePipelineEngine(
        kg_manager=kg, mode_fsm=fsm,
        llm_parser=_make_mock_parser(OrderConditions(intent="inbound", raw_text="입고 정리해줘")),
        task_formalizer=_make_mock_formalizer([
            TaskSpec(intent="inbound", subgoals=[Subgoal(goal_type="on_tier_slot", track_id="p_in", target="tier_3_0")]),
            TaskSpec(intent="inbound", subgoals=[]),
        ]),
        action_domain=domain, symbolic_planner=SymbolicPlanner(),
        scan_fn=scan, execute_action_fn=lambda _s: (True, "OK"), display_tiers=tiers,
    )
    trace = engine.handle_command("입고 정리해줘", source="text")
    assert trace.success, trace.message
    assert not any(step.action_type == "reorient" for step in trace.executed_actions)
    places = [step for step in trace.executed_actions if step.action_type == "pick_place"]
    assert len(places) == 2
    assert places[1].dest_pose == list(tiers["tier_3"][0])


def test_global_scan_updates_ontology_so_inbound_avoids_occupied_shelf_slots() -> None:
    from types import SimpleNamespace
    from store_llm_agent.core.pipeline_engine import load_flip_zone
    from store_llm_agent.nodes.orchestrator import OrchestratorNode

    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH, zones_yaml=ZONES_PATH)
    fsm = ModeFSM()
    fsm.set_employee_mode(True)
    tiers = load_display_tiers(ZONES_PATH)
    domain = ActionDomain(
        display_tiers=tiers,
        buffer_slots=load_buffer_slots(ZONES_PATH),
        zone_bounds=load_zone_bounds(ZONES_PATH),
        flip_zone=load_flip_zone(ZONES_PATH),
    )

    # 부팅 전체 스캔(scan_global_pose -> global_cached) 시 tier_3_0에 기존 아몬드 빼빼로가 이미 놓여 있었음을 온톨로지에 반영한다.
    global_products = [
        {
            "track_id": "global_0", "product_name": "아몬드 빼빼로", "yolo_class": "pepero_almond_front",
            "is_backside": False, "status": "Normal", "depth_layer": 1,
            "pose_3d_base": list(tiers["tier_3"][0]),
        },
    ]
    inbound_scans = iter([
        [{
            "track_id": "in_new", "product_name": "아몬드 빼빼로", "yolo_class": "pepero_almond_front",
            "is_backside": False, "status": "Normal", "depth_layer": 1,
            "pose_3d_base": [295.0, -480.0, 12.0, 0.0],
        }],
        [],
    ])

    def scan_fn(zone, _run_vlm):
        if zone == "global_cached":
            return True, "OK", global_products, _containers_ok()
        if zone == "inbound":
            return True, "OK", next(inbound_scans, []), _containers_ok()
        return True, "OK", global_products, _containers_ok()

    engine = StorePipelineEngine(
        kg_manager=kg, mode_fsm=fsm,
        llm_parser=_make_mock_parser(OrderConditions(intent="inbound", raw_text="입고 정리해줘")),
        task_formalizer=_make_mock_formalizer([]),
        action_domain=domain, symbolic_planner=SymbolicPlanner(),
        scan_fn=scan_fn, execute_action_fn=lambda _s: (True, "OK"), display_tiers=tiers,
    )
    orch = SimpleNamespace(
        _engine=engine,
        _call_scan_workspace=scan_fn,
        _publish_ui_snapshot=lambda: None,
        get_logger=lambda: SimpleNamespace(info=lambda _m: None, warning=lambda _m: None),
    )

    assert not kg.has_observed_display()
    assert OrchestratorNode._sync_ontology_from_global_scan(orch) is True
    assert kg.has_observed_display()

    # 이어진 입고 정리에서는 기존 tier_3_0 점유를 보존하고 빈 슬롯 tier_3_1로 배치한다.
    snap_before = kg.get_world_state_snapshot(display_tiers=tiers)
    ws_before = domain.build_world_state(snap_before)
    assert "tier_3_0" in ws_before.occupied_slots

    kg.sync_from_scan([{
        "track_id": "in_new", "product_name": "아몬드 빼빼로", "yolo_class": "pepero_almond_front",
        "is_backside": False, "status": "Normal", "depth_layer": 1,
        "pose_3d_base": [295.0, -480.0, 12.0, 0.0],
        "approach_vec": [0.0, -0.643, -0.766],
    }], _containers_ok(), observed_zone="inbound")
    ws_after_inbound = domain.build_world_state(kg.get_world_state_snapshot(display_tiers=tiers))
    assert "tier_3_0" in ws_after_inbound.occupied_slots
    in_prod = ws_after_inbound.get_product("in_new")
    assert in_prod is not None
    assert in_prod.approach_vec == (0.0, -0.643, -0.766)
    chosen_slot = engine._resolve_flip_target_slot(
        in_prod, snap_before["catalog"], OrderConditions(intent="inbound", raw_text="입고 정리해줘"),
        None, ws_after_inbound,
    )
    assert chosen_slot == "tier_3_1"
    plan = SymbolicPlanner().plan(
        ws_after_inbound,
        TaskSpec(intent="inbound", subgoals=[Subgoal(goal_type="on_tier_slot", track_id="in_new", target=chosen_slot)]),
        domain,
    )
    pick_steps = [a for a in plan.actions if a.action_type == "pick_place"]
    assert [a.dest_pose for a in pick_steps] == [list(tiers["tier_3"][1])]
    assert pick_steps[0].approach_vec == [0.0, -0.643, -0.766]
