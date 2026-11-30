"""2026-11-30 체크포인트 반영: 선 진열→후 검수, 세워진 주스 yaw 보정 예외, 자세/폴백 키 전달."""

from pathlib import Path

from store_llm_agent.core.action_domain import ActionDomain, SymbolicAction
from store_llm_agent.core.kg_manager import KGManager
from store_llm_agent.core.pipeline_engine import (
    load_buffer_slots,
    load_display_tiers,
    load_flip_zone,
    load_zone_bounds,
)

WS_ROOT = Path(__file__).resolve().parents[3]
TTL_PATH = WS_ROOT / "config" / "ontology" / "store_ontology.ttl"
CATALOG_PATH = WS_ROOT / "config" / "products_catalog.yaml"
ZONES_PATH = WS_ROOT / "config" / "workspace_zones.yaml"

_CONTAINERS = [
    {"container_type": "checkout", "drop_pose_base": [260.0, -240.0, 70.0], "valid": True},
    {"container_type": "disposal", "drop_pose_base": [260.0, 290.0, 70.0], "valid": True},
]


def _domain(with_flip_zone: bool = False) -> ActionDomain:
    return ActionDomain(
        display_tiers=load_display_tiers(ZONES_PATH),
        buffer_slots=load_buffer_slots(ZONES_PATH),
        zone_bounds=load_zone_bounds(ZONES_PATH),
        flip_zone=[430.0, 120.0, 30.0] if with_flip_zone else None,
    )


def _state(domain: ActionDomain, products: list[dict], counts: dict[str, int] | None = None):
    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH)
    kg.sync_from_scan(products, _CONTAINERS)
    snap = kg.get_world_state_snapshot(display_tiers=load_display_tiers(ZONES_PATH))
    return domain.build_world_state(snap, reorient_counts=counts)


def test_defective_front_product_can_be_displayed_before_batch_inspection() -> None:
    """앞면 불량(Expired) 상품도 입고 단계에서는 진열대에 올릴 수 있다 (폐기는 일괄 검수 단계)."""
    domain = _domain()
    state = _state(
        domain,
        [{
            "track_id": "in1", "product_name": "포스틱", "yolo_class": "postick_front",
            "is_backside": False, "status": "Expired", "pose_3d_base": [400.0, 240.0, 45.0, 0.0],
            "depth_layer": 1,
        }],
    )
    ok, reason = domain.check_precondition(
        state, SymbolicAction(action_type="pick_place", track_id="in1", dest_id="tier_1_0")
    )
    assert ok, reason


def test_backside_product_still_cannot_be_displayed() -> None:
    domain = _domain()
    state = _state(
        domain,
        [{
            "track_id": "in1", "product_name": "product_back", "yolo_class": "product_back",
            "is_backside": True, "status": "NeedsReorientation",
            "pose_3d_base": [400.0, 240.0, 45.0, 0.0], "depth_layer": 1,
        }],
    )
    ok, _ = domain.check_precondition(
        state, SymbolicAction(action_type="pick_place", track_id="in1", dest_id="tier_1_0")
    )
    assert not ok
    assert state.get_product("in1").robot_product_key == "product_back"


def test_standing_drink_yaw_correction_is_not_disposed_after_first_reorient() -> None:
    """세워진 주스(drink_standing)는 제자리 yaw 1회 후에도 즉시 폐기 대상이 아니며 Flip Zone도 요구하지 않는다."""
    domain = _domain(with_flip_zone=True)
    raw = {
        "track_id": "d1", "product_name": "drink_standing", "yolo_class": "product_back",
        "is_backside": True, "status": "NeedsReorientation",
        "pose_3d_base": [410.0, 0.0, 140.0, 0.0], "depth_layer": 1,
    }
    state0 = _state(domain, [raw], counts={"d1": 0})
    assert state0.get_product("d1").robot_product_key == "drink_standing"
    ok, reason = domain.check_precondition(state0, SymbolicAction(action_type="reorient", track_id="d1"))
    assert ok, reason  # Flip Zone 경유·Z 상한 없이 진열 위치에서 바로 보정

    # yaw 1회 후에도 뒷면(2·4면)으로 재확인된 경우: 일반 상품이면 폐기 대상, 세워진 주스는 아직 아님
    state1 = _state(domain, [raw], counts={"d1": 1})
    ok, _ = domain.check_precondition(
        state1, SymbolicAction(action_type="pick_place", track_id="d1", dest_id="disposal")
    )
    assert not ok
    ok, reason = domain.check_precondition(state1, SymbolicAction(action_type="reorient", track_id="d1"))
    assert ok, reason

    # 2회 보정에도 해소되지 않으면 그때 폐기 허용 (무한 루프 방지)
    state2 = _state(domain, [raw], counts={"d1": 2})
    ok, reason = domain.check_precondition(
        state2, SymbolicAction(action_type="pick_place", track_id="d1", dest_id="disposal")
    )
    assert ok, reason


def test_regular_backside_product_disposed_after_one_reorient() -> None:
    """일반 뒷면 상품의 기존 규칙(reorient_count>=1 폐기)은 그대로 유지된다."""
    domain = _domain()
    raw = {
        "track_id": "b1", "product_name": "pepero_almond", "yolo_class": "product_back",
        "is_backside": True, "status": "NeedsReorientation",
        "pose_3d_base": [400.0, 240.0, 45.0, 0.0], "depth_layer": 1,
    }
    state = _state(domain, [raw], counts={"b1": 1})
    assert state.get_product("b1").robot_product_key == "pepero_almond"
    ok, reason = domain.check_precondition(
        state, SymbolicAction(action_type="pick_place", track_id="b1", dest_id="disposal")
    )
    assert ok, reason


def test_partial_observation_merges_front_scan_and_preserves_inbound_zone() -> None:
    """부분관측(shelf_front) 시 ID가 바뀌어도 좌표로 병합하고 시야 밖(inbound_box) 상품은 보존한다."""
    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH, zones_yaml=ZONES_PATH)

    # 1차 전체 스캔: 입고상자 1개(in1) + 진열대 세워진 주스 1개(det_0, 상단에서는 Unjudgeable)
    kg.sync_from_scan(
        [
            {
                "track_id": "in1", "product_name": "포스틱", "yolo_class": "postick_front",
                "is_backside": False, "status": "Normal",
                "pose_3d_base": [400.0, 240.0, 45.0, 0.0], "depth_layer": 1,
            },
            {
                "track_id": "det_0", "product_name": "drink_standing", "yolo_class": "drink_front",
                "is_backside": False, "status": "Unjudgeable",
                "pose_3d_base": [420.0, 0.0, 140.0, 0.0], "depth_layer": 1,
            },
        ],
        _CONTAINERS,
        observed_zone="all",
    )

    # 2차 정면 스캔(shelf_front): 진열대 주스 1개만 새 track_id(det_99)와 Normal 판별 결과로 들어옴
    kg.sync_from_scan(
        [
            {
                "track_id": "det_99", "product_name": "drink_standing", "yolo_class": "drink_front",
                "is_backside": False, "status": "Normal",
                "pose_3d_base": [422.0, -2.0, 140.0, 0.0], "depth_layer": 1,
            },
        ],
        observed_zone="shelf_front",
    )

    snap = kg.get_world_state_snapshot(display_tiers=load_display_tiers(ZONES_PATH))
    by_id = {p["track_id"]: p for p in snap["observed_products"]}
    # 시야 밖 입고상자 상품(in1) 보존
    assert "in1" in by_id
    # 공간 매칭으로 det_0 -> det_99로 통합 갱신되고 status=Normal 반영 + 자세 키 유지
    assert "det_0" not in by_id
    assert by_id["det_99"]["status"] == "Normal"
    assert by_id["det_99"]["robot_product_key"] == "drink_standing"


def test_partial_observation_inbound_rescan_only_updates_inbound_zone() -> None:
    """inbound 부분 스캔 시 입고상자에서 사라진 상품만 제거하고 진열대 상품은 유지한다."""
    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH, zones_yaml=ZONES_PATH)

    kg.sync_from_scan(
        [
            {
                "track_id": "in1", "product_name": "포스틱", "yolo_class": "postick_front",
                "is_backside": False, "status": "Normal",
                "pose_3d_base": [400.0, 240.0, 45.0, 0.0], "depth_layer": 1,
            },
            {
                "track_id": "t1", "product_name": "아몬드 빼빼로", "yolo_class": "pepero_almond_front",
                "is_backside": False, "status": "Normal",
                "pose_3d_base": [420.0, -100.0, 40.0, 0.0], "depth_layer": 1,
            },
        ],
        _CONTAINERS,
        observed_zone="all",
    )

    # 입고상자만 재스캔했는데 비어 있음 -> in1만 제거되고 t1(진열대)은 유지
    kg.sync_from_scan([], observed_zone="inbound")
    snap = kg.get_world_state_snapshot(display_tiers=load_display_tiers(ZONES_PATH))
    ids = {p["track_id"] for p in snap["observed_products"]}
    assert ids == {"t1"}


def test_inspect_runs_front_scan_and_gracefully_handles_uncalibrated() -> None:
    """enable_front_scan=True일 때 inspect 중 진열대 음료가 있으면 scan_front_pose를 호출하고, 미교시 실패 시에도 중단하지 않는다."""
    from unittest.mock import MagicMock
    from store_llm_agent.core.llm_parser import OrderConditions
    from store_llm_agent.core.mode_fsm import ModeFSM
    from store_llm_agent.core.pipeline_engine import StorePipelineEngine
    from store_llm_agent.core.symbolic_planner import SymbolicPlanner
    from store_llm_agent.core.task_formalizer import Subgoal, TaskSpec

    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH, zones_yaml=ZONES_PATH)
    fsm = ModeFSM(required_vest_frames=1)
    fsm.update_vest_detection(True, 0.95, now=1.0)

    parser = MagicMock()
    parser.parse_intent.return_value = OrderConditions(intent="inspect")

    formalizer = MagicMock()
    formalizer.formalize.side_effect = [
        (TaskSpec(intent="inspect", subgoals=[Subgoal(goal_type="in_container", track_id="det_0", target="disposal")]), []),
        (TaskSpec(intent="inspect", subgoals=[]), []),
    ]

    scan_zones: list[str] = []

    def scan_fn(zone: str, _run_vlm: bool):
        scan_zones.append(zone)
        if zone == "shelf_front":
            return True, "OK", [
                {
                    "track_id": "det_0", "product_name": "drink_standing", "yolo_class": "drink_front",
                    "is_backside": False, "status": "Expired",
                    "pose_3d_base": [420.0, 0.0, 140.0, 0.0], "depth_layer": 1,
                },
            ], _CONTAINERS
        if len(scan_zones) == 1:
            return True, "OK", [
                {
                    "track_id": "det_0", "product_name": "drink_standing", "yolo_class": "drink_front",
                    "is_backside": False, "status": "Normal",
                    "pose_3d_base": [420.0, 0.0, 140.0, 0.0], "depth_layer": 1,
                },
            ], _CONTAINERS
        return True, "OK", [], _CONTAINERS

    executed_actions: list[str] = []

    def exec_fn(step):
        executed_actions.append(step.action_type)
        return True, "OK"

    display_tiers = load_display_tiers(ZONES_PATH)
    domain = ActionDomain(
        display_tiers=display_tiers,
        buffer_slots=load_buffer_slots(ZONES_PATH),
        zone_bounds=load_zone_bounds(ZONES_PATH),
    )
    engine = StorePipelineEngine(
        kg_manager=kg,
        mode_fsm=fsm,
        llm_parser=parser,
        task_formalizer=formalizer,
        action_domain=domain,
        symbolic_planner=SymbolicPlanner(),
        scan_fn=scan_fn,
        execute_action_fn=exec_fn,
        display_tiers=display_tiers,
        enable_front_scan=True,
    )

    trace = engine.handle_command("매대 검수해")
    assert trace.success is True
    assert "shelf_front" in scan_zones
    assert "scan_front_pose" in executed_actions
    assert "pick_place" in executed_actions

    # 미교시 등으로 scan_front_pose가 실패해도 안전하게 계속 진행
    formalizer.formalize.side_effect = [(TaskSpec(intent="inspect", subgoals=[]), [])]
    scan_zones.clear()
    executed_actions.clear()

    def exec_uncal(step):
        executed_actions.append(step.action_type)
        if step.action_type == "scan_front_pose":
            return False, "SCAN_FRONT_POSE_NOT_CALIBRATED"
        return True, "OK"

    engine._execute_fn = exec_uncal
    trace2 = engine.handle_command("매대 검수해")
    assert trace2.success is True
    assert any("[FRONT_SCAN_SKIP]" in line for line in trace2.logs)


def test_vest_payload_supports_vision_keys_vest_detected_and_max_conf() -> None:
    """비전(ryu) 발행 포맷({"vest_detected": bool, "max_conf": float})도 정상 파싱한다."""
    import pytest

    pytest.importorskip("rclpy")
    from store_llm_agent.nodes.orchestrator import parse_vest_payload

    assert parse_vest_payload('{"vest_detected": true, "max_conf": 0.87, "detections": []}') == (True, 0.87)
    assert parse_vest_payload('{"vest_detected": false, "max_conf": 0.12}') == (False, 0.12)


def test_inbound_skips_vlm_and_subsequent_inspect_runs_vlm() -> None:
    """입고 단계에서는 run_vlm=False로 즉시 스캔하고, 이어지는 검수 단계에서는 run_vlm=True로 호출한다."""
    from unittest.mock import MagicMock
    from store_llm_agent.core.llm_parser import OrderConditions
    from store_llm_agent.core.mode_fsm import ModeFSM
    from store_llm_agent.core.pipeline_engine import StorePipelineEngine
    from store_llm_agent.core.symbolic_planner import SymbolicPlanner
    from store_llm_agent.core.task_formalizer import TaskSpec

    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH, zones_yaml=ZONES_PATH)
    fsm = ModeFSM(required_vest_frames=1)
    fsm.update_vest_detection(True, 0.95, now=1.0)

    parser = MagicMock()
    parser.parse_intent.return_value = OrderConditions(intent="inbound")
    formalizer = MagicMock()
    formalizer.formalize.return_value = (TaskSpec(intent="inbound", subgoals=[]), [])

    calls: list[tuple[str, bool]] = []

    def scan_fn(zone: str, run_vlm: bool):
        calls.append((zone, run_vlm))
        return True, "OK", [], _CONTAINERS

    display_tiers = load_display_tiers(ZONES_PATH)
    domain = ActionDomain(
        display_tiers=display_tiers,
        buffer_slots=load_buffer_slots(ZONES_PATH),
        zone_bounds=load_zone_bounds(ZONES_PATH),
    )
    engine = StorePipelineEngine(
        kg_manager=kg,
        mode_fsm=fsm,
        llm_parser=parser,
        task_formalizer=formalizer,
        action_domain=domain,
        symbolic_planner=SymbolicPlanner(),
        scan_fn=scan_fn,
        execute_action_fn=lambda _step: (True, "OK"),
        display_tiers=display_tiers,
    )

    trace = engine.handle_command("입고 물품 정리해")
    assert trace.success is True
    assert calls == [("inbound", False), ("inspect", True)]


def test_front_scan_surface_offset_matches_top_scan_and_preserves_top_pose() -> None:
    """정면 스캔(앞면 중심 좌표, Z-100mm/X-32mm)이 상단 스캔(윗면 중심)과 매칭되고 상단 파지 좌표를 보존한다."""
    kg = KGManager()
    kg.load_initial_graph(TTL_PATH, CATALOG_PATH, zones_yaml=ZONES_PATH)

    top_pose = [420.0, 0.0, 140.0, 0.0]
    kg.sync_from_scan(
        [
            {
                "track_id": "det_0", "product_name": "drink_standing", "yolo_class": "drink_front",
                "is_backside": False, "status": "Unjudgeable",
                "pose_3d_base": top_pose, "depth_layer": 1,
            },
        ],
        _CONTAINERS,
        observed_zone="inspect",
    )

    # 정면 스캔은 앞면 중심 표면 좌표 반환(X 약 32mm 앞쪽, Z 약 100mm 아래) + 뒷면(2·4면) 판별
    kg.sync_from_scan(
        [
            {
                "track_id": "det_3", "product_name": "drink_standing", "yolo_class": "product_back",
                "is_backside": True, "status": "NeedsReorientation",
                "pose_3d_base": [388.0, 2.0, 40.0, 0.0], "depth_layer": 1,
            },
        ],
        observed_zone="shelf_front",
    )

    snap = kg.get_world_state_snapshot(display_tiers=load_display_tiers(ZONES_PATH))
    assert len(snap["observed_products"]) == 1
    p = snap["observed_products"][0]
    assert p["track_id"] == "det_3"
    assert p["is_backside"] is True
    assert p["status"] == "NeedsReorientation"
    assert p["robot_product_key"] == "drink_standing"
    assert p["pose_3d_base"] == top_pose
