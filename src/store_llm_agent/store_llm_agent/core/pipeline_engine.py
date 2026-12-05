"""STOREPLAN 기반 음성/텍스트 입력 → 2차 LLM 형식화 → BFS 계획 → 순차 실행 파이프라인 엔진."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from math import cos, hypot, isfinite, radians, sin
from pathlib import Path
from typing import Any, Callable

import yaml

from store_llm_agent.core.action_domain import (
    ENABLE_DRINK_REORIENT,
    ActionDomain,
    BufferEntry,
    RobotActionStep,
    is_valid_pose,
    pad_pose4,
)
from store_llm_agent.core.kg_manager import KGManager, _get_field
from store_llm_agent.core.llm_parser import LLMParser, OrderConditions
from store_llm_agent.core.mode_fsm import ModeFSM
from store_llm_agent.core.scene_explorer import SceneExplorer
from store_llm_agent.core.symbolic_planner import SymbolicPlanner
from store_llm_agent.core.task_formalizer import (
    Subgoal,
    TaskFormalizer,
    TaskSpec,
    compute_recommended_tier_mapping,
)

ScanCallback = Callable[[str, bool], tuple[bool, str, list[Any], list[Any]]]
ExecuteCallback = Callable[[RobotActionStep], tuple[bool, str]]

SAFETY_ERROR_CODES: frozenset[str] = frozenset({
    "Z_MIN_VIOLATION",
    "J6_LIMIT_VIOLATION",
    "CANCELED",
    "SAFETY_STOP",
})


def load_buffer_slots(zones_yaml_path: str | Path) -> list[list[float]] | None:
    """workspace_zones.yaml에서 입고 임시 버퍼 슬롯 좌표(zones.buffer_slots)를 로드한다."""
    path = Path(zones_yaml_path)
    if not path.exists():
        return None
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    slots = (data.get("zones") or {}).get("buffer_slots") or data.get("inbound_buffer_slots")
    if isinstance(slots, list) and slots:
        return [[float(v) for v in s] for s in slots]
    return None


def load_display_tiers(zones_yaml_path: str | Path) -> dict[str, list[list[float]]]:
    """workspace_zones.yaml에서 3단 계단형 진열대 슬롯 좌표(zones.display_tiers)를 로드한다."""
    path = Path(zones_yaml_path)
    if not path.exists():
        return {}
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    raw_tiers = (data.get("zones") or {}).get("display_tiers") or {}
    tiers: dict[str, list[list[float]]] = {}
    if isinstance(raw_tiers, dict):
        for tier_name, slots in raw_tiers.items():
            if isinstance(slots, list):
                tiers[str(tier_name)] = [[float(v) for v in s] for s in slots]
    return tiers


def load_zone_bounds(zones_yaml_path: str | Path) -> dict[str, dict[str, list[float]]]:
    """workspace_zones.yaml에서 구역 경계와 입고상자 바닥 높이를 로드한다."""
    path = Path(zones_yaml_path)
    if not path.exists():
        return {}
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    zones = data.get("zones") or {}
    bounds: dict[str, dict[str, list[float]]] = {}
    for zone_name in ("display_area", "inbound_box"):
        raw = zones.get(zone_name)
        if isinstance(raw, dict) and "x_range" in raw and "y_range" in raw:
            bounds[zone_name] = {
                "x_range": [float(v) for v in raw["x_range"][:2]],
                "y_range": [float(v) for v in raw["y_range"][:2]],
            }
            if zone_name == "inbound_box" and "floor_z_mm" in raw:
                floor = float(raw["floor_z_mm"])
                # 봉지과자(포스틱 57mm)·누운/세운 토마토주스(63~208mm)·2층 적재 상품을 포함해 상자 내 높이(+240mm) 허용
                bounds[zone_name]["z_range"] = [floor, floor + 240.0]
    return bounds


def load_flip_zone(zones_yaml_path: str | Path) -> list[float] | None:
    """workspace_zones.yaml에서 고정 Flip Zone 좌표(zones.flip_zone)를 로드한다."""
    path = Path(zones_yaml_path)
    if not path.exists():
        return None
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    raw = (data.get("zones") or {}).get("flip_zone")
    if isinstance(raw, list) and len(raw) >= 3:
        vals = [float(v) for v in raw[:4]]
        while len(vals) < 4:
            vals.append(0.0)
        return vals
    return None


@dataclass
class PipelineTrace:
    """단일 명령 처리의 전체 추적 결과 (테스트 · 트레이서 · UI 로그 공용)."""

    input_text: str
    source: str
    mode: str
    parsed: OrderConditions | None = None
    allowed: bool = True
    success: bool = False
    safety_stop: bool = False
    needs_clarification: bool = False
    clarification_question: str = ""
    clarification_reason: str = ""
    inferred_candidates: list[str] = field(default_factory=list)
    message: str = ""
    catalog_candidates: list[dict[str, Any]] = field(default_factory=list)
    executed_actions: list[RobotActionStep] = field(default_factory=list)
    logs: list[str] = field(default_factory=list)
    cycles: list[dict[str, Any]] = field(default_factory=list)


class StorePipelineEngine:
    """STOREPLAN(TaskFormalizer + ActionDomain + SymbolicPlanner) 기반 통합 실행 엔진."""

    def __init__(
        self,
        kg_manager: KGManager,
        mode_fsm: ModeFSM,
        llm_parser: LLMParser,
        task_formalizer: TaskFormalizer,
        action_domain: ActionDomain,
        symbolic_planner: SymbolicPlanner,
        scan_fn: ScanCallback,
        execute_action_fn: ExecuteCallback,
        display_tiers: dict[str, list[list[float]]] | None = None,
        max_rescan_loops: int = 36,
        scene_explorer: SceneExplorer | None = None,
        enable_front_scan: bool = False,
        enable_closeup_inspect: bool = False,
        inbound_flip_zone_trial: bool = False,
    ) -> None:
        self.kg = kg_manager
        self.fsm = mode_fsm
        self.parser = llm_parser
        self.formalizer = task_formalizer
        self.domain = action_domain
        self.planner = symbolic_planner
        self._scan_fn = scan_fn
        self._execute_fn = execute_action_fn
        self._display_tiers = dict(display_tiers or {})
        self.max_rescan_loops = max_rescan_loops
        self.scene_explorer = scene_explorer
        self.enable_front_scan = enable_front_scan
        self.enable_closeup_inspect = enable_closeup_inspect
        self._inbound_flip_zone_trial = inbound_flip_zone_trial
        self._last_products: list[Any] = []
        self._last_containers: list[Any] = []
        self._agent_logs: list[str] = []
        self._pending_clarification: dict[str, Any] | None = None
        self._pending_disposal_alerts: list[str] = []
        self._disposal_notice_announced: bool = False

    def _record_pending_disposal_items(self, products: list[Any]) -> None:
        """손님 주문 중 발견된 폐기 대상 상품을 기록해 직원 모드 전환 시 안내한다."""
        status_ko = {
            "Expired": "유통기한 만료",
            "MarkerContaminated": "오염",
            "Unreadable": "유통기한 판독불가",
            "Unjudgeable": "판독불가",
        }
        added = False
        for p in products:
            if p.location in ("unknown", "inbound_box", "checkout", "disposal"):
                continue
            if p.status in status_ko:
                label = f"{p.name or p.yolo_class}({status_ko[p.status]})"
                if label not in self._pending_disposal_alerts:
                    self._pending_disposal_alerts.append(label)
                    added = True
        if added:
            self._disposal_notice_announced = False

    def consume_employee_disposal_notice(self) -> str:
        """직원 모드 전환 시 손님 주문 중 발견된 폐기 대상 상품 안내문을 반환한다."""
        if not self._pending_disposal_alerts or self._disposal_notice_announced:
            return ""
        self._disposal_notice_announced = True
        summary = ", ".join(self._pending_disposal_alerts)
        notice = (
            f"직원 모드로 전환되었습니다. 확인된 폐기 대상 상품이 있습니다: {summary}. "
            f"폐기 정리를 진행해 주세요."
        )
        self._agent_logs.append(f"[DISPOSAL_ALERT] {notice}")
        if len(self._agent_logs) > 200:
            self._agent_logs = self._agent_logs[-200:]
        return notice

    @staticmethod
    def _describe_requested_items(parsed: OrderConditions) -> str:
        """요청 상품명 또는 조건 슬롯을 한국어 라벨로 요약한다."""
        labels: list[str] = []
        for item in parsed.items:
            if item.name:
                labels.append(item.name)
            else:
                parts = [v for v in (item.color, item.taste, item.brand, item.category) if v]
                if parts:
                    labels.append(" ".join(parts))
        return ", ".join(dict.fromkeys(labels)) if labels else "요청 상품"

    def _format_stock_notice(
        self,
        parsed: OrderConditions,
        fulfilled: int,
        total: int,
        detail: str | None = None,
    ) -> str:
        """재고 부족·품절 시 고객 안내문을 생성하고, 매대에 남은 대체 가능 상품을 함께 알린다."""
        target = self._describe_requested_items(parsed)
        avail = sorted({
            str(s["name"]) for s in self.kg.query_sellable_by_slots({})
            if s.get("name") and str(s["name"]) not in target
        })
        alt_hint = f" 대신 구매 가능한 상품: {', '.join(avail)}." if avail else ""
        detail_hint = f" (사유: {detail})" if detail else ""

        if fulfilled > 0:
            return (
                f"죄송합니다. '{target}' {total}개 중 {fulfilled}개만 준비되었으며, "
                f"나머지 {total - fulfilled}개는 재고 부족으로 품절입니다.{detail_hint}{alt_hint}"
            )
        return (
            f"죄송합니다. 현재 매대에 '{target}'의 판매 가능한 재고가 없어 품절입니다."
            f"{detail_hint}{alt_hint}"
        )

    def clear_clarification(self) -> None:
        """대기 중인 확인질문 대화 맥락을 초기화한다."""
        self._pending_clarification = None

    def _finish_with_clarification(
        self,
        trace: PipelineTrace,
        question: str,
        reason: str,
        candidates: list[str],
        raw_text: str,
        kind: str = "clarify",
        original_parsed: OrderConditions | None = None,
    ) -> PipelineTrace:
        """로봇 행동 없이 온톨로지 기반 확인질문(역질문)을 반환하고 다음 턴 맥락을 저장한다."""
        clean_q = question.strip() or (
            "말씀하신 내용을 정확히 이해하지 못했습니다. 찾으시는 상품명이나 원하시는 작업을 다시 말씀해 주세요."
        )
        trace.needs_clarification = True
        trace.clarification_question = clean_q
        trace.clarification_reason = reason
        trace.inferred_candidates = list(dict.fromkeys(c for c in candidates if c))
        trace.success = False
        trace.message = clean_q
        self._pending_clarification = {
            "kind": kind,
            "raw_text": raw_text,
            "question": clean_q,
            "candidates": trace.inferred_candidates,
            "reason": reason,
            "original_parsed": original_parsed,
        }
        self._log(trace, f"[CLARIFY:{kind}] {reason} -> {clean_q}")
        return trace

    def _log(self, trace: PipelineTrace, msg: str) -> None:
        trace.logs.append(msg)
        self._agent_logs.append(msg)
        if len(self._agent_logs) > 50:
            self._agent_logs = self._agent_logs[-50:]

    def _run_step(self, trace: PipelineTrace, step: RobotActionStep) -> tuple[bool, str]:
        self._log(trace, f"[ACTION] {step.action_type} (track={step.track_id or '-'}) : {step.reason}")
        ok, err = self._execute_fn(step)
        trace.executed_actions.append(step)
        if not ok:
            self._log(trace, f"[ACTION_FAIL] {step.action_type}: {err}")
            if err in SAFETY_ERROR_CODES:
                trace.safety_stop = True
        return ok, err

    def _can_retry_grasp_fail(
        self,
        trace: PipelineTrace,
        step: RobotActionStep,
        step_err: str,
        grasp_retry_counts: dict[str, int],
    ) -> bool:
        """GRASP_FAIL 시 ScanWorkspace 재촬영 후 동일 track_id당 최대 1회만 재시도를 허용한다."""
        if step_err != "GRASP_FAIL" or not step.track_id or step.action_type in (
            "scan_pose", "scan_inbound_pose", "scan_flip_pose", "scan_front_pose",
        ):
            return False
        if grasp_retry_counts.get(step.track_id, 0) >= 1:
            return False
        grasp_retry_counts[step.track_id] = 1
        self._log(trace, f"[GRASP_FAIL_RETRY] '{step.track_id}' 좌표 재스캔 후 1회 재시도")
        return True

    def _scan_and_sync(
        self,
        trace: PipelineTrace,
        zone: str,
        run_vlm: bool,
        allow_pose_fail: bool = False,
        skip_pose_move: bool = False,
    ) -> tuple[bool, list[Any], dict[str, dict[str, Any]]]:
        if not skip_pose_move:
            if zone in ("shelf_front", "front"):
                pose_action = "scan_front_pose"
            elif zone == "flip_zone":
                pose_action = "scan_flip_pose"
            elif zone.startswith("inbound"):
                pose_action = "scan_inbound_pose"
            else:
                pose_action = "scan_pose"
            ok, err = self._run_step(
                trace,
                RobotActionStep(action_type=pose_action, reason=f"스캔 위치 이동 (zone={zone})"),
            )
            if not ok:
                if allow_pose_fail:
                    self._log(trace, f"[FRONT_SCAN_SKIP] {pose_action} 생략 ({err})")
                    return False, [], {}
                trace.message = f"{pose_action} 이동 실패: {err}"
                return False, [], {}

        scan_ok, scan_err, products, containers = self._scan_fn(zone, run_vlm)
        if not scan_ok:
            if allow_pose_fail:
                self._log(trace, f"[FRONT_SCAN_SKIP] ScanWorkspace(zone={zone}) 생략 ({scan_err})")
                return False, [], {}
            trace.message = f"ScanWorkspace 실패: {scan_err}"
            self._log(trace, f"[SCAN_FAIL] {scan_err}")
            return False, [], {}

        if zone == "inbound":
            bounds = self.domain.zone_bounds.get("inbound_box", {})
            xr, yr = bounds.get("x_range", []), bounds.get("y_range", [])
            if len(xr) >= 2 and len(yr) >= 2:
                inbound_products = []
                for product in products:
                    pose = _get_field(product, "pose_3d_base", [])
                    if is_valid_pose(pose, min_len=3):
                        pose4 = pad_pose4(pose)
                        x, y = pose4[:2]
                        if not (xr[0] <= x <= xr[1] and yr[0] <= y <= yr[1]):
                            # 슬롯 관측은 점유 상태와 버퍼 복원 계획에 사용한다.
                            location = self.domain.classify_location("", pose4, True)
                            if (
                                pose4[2] < -15.0
                                or (
                                    location not in self.domain.tier_slot_poses
                                    and location not in self.domain.buffer_slot_poses
                                )
                            ):
                                continue
                    inbound_products.append(product)
                products = inbound_products
        elif zone == "flip_zone" and self.domain.flip_zone_pose is not None:
            flip_only = []
            for product in products:
                pose = _get_field(product, "pose_3d_base", [])
                if is_valid_pose(pose, min_len=3):
                    if self.domain.classify_location("", pad_pose4(pose), True) != "flip_zone":
                        continue
                flip_only.append(product)
            products = flip_only
        elif zone in ("display", "inspect", "all"):
            # 폐기통(X>=440, Y<=-320)·쇼핑백(X<=40, Y<=-320) 안에 이미 담긴 상품은
            # 진열대/검수 스캔(align_drink/align_postick/inspect)에서 활성 상품으로 혼입되지 않도록 제외한다.
            active_only = []
            for product in products:
                pose = _get_field(product, "pose_3d_base", [])
                if is_valid_pose(pose, min_len=3):
                    x, y = float(pose[0]), float(pose[1])
                    if y <= -320.0 and (x >= 440.0 or x <= 40.0):
                        continue
                active_only.append(product)
            products = active_only

        self.kg.sync_from_scan(products, containers, observed_zone=zone)
        self._last_products = list(products)
        self._last_containers = list(containers or [])
        self._log(trace, f"[SCAN:{zone}] 상품 {len(products)}개, 컨테이너 {len(containers)}개 부분관측 동기화 완료")
        return True, products, self.kg.get_containers()

    @staticmethod
    def _inspect_tier_rank(prod: Any) -> tuple[int, float]:
        """검수/폐기 처리 순서를 낮은 진열대(1단 포스틱 -> 2단 주스 -> 3단 빼빼로) 기준으로 정렬한다."""
        loc = str(getattr(prod, "location", "") or "")
        cat = str(getattr(prod, "execution_category", "") or "")
        if loc.startswith("tier_1") or cat == "postick":
            rank = 1
        elif loc.startswith("tier_2") or getattr(prod, "is_drink", False):
            rank = 2
        elif loc.startswith("tier_3") or cat == "pepero_almond":
            rank = 3
        else:
            rank = 4
        y_val = float(prod.pose[1]) if getattr(prod, "pose_valid", False) and len(prod.pose) >= 2 else 0.0
        return (rank, y_val)

    @staticmethod
    def _matches_inspect_filter(prod: Any, parsed: OrderConditions | None, trace: PipelineTrace) -> bool:
        """사용자가 특정 상품을 지정해 검수/폐기를 요청한 경우(parsed.items 또는 원문 발화 키워드) 해당 상품만 매칭한다."""
        if parsed is None:
            return True
        allowed_names: set[str] = set()
        allowed_yolo: set[str] = set()
        for c in (trace.catalog_candidates or []):
            if c.get("name"):
                allowed_names.add(str(c["name"]).strip().lower())
            if c.get("yolo_class"):
                allowed_yolo.add(str(c["yolo_class"]).strip().lower())
        for item in (parsed.items or []):
            if item.name:
                allowed_names.add(item.name.strip().lower())
        raw_text = str(getattr(parsed, "raw_text", "") or getattr(trace, "input_text", "") or "").lower()
        if not allowed_names and not allowed_yolo and raw_text:
            # GPT 파서가 inspect/dispose에서 items를 비워도 원문에 특정 상품명이 명시됐으면 결정론적으로 필터링한다.
            if any(k in raw_text for k in ("빼빼로", "pepero", "아몬드")):
                allowed_names.add("아몬드 빼빼로")
                allowed_yolo.add("pepero_almond_front")
            if any(k in raw_text for k in ("포스틱", "postick")):
                allowed_names.add("포스틱")
                allowed_yolo.add("postick_front")
            if any(k in raw_text for k in ("토마토", "주스", "음료", "drink")):
                allowed_names.add("토마토주스")
                allowed_yolo.add("drink_front")
        if not allowed_names and not allowed_yolo:
            return True
        p_name = str(getattr(prod, "name", "") or "").strip().lower()
        p_yolo = str(getattr(prod, "yolo_class", "") or "").strip().lower()
        if p_yolo and p_yolo in allowed_yolo:
            return True
        if p_name and any(n in p_name or p_name in n for n in allowed_names):
            return True
        return False

    def _run_closeup_reinspect(
        self,
        trace: PipelineTrace,
        world_state: Any,
        closeup_cache: dict[tuple[str, int, int], tuple[str, str, str]],
        parsed: OrderConditions | None = None,
        observed_zone: str = "inspect",
    ) -> bool:
        """진열대 스캔에서 Unreadable/Unjudgeable인 정면 상품 중 요청 대상만 낮은 단 순서로 근접 재촬영한다."""
        # 이전/현재 스캔에서 이미 명확히 판정된 진열 상품 결과도 캐시해 재스캔 시 Unreadable 흔들림을 방지한다.
        # 단, 원거리 scan_pose에서는 작은 유통기한 숫자(예: 2028->2023, 2027->2024)를 만료로 오인할 수 있으므로
        # 원거리 'Expired' 판정은 캐시하지 않고 근접 재스캔으로 재확인한다.
        def _needs_far_expired_confirm(prod: Any) -> bool:
            return (
                prod.status == "Expired"
                and (
                    prod.yolo_class in ("drink_front", "pepero_almond_front", "postick_front")
                    or prod.robot_product_key in ("drink", "drink_lying", "drink_standing", "pepero_almond", "postick")
                )
            )

        for p in world_state.products:
            if (
                (p.location.startswith("tier_") or p.location == "display_area")
                and p.pose_valid
                and not p.is_backside
                and p.status in ("Normal", "Expired", "MarkerContaminated")
                and not _needs_far_expired_confirm(p)
            ):
                key = (str(p.yolo_class), int(round(p.pose[0] / 30.0)), int(round(p.pose[1] / 30.0)))
                closeup_cache.setdefault(key, (str(p.status), str(p.expiration_raw or ""), str(p.disposal_reason or "")))

        candidates = sorted(
            (
                p for p in world_state.products
                if (p.location.startswith("tier_") or p.location == "display_area")
                and p.pose_valid
                and not p.is_backside
                and (p.status in ("Unreadable", "Unjudgeable") or _needs_far_expired_confirm(p))
                and self._matches_inspect_filter(p, parsed, trace)
            ),
            key=self._inspect_tier_rank,
        )
        updated = False
        for p in candidates:
            key = (str(p.yolo_class), int(round(p.pose[0] / 30.0)), int(round(p.pose[1] / 30.0)))
            if key in closeup_cache:
                new_status, new_exp, new_reason = closeup_cache[key]
            else:
                step = RobotActionStep(
                    action_type="closeup_inspect",
                    track_id=p.track_id,
                    product_category=p.robot_product_key,
                    target_pose=list(p.pose),
                    reason=f"{p.name} 유통기한/오염 근접 재스캔",
                )
                ok, err = self._run_step(trace, step)
                if not ok:
                    self._log(trace, f"[CLOSEUP_SKIP] {p.track_id} 근접 이동 생략 ({err})")
                    continue
                scan_zone = f"closeup:{p.yolo_class}" if p.yolo_class else "closeup"
                scan_ok, scan_err, closeup_products, _ = self._scan_fn(scan_zone, True)
                if not scan_ok or not closeup_products:
                    self._log(trace, f"[CLOSEUP_SKIP] {p.track_id} 근접 촬영 실패 ({scan_err})")
                    continue
                res = closeup_products[0]
                new_status = str(_get_field(res, "status", "") or "").strip()
                new_exp = str(_get_field(res, "expiration_raw", "") or "").strip()
                new_reason = str(_get_field(res, "disposal_reason", "") or "").strip()
                if not new_status:
                    continue
                if new_status in ("Unreadable", "Unjudgeable"):
                    # 1차 근접 스캔에서도 판독 불가이면 음료는 뚜껑 쪽(-X 45mm) 보정, 그 외는 재노출 정밀 2차 재스캔 수행
                    retry_pose = list(p.pose)
                    if p.is_drink:
                        retry_pose[0] = max(360.0, float(retry_pose[0]) - 45.0)
                    self._log(
                        trace,
                        f"[CLOSEUP_RETRY] {p.track_id}({p.name}) 1차 근접 스캔 {new_status} → 2차 정밀 재스캔",
                    )
                    retry_step = RobotActionStep(
                        action_type="closeup_inspect",
                        track_id=p.track_id,
                        product_category=p.robot_product_key,
                        target_pose=retry_pose,
                        reason=f"{p.name} 유통기한/오염 2차 정밀 근접 재스캔",
                    )
                    ok2, _ = self._run_step(trace, retry_step)
                    if ok2:
                        scan_ok2, _, closeup_products2, _ = self._scan_fn(scan_zone, True)
                        if scan_ok2 and closeup_products2:
                            res2 = closeup_products2[0]
                            st2 = str(_get_field(res2, "status", "") or "").strip()
                            if st2 and st2 not in ("Unreadable", "Unjudgeable"):
                                new_status = st2
                                new_exp = str(_get_field(res2, "expiration_raw", "") or "").strip()
                                new_reason = str(_get_field(res2, "disposal_reason", "") or "").strip()
                closeup_cache[key] = (new_status, new_exp, new_reason)
                self._log(
                    trace,
                    f"[CLOSEUP_RESULT] {p.track_id}({p.name}): {p.status} -> {new_status} "
                    f"(exp='{new_exp}', reason='{new_reason}')",
                )
            for orig in self._last_products:
                if str(_get_field(orig, "track_id", "")) != p.track_id:
                    continue
                if isinstance(orig, dict):
                    orig["status"] = new_status
                    orig["expiration_raw"] = new_exp
                    orig["disposal_reason"] = new_reason
                else:
                    orig.status = new_status
                    orig.expiration_raw = new_exp
                    orig.disposal_reason = new_reason
                updated = True
                break
        if updated:
            self.kg.sync_from_scan(self._last_products, self._last_containers, observed_zone=observed_zone)
        return updated

    @staticmethod
    def _inbound_rg2_margin(
        px: float,
        py: float,
        prz_zyz: float,
        jaw_half: float,
        x_lo: float,
        x_hi: float,
        y_lo: float,
        y_hi: float,
        body_half: float = 18.0,
    ) -> float:
        """입고상자 4면(특히 +Y 두산 작업대)과 RG2 핑거·링크 외곽 간의 최소 여유 거리(mm)를 계산한다."""
        rad = radians(prz_zyz)
        ex = jaw_half * abs(cos(rad)) + body_half * abs(sin(rad))
        ey = jaw_half * abs(sin(rad)) + body_half * abs(cos(rad))
        return min(px - ex - x_lo, x_hi - (px + ex), py - ey - y_lo, y_hi - (py + ey))

    @classmethod
    def _product_inbound_wall_margin(
        cls,
        prod: Any,
        x_lo: float,
        x_hi: float,
        y_lo: float,
        y_hi: float,
    ) -> float:
        """입고상자 상품의 실제 파지점(포스틱은 4개 납작 코너 중 도달 가능·최대 여유) 기준 벽/두산 작업대 여유(mm)를 반환한다."""
        px, py, _, prz = prod.pose
        brz = 180.0 if abs(abs(prz) - 180.0) < 1e-6 else (-prz)
        if prod.execution_category == "postick":
            rad = radians(brz)
            ox, oy = 63.0, -100.0
            best_m = -999.0
            for c_ox, c_oy, c_yaw in ((ox, oy, -45.0), (-ox, -oy, 135.0), (-ox, oy, 45.0), (ox, -oy, -135.0)):
                cx_p = px + c_ox * cos(rad) + c_oy * sin(rad)
                cy_p = py - c_ox * sin(rad) + c_oy * cos(rad)
                crz_p = (brz + c_yaw + 180.0) % 360.0 - 180.0
                if hypot(cx_p, cy_p) > 635.0:
                    continue
                best_m = max(best_m, cls._inbound_rg2_margin(cx_p, cy_p, crz_p, 43.0, x_lo, x_hi, y_lo, y_hi))
            gp = getattr(prod, "grasp_point_base", None)
            if gp is not None and len(gp) >= 4 and float(gp[3]) > 0.5:
                gx, gy = float(gp[0]), float(gp[1])
                dx_m, dy_m = gx - px, gy - py
                m_ox = dx_m * cos(rad) - dy_m * sin(rad)
                m_oy = dx_m * sin(rad) + dy_m * cos(rad)
                if 25.0 <= abs(m_ox) <= 95.0 and 45.0 <= abs(m_oy) <= 128.0 and hypot(gx, gy) <= 635.0:
                    m_yaw = {(True, False): -45.0, (False, True): 135.0,
                             (False, False): 45.0, (True, True): -135.0}[m_ox > 0.0, m_oy > 0.0]
                    grz = (brz + m_yaw + 180.0) % 360.0 - 180.0
                    best_m = max(best_m, cls._inbound_rg2_margin(gx, gy, grz, 43.0, x_lo, x_hi, y_lo, y_hi))
            return best_m
        if prod.robot_product_key == "pepero_almond" or prod.is_backside:
            jaw_half = 58.0
        elif prod.is_drink:
            jaw_half = 44.0
        else:
            jaw_half = 43.0
        return cls._inbound_rg2_margin(px, py, brz, jaw_half, x_lo, x_hi, y_lo, y_hi)

    def _ordered_tier_slots(self, tier_prefix: str) -> list[str]:
        """지정 단의 슬롯 목록을 반환한다. 1단(tier_1)은 Flip Zone 작업 공간 확보를 위해 바깥쪽(tier_1_1)부터 우선 배정한다."""
        slots = [s for s in self.domain.all_tier_slot_ids if s.startswith(f"{tier_prefix}_")]
        fz = self.domain.flip_zone_pose
        if tier_prefix == "tier_1" and fz is not None:
            slots.sort(
                key=lambda s: -hypot(
                    self.domain.tier_slot_poses[s][0] - fz[0],
                    self.domain.tier_slot_poses[s][1] - fz[1],
                )
            )
        return slots

    def _prefer_outer_tier1_slots(self, subgoals: list[Subgoal], world_state: Any) -> list[Subgoal]:
        """입고 진열 시 Flip Zone(Y≈0) 앞 작업 공간을 끝까지 비워두기 위해 tier_1 슬롯은 바깥쪽(tier_1_1)부터 배정한다."""
        if self.domain.flip_zone_pose is None or not subgoals:
            return subgoals
        free_t1 = [s for s in self._ordered_tier_slots("tier_1") if s not in world_state.occupied_slots]
        if not free_t1:
            return subgoals
        t1_idx = 0
        updated: list[Subgoal] = []
        for sg in subgoals:
            if sg.goal_type == "on_tier_slot" and (sg.target or "").startswith("tier_1_") and t1_idx < len(free_t1):
                new_slot = free_t1[t1_idx]
                t1_idx += 1
                if sg.target != new_slot:
                    updated.append(sg.model_copy(update={"target": new_slot}))
                    continue
            updated.append(sg)
        return updated

    def _prioritize_inbound_subgoals(
        self,
        trace: PipelineTrace,
        subgoals: list[Subgoal],
        world_state: Any,
    ) -> list[Subgoal]:
        """입고상자에 여러 상품이 섞여 있을 때 2층(적층) → 비포스틱 우선(Flip Zone 공간 확보) → 높은 Z → 여유 큰 순으로 추출한다."""
        if self.domain.flip_zone_pose is None or len(subgoals) <= 1:
            return subgoals
        inbound_prods = [p for p in world_state.products if p.location == "inbound_box" and p.pose_valid]
        if len(inbound_prods) <= 1:
            return subgoals

        bounds = self.domain.zone_bounds.get("inbound_box", {})
        xr = bounds.get("x_range", [36.1, 425.7])
        yr = bounds.get("y_range", [-631.4, -341.3])
        x_lo, x_hi = (float(xr[0]), float(xr[1])) if len(xr) >= 2 else (36.1, 425.7)
        y_lo, y_hi = (float(yr[0]), float(yr[1])) if len(yr) >= 2 else (-631.4, -341.3)
        tier_1_1_occupied = (
            "tier_1_1" in world_state.occupied_slots
            or any(p.location == "tier_1_1" for p in world_state.products)
        )

        def extraction_score(sg: Subgoal, orig_idx: int) -> tuple[int, int, int, int, int, float, int]:
            prod = world_state.get_product(sg.track_id) if sg.track_id else None
            if prod is None or prod.location != "inbound_box" or not prod.pose_valid:
                # 이미 flip_zone/buffer에 있는 상품은 입고상자 상품보다 먼저 마무리한다.
                return (2, 1, 3, 1, 0, 9999.0, -orig_idx)
            px, py, pz, prz = prod.pose
            is_covered = any(
                other.track_id != prod.track_id
                and other.pose_valid
                and other.depth_layer > prod.depth_layer
                and hypot(px - other.pose[0], py - other.pose[1]) <= 120.0
                for other in inbound_prods
            )
            # 1) 인접 상품까지의 최소 XY 거리 (클수록 다른 상품을 덜 건드리고 안전하게 빼낼 수 있음)
            min_neighbor = min(
                (
                    hypot(px - other.pose[0], py - other.pose[1])
                    for other in inbound_prods
                    if other.track_id != prod.track_id
                ),
                default=300.0,
            )
            # 2) RG2 외곽 너클/본체(포스틱은 4개 납작 코너 중 최대 여유) 기준 입고상자 벽·두산 작업대 여유
            wall_margin = self._product_inbound_wall_margin(prod, x_lo, x_hi, y_lo, y_hi)
            clearance = min(min_neighbor, wall_margin + 90.0)
            z_bin = int(round(pz / 15.0))
            # 1번째 포스틱(tier_1_1 비어 있음)은 벽에 안 붙은 쉬운 상품 순서대로 먼저 빼서 상자 중앙 공간을 비우고,
            # tier_1_1이 이미 찬 뒤 Flip Zone 옆 tier_1_0에 들어갈 2번째 포스틱만 마지막으로 미룬다.
            is_postick = prod.execution_category == "postick" or self._is_postick(prod.yolo_class, prod.name)
            not_covered_rank = 0 if is_covered else 1
            not_deferred_postick_rank = (
                0 if (self.domain.flip_zone_pose is not None and is_postick and tier_1_1_occupied) else 1
            )
            return (
                not_covered_rank,
                not_deferred_postick_rank,
                int(prod.depth_layer),
                1 if wall_margin >= 5.0 else 0,
                z_bin,
                round(clearance, 1),
                -orig_idx,
            )

        ranked = sorted(
            enumerate(subgoals),
            key=lambda item: extraction_score(item[1], item[0]),
            reverse=True,
        )
        ordered = [sg for _, sg in ranked]
        summary = ", ".join(
            f"{sg.track_id}(L{world_state.get_product(sg.track_id).depth_layer},"
            f"Z={world_state.get_product(sg.track_id).pose[2]:.0f})"
            if sg.track_id and world_state.get_product(sg.track_id) and world_state.get_product(sg.track_id).pose_valid
            else str(sg.track_id)
            for sg in ordered
        )
        self._log(trace, f"[INBOUND_ORDER] 혼재 추출 우선순위: {summary}")
        return ordered

    def _resolve_flip_target_slot(
        self,
        product: Any,
        catalog: list[dict[str, Any]],
        parsed: OrderConditions,
        preferred_slot: str | None,
        world_state: Any,
    ) -> str | None:
        """Flip Zone에서 앞면 확인된 상품의 목표 진열대 빈 슬롯을 결정한다."""
        tier_names = sorted({s.rsplit("_", 1)[0] for s in self.domain.all_tier_slot_ids})
        tier_mapping = compute_recommended_tier_mapping(
            catalog=catalog,
            sort_by=parsed.sort_by,
            sort_order=parsed.sort_order,
            tier_names=tier_names,
        )
        if self.domain.flip_zone_pose is not None and "tier_2" in tier_mapping:
            drink_names = {c["name"] for c in catalog if c.get("robot_category") == "bottle" and c.get("name")}
            drink_tier = next((t for t, name in tier_mapping.items() if name in drink_names), None)
            if drink_tier:
                tier_mapping["tier_2"], tier_mapping[drink_tier] = tier_mapping[drink_tier], tier_mapping["tier_2"]

        target_tier = next((t for t, name in tier_mapping.items() if name and name == product.name), None)
        if target_tier is None:
            if product.is_drink:
                target_tier = "tier_2"
            elif product.robot_product_key == "postick":
                target_tier = "tier_1"
            elif product.robot_product_key == "pepero_almond":
                target_tier = "tier_3"

        if target_tier == "tier_1" and self.domain.flip_zone_pose is not None:
            candidates = [*self._ordered_tier_slots("tier_1"), preferred_slot, *self.domain.all_tier_slot_ids]
        else:
            candidates = [preferred_slot, *self.domain.all_tier_slot_ids]
        if target_tier:
            # 품목별 지정 단이 이미 만석이면 다른 단(예: 포스틱을 3단)에 섞어 올리지 않고 None을 반환한다.
            return next(
                (s for s in candidates if s and s.startswith(f"{target_tier}_") and s not in world_state.occupied_slots),
                None,
            )
        return next((s for s in candidates if s and s not in world_state.occupied_slots), None)

    @staticmethod
    def _has_tilted_approach(approach_vec: Any, min_horiz: float = 0.087) -> bool:
        """법선 벡터(approach_vec)가 테이블 평면 수직([0,0,-1])에서 명백히(약 5° 초과) 기울어져 있으면 True."""
        if approach_vec is None or len(approach_vec) < 3:
            return False
        try:
            ax, ay, az = float(approach_vec[0]), float(approach_vec[1]), float(approach_vec[2])
        except (TypeError, ValueError):
            return False
        if not (isfinite(ax) and isfinite(ay) and isfinite(az)):
            return False
        norm = hypot(hypot(ax, ay), az)
        if norm <= 0.1 or az >= 0.0:
            return False
        return (hypot(ax, ay) / norm) > min_horiz

    def _maybe_nudge_wall_item(
        self,
        trace: PipelineTrace,
        subgoals: list[Subgoal],
        world_state: Any,
        nudge_counts: dict[tuple[str, int, int], int],
    ) -> bool:
        """최우선 입고 상품이 상자 벽에 밀착돼 핑거 여유가 없으면 중앙으로 끌어온 뒤 재스캔하도록 True를 반환한다."""
        if not subgoals or self.domain.flip_zone_pose is None:
            return False
        sg = subgoals[0]
        if not sg.track_id:
            return False
        prod = world_state.get_product(sg.track_id)
        # 질소 봉지(포스틱) 및 법선이 테이블 수직이 아닌(벽에 기대어 기울어진) 상품은 끌어오기 대신 법선 방향 파지로 진행한다.
        if (
            prod is None
            or prod.location != "inbound_box"
            or not prod.pose_valid
            or prod.execution_category == "postick"
            or self._has_tilted_approach(getattr(prod, "approach_vec", ()))
        ):
            return False

        bounds = self.domain.zone_bounds.get("inbound_box", {})
        xr = bounds.get("x_range", [36.1, 425.7])
        yr = bounds.get("y_range", [-631.4, -341.3])
        if len(xr) < 2 or len(yr) < 2:
            return False
        x_lo, x_hi = float(xr[0]), float(xr[1])
        y_lo, y_hi = float(yr[0]), float(yr[1])

        px, py, pz, prz = prod.pose
        # 포스틱(4개 코너 중 안전 코너 유무) 및 모든 상품의 RG2 외곽 너클+본체 기준 두산 작업대/벽 여유 검사
        wall_margin = self._product_inbound_wall_margin(prod, x_lo, x_hi, y_lo, y_hi)
        if wall_margin >= 2.0:
            return False

        key = (str(prod.yolo_class), int(round(px / 40.0)), int(round(py / 40.0)))
        if nudge_counts.get(key, 0) >= 1:
            return False
        nudge_counts[key] = 1

        cx, cy = (x_lo + x_hi) / 2.0, (y_lo + y_hi) / 2.0
        vx, vy = cx - px, cy - py
        norm = hypot(vx, vy)
        if norm < 10.0:
            return False
        pull_mm = min(55.0, norm)
        dest_x = max(x_lo + 85.0, min(x_hi - 85.0, px + pull_mm * vx / norm))
        dest_y = max(y_lo + 85.0, min(y_hi - 85.0, py + pull_mm * vy / norm))
        step = RobotActionStep(
            action_type="nudge_from_wall",
            track_id=prod.track_id,
            product_category=prod.execution_category,
            target_pose=[px, py, pz, prz],
            dest_pose=[dest_x, dest_y, pz, prz],
            reason=f"{prod.name or prod.track_id} 벽 밀착(여유 {wall_margin:.0f}mm) 해소 → 상자 중앙으로 끌어오기",
        )
        ok, err = self._run_step(trace, step)
        if not ok:
            self._log(trace, f"[WALL_NUDGE_SKIP] {prod.track_id} 끌어오기 생략 ({err})")
            return False
        self._log(
            trace,
            f"[WALL_NUDGE] {prod.track_id} ({px:.0f},{py:.0f}) -> ({dest_x:.0f},{dest_y:.0f}) 후 재스캔",
        )
        return True

    def handle_command(self, text: str, source: str = "text") -> PipelineTrace:
        """자연어 명령을 받아 권한 확인 → 1차 파싱 → STOREPLAN 폐루프 실행을 수행한다."""
        trace = PipelineTrace(input_text=text, source=source, mode=self.fsm.mode)
        self._log(trace, f"[INPUT:{source}] '{text}' (mode={self.fsm.mode})")

        # 직전 턴이 부분 품절 확인질문(partial_stock)이었던 경우, 순수 긍정/부정 응답만 즉시 처리
        # ("농심꺼라도 줘", "포스틱만 줘" 등 품목/브랜드/속성이 포함된 발화는 새 주문으로 재파싱하되 직전 검수 스캔 재사용)
        had_recent_partial = False
        if self._pending_clarification and self._pending_clarification.get("kind") == "partial_stock":
            prev_partial = self._pending_clarification
            had_recent_partial = True
            low_clean = (text or "").strip().lower().rstrip(".!?")
            neg_tokens = ("아니", "취소", "안살", "안 살", "괜찮", "됐어", "안받", "안 받", "말아", "싫")
            pos_tokens = ("응", "네", "예", "그래", "좋아", "오케이", "ok", "남은", "그거라도", "준비된", "줘", "주세요", "받을", "받아갈")
            new_spec_hints = (
                "포스틱", "빼빼로", "토마토", "주스", "병음료", "음료", "과자", "담배",
                "농심", "롯데", "웅진", "파란", "초록", "빨간", "단", "짠", "만",
            )
            has_new_spec = any(h in low_clean for h in new_spec_hints)
            if any(tok in low_clean for tok in neg_tokens) and not has_new_spec:
                self._pending_clarification = None
                trace.success = True
                trace.allowed = True
                trace.message = "알겠습니다. 주문을 취소했습니다."
                self._log(trace, "[PARTIAL_CANCELLED] 고객 요청으로 부분 주문 취소")
                return trace
            if any(tok in low_clean for tok in pos_tokens) and not has_new_spec and prev_partial.get("original_parsed") is not None:
                self._pending_clarification = None
                orig_parsed = prev_partial["original_parsed"]
                trace.parsed = orig_parsed
                allowed, reason = self.fsm.check_permission(orig_parsed.intent)
                trace.allowed = allowed
                if not allowed:
                    trace.message = reason
                    return trace
                self.fsm.set_task_active(True)
                try:
                    return self._run_storeplan_loop(
                        trace, orig_parsed, zone="all", confirm_partial=True, reuse_verified_scan=True,
                    )
                finally:
                    self.fsm.set_task_active(False)
            self._pending_clarification = None

        # 1) 1차 LLM 의도 및 슬롯 추출 (대기 중인 확인질문이 있으면 대화 맥락 전달)
        all_catalog = self.kg.query_catalog_by_slots({"include_remote_auth": True})
        conv_ctx = ""
        if self._pending_clarification:
            prev = self._pending_clarification
            conv_ctx = (
                f"직전 사용자 발화='{prev['raw_text']}', "
                f"로봇 확인질문='{prev['question']}', 후보={prev['candidates']}"
            )
        command = "".join(text.split()).rstrip(".!?。？！")
        inbound_prompt = self._inbound_flip_zone_trial and command in {
            "입고정리해줘", "입고상품정리해줘", "입고정리해주세요", "입고상품정리해주세요",
            "입고상자정리해줘", "입고상자정리해주세요",
        }
        trial_target = self._resolve_inbound_trial_target(command) if self._inbound_flip_zone_trial else None
        if inbound_prompt or trial_target is not None:
            parsed = OrderConditions(intent="inbound")
        else:
            try:
                if conv_ctx:
                    parsed = self.parser.parse_intent(
                        text, catalog_candidates=all_catalog, conversation_context=conv_ctx
                    )
                else:
                    parsed = self.parser.parse_intent(text, catalog_candidates=all_catalog)
            except Exception as exc:
                trace.message = f"의도 파싱 실패: {exc}"
                self._log(trace, f"[PARSE_ERR] {exc}")
                return trace
            if (
                self.fsm.mode == "EMPLOYEE"
                and any(kw in command for kw in ("정리", "입고"))
                and not any(kw in command for kw in ("폐기", "유통기한", "검사", "주문", "계산", "결제"))
            ):
                parsed = parsed.model_copy(update={"intent": "inbound"})
            if (
                self._inbound_flip_zone_trial
                and self.fsm.mode == "EMPLOYEE"
                and parsed.intent in ("inbound", "order")
                and parsed.items
            ):
                # 직원 모드에서 상품/속성으로 정리를 지시한 경우 온톨로지 추론으로 대상 상품을 결정한다.
                rel = self.kg.infer_ontology_relations(parsed.items[0].to_slot_dict(), raw_text=text)
                cands = rel.get("normal_candidates") or rel.get("all_candidates") or []
                if len(cands) == 1:
                    trial_target = self._resolve_inbound_trial_target(str(cands[0].get("name", "")))
                    if trial_target is not None:
                        parsed = OrderConditions(intent="inbound", items=parsed.items)

        trace.parsed = parsed
        self._log(trace, f"[PARSE] intent={parsed.intent}, items={len(parsed.items)}")

        # 2) 모드 권한 체크
        allowed, reason = self.fsm.check_permission(parsed.intent)
        trace.allowed = allowed
        if not allowed:
            trace.message = reason
            self._log(trace, f"[BLOCKED] {reason}")
            return trace

        # 3) 명확성·역질문 분기 (1차 LLM 판정 + 온톨로지 관계 추론)
        if parsed.intent == "clarify":
            cands = list(parsed.candidate_names)
            clar_reason = parsed.clarification_reason or "모호하거나 매장 카탈로그와 즉시 일치하지 않는 발화"
            clar_question = parsed.clarification_question
            if not cands:
                slots = parsed.items[0].to_slot_dict() if parsed.items else {}
                rel = self.kg.infer_ontology_relations(slots, raw_text=text)
                if rel["match_type"] == "exact":
                    cands = [c["name"] for c in rel["all_candidates"] if c.get("name")]
                elif rel["match_type"] == "related":
                    cands = [c["name"] for c in rel["related_candidates"] if c.get("name")]
                    clar_reason = f"온톨로지 관계 추론: {', '.join(rel['relation_reasons'][:3])}"
                if cands:
                    if len(cands) == 1:
                        clar_question = f"원하시는 상품이 {cands[0]} 맞나요?"
                    else:
                        clar_question = f"원하시는 상품이 {', '.join(cands)} 중에 있나요? 어떤 상품으로 드릴까요?"
            return self._finish_with_clarification(
                trace,
                question=clar_question,
                reason=clar_reason,
                candidates=cands,
                raw_text=text,
            )

        # 4) 1차 정적 카탈로그 후보 조회
        if parsed.items:
            trace.catalog_candidates = self.kg.query_catalog_by_slots(parsed.items[0].to_slot_dict())
            self._log(
                trace,
                f"[KG_STATIC] 1차 후보 {len(trace.catalog_candidates)}건: "
                f"{[c['name'] for c in trace.catalog_candidates]}",
            )

        # 5) 작업 실행 시작
        self.fsm.set_task_active(True)
        try:
            intent = parsed.intent

            if intent == "query_stock":
                self._pending_clarification = None
                ok, _, _ = self._scan_and_sync(trace, zone="all", run_vlm=False)
                if not ok:
                    return trace
                slots = parsed.items[0].to_slot_dict() if parsed.items else {}
                sellable = self.kg.query_sellable_by_slots(slots)
                trace.success = True
                if not sellable:
                    trace.message = self._format_stock_notice(parsed, fulfilled=0, total=1)
                else:
                    uniq_names = list(dict.fromkeys(str(s["name"]) for s in sellable if s.get("name")))
                    trace.message = f"현재 구매 가능한 상품은 {', '.join(uniq_names)}입니다. 총 {len(sellable)}개가 준비되어 있습니다."
                self._log(trace, f"[STOCK] {trace.message}")
                return trace

            if intent == "remote":
                self._pending_clarification = None
                trace.allowed = False
                trace.message = "원격 모드는 관리자 키 인증(/store/verify_remote_key)을 통해서만 전환할 수 있습니다."
                self._log(trace, f"[BLOCKED] {trace.message}")
                return trace

            if intent == "order":
                active_items = [item for item in parsed.items if item.quantity > 0]
                if not active_items:
                    self._pending_clarification = None
                    trace.success = True
                    trace.message = "주문이 철회되어 상품을 출고하지 않습니다."
                    self._log(trace, "[ORDER_WITHDRAWN] 발화 내 수량 철회로 최종 수량 0 -> 출고 생략")
                    return trace
                parsed = parsed.model_copy(update={"items": active_items})
                if not parsed.items:
                    return self._finish_with_clarification(
                        trace,
                        question="어떤 상품을 찾으시나요? 상품명이나 맛, 색상을 말씀해 주세요.",
                        reason="주문 상품 조건 누락",
                        candidates=[],
                        raw_text=text,
                    )
                for item in parsed.items:
                    slots = item.to_slot_dict()
                    rel = self.kg.infer_ontology_relations(slots, raw_text=text)
                    normal_cands = rel["normal_candidates"]
                    all_cands = rel["all_candidates"]

                    if not normal_cands and any(c.get("requires_remote_auth") for c in all_cands):
                        self._pending_clarification = None
                        names = ", ".join(
                            c["name"] for c in all_cands if c.get("requires_remote_auth") and c.get("name")
                        )
                        trace.allowed = False
                        trace.message = (
                            f"{names or '해당 상품'}은 성인 확인 및 원격 관리자 인증이 필요한 상품입니다. "
                            "담당 직원을 호출했으니 잠시만 기다려 주세요."
                        )
                        self._log(trace, f"[REMOTE_AUTH_REQUIRED] {trace.message}")
                        return trace

                    if rel["match_type"] == "related":
                        rel_names = [c["name"] for c in rel["related_candidates"] if c.get("name")]
                        if len(rel_names) == 1:
                            q_msg = f"원하시는 상품이 {rel_names[0]} 맞나요?"
                        else:
                            q_msg = f"원하시는 상품이 {', '.join(rel_names)} 중에 있나요? 어떤 상품으로 드릴까요?"
                        return self._finish_with_clarification(
                            trace,
                            question=q_msg,
                            reason=f"유사 상품 확인: {', '.join(rel_names)}",
                            candidates=rel_names,
                            raw_text=text,
                        )

                    if rel["match_type"] == "none":
                        sellable_names = ", ".join(
                            str(c["name"])
                            for c in self.kg.query_catalog_by_slots({})
                            if c.get("name")
                        )
                        return self._finish_with_clarification(
                            trace,
                            question=(
                                f"죄송해요, 말씀하신 상품은 현재 매장에 없어요. "
                                f"저희 매장에는 {sellable_names or '과자와 음료'}가 준비되어 있는데, 이 중 원하시는 상품이 있으실까요?"
                            ),
                            reason="미취급 상품 안내",
                            candidates=[],
                            raw_text=text,
                        )

                    # 단일 상품(quantity=1)에 상품명 미지정 & 제외조건/아무거나 명시가 없는데 2종 이상 매칭되면 확인질문
                    is_explicit_open = bool(item.exclude) or item.quantity > 1 or any(
                        kw in text for kw in ("아무", "상관없", "랜덤", "전부", "모두")
                    )
                    if len(normal_cands) > 1 and not item.name and not is_explicit_open:
                        cand_names = [c["name"] for c in normal_cands if c.get("name")]
                        cond_desc = ", ".join(
                            f"{k}={v}" for k, v in slots.items() if v and k != "exclude"
                        )
                        return self._finish_with_clarification(
                            trace,
                            question=f"조건({cond_desc})에 해당하는 상품이 {', '.join(cand_names)} 여러 종 있습니다. 어느 상품을 드릴까요?",
                            reason=f"온톨로지 다중 후보({cond_desc})",
                            candidates=cand_names,
                            raw_text=text,
                        )

                self._pending_clarification = None
                return self._run_storeplan_loop(
                    trace, parsed, zone="all", reuse_verified_scan=had_recent_partial,
                )

            if intent in ("inspect", "dispose"):
                self._pending_clarification = None
                return self._run_storeplan_loop(trace, parsed, zone="inspect")

            if intent == "inbound":
                self._pending_clarification = None
                if self._inbound_flip_zone_trial and trial_target is None:
                    return self._finish_with_clarification(
                        trace,
                        question="입고상자에서 어떤 상품을 정리할까요? 아몬드 빼빼로를 정리해 달라고 말씀해 주세요.",
                        reason="입고 시험 상품 확인",
                        candidates=["아몬드 빼빼로", "포스틱", "토마토주스"],
                        raw_text=text,
                    )
                if self._inbound_flip_zone_trial:
                    return self._run_inbound_flip_zone_trial(trace, target_spec=trial_target)
                # 입고 정리는 진열대 배치(+정렬) 완료 후 곧바로 홈 복귀로 종료한다(유통기한/오염 검수는 별도 inspect 명령으로 수행).
                return self._run_storeplan_loop(trace, parsed, zone="inbound", return_home=True)

            trace.message = f"지원하지 않는 intent입니다: {intent}"
            return trace
        finally:
            self.fsm.set_task_active(False)

    def _resolve_inbound_trial_target(self, command: str) -> tuple[str, str, str] | None:
        """직원 입고 명령에서 타겟 상품(표시명, YOLO 앞면 클래스, 로봇 카테고리 키)을 해석한다."""
        has_action_kw = any(kw in command for kw in ("정리", "입고", "옮겨", "꺼내", "집어", "플립존"))
        in_clarify = (
            self._pending_clarification is not None
            and self._pending_clarification.get("reason") == "입고 시험 상품 확인"
        )
        if any(kw in command for kw in ("빼빼로", "아몬드", "초록", "단과자", "초콜릿")) and (
            has_action_kw or in_clarify or command in {"아몬드빼빼로", "빼빼로"}
        ):
            return ("아몬드 빼빼로", "pepero_almond_front", "pepero_almond")
        if any(kw in command for kw in ("포스틱", "파란", "파랑", "봉지과자", "짠과자", "감자")) and (
            has_action_kw or in_clarify or command in {"포스틱"}
        ):
            return ("포스틱", "postick_front", "postick")
        if any(kw in command for kw in ("토마토주스", "토마토", "주스", "병음료", "음료")) and (
            has_action_kw or in_clarify or command in {"토마토주스", "병음료", "주스", "음료", "음료수"}
        ):
            return ("토마토주스", "drink_front", "drink")
        if in_clarify and command in {"응", "네", "그래", "맞아"}:
            return ("아몬드 빼빼로", "pepero_almond_front", "pepero_almond")
        return None

    def _run_inbound_flip_zone_trial(
        self,
        trace: PipelineTrace,
        target_spec: tuple[str, str, str] | None = None,
    ) -> PipelineTrace:
        """입고상자 내 뒤엉킨 상품들 중 직원이 지시한 타겟 상품을 비전으로 인식·판단해 플립존으로 옮긴다."""
        target_label, target_yolo_cls, target_category = target_spec or (
            "아몬드 빼빼로", "pepero_almond_front", "pepero_almond",
        )
        destination = self.domain.flip_zone_pose
        bounds = self.domain.zone_bounds.get("inbound_box")
        if destination is None or not bounds or "z_range" not in bounds:
            trace.message = "입고상자와 플립존 설정이 필요합니다."
            return trace

        ok, err = self._run_step(trace, RobotActionStep(
            action_type="scan_inbound_pose", reason="입고상자 촬영 자세로 이동",
        ))
        if not ok:
            trace.message = f"입고상자 촬영 자세 이동 실패: {err}"
            return trace

        ok, err, products, containers = self._scan_fn("inbound_trial", False)
        if not ok:
            trace.message = f"입고상자 스캔 실패: {err}"
            return trace

        self.kg.sync_from_scan(products, containers)
        self._last_products = list(products)
        x_range, y_range, z_range = bounds["x_range"], bounds["y_range"], bounds["z_range"]
        # 상자 벽에서 최소 그리퍼 간섭 여유(25mm)를 확보한 입고상자 내부 후보를 허용한다.
        wall_margin_mm = 25.0
        candidates = []
        observed = []
        for product in products:
            pose = list(_get_field(product, "pose_3d_base", []))
            name = _get_field(product, "product_name", "")
            backside = _get_field(product, "is_backside", True)
            confidence = _get_field(product, "confidence", 0.0)
            yolo_class = _get_field(product, "yolo_class", "")
            if yolo_class != target_yolo_cls or backside:
                reason = "대상 앞면 클래스 아님"
            elif not 0.7 <= confidence <= 1.0:
                reason = "신뢰도 범위 밖"
            elif not is_valid_pose(pose, min_len=4):
                reason = "좌표 형식 오류"
            elif not (x_range[0] + wall_margin_mm <= pose[0] <= x_range[1] - wall_margin_mm
                      and y_range[0] + wall_margin_mm <= pose[1] <= y_range[1] - wall_margin_mm):
                reason = "입고상자 중앙 XY 범위 밖"
            elif not z_range[0] <= pose[2] <= z_range[1]:
                reason = f"표면 Z {pose[2]:.1f} mm가 범위 [{z_range[0]:.1f}, {z_range[1]:.1f}] mm 밖"
            else:
                reason = "파지 후보"
                candidates.append((product, pose))
            observed.append(
                f"{name}({yolo_class}, 신뢰도={confidence:.2f}, 좌표={pose}): {reason}"
            )

        if not candidates:
            trace.message = (
                f"입고상자 중앙의 앞면 {target_label} 후보 {len(candidates)}개. "
                f"전체 검출 {len(products)}개: {', '.join(observed)}"
            )
            return trace
        cx = (x_range[0] + x_range[1]) / 2.0
        cy = (y_range[0] + y_range[1]) / 2.0
        # 2층(위쪽 노출, depth_layer=1) 상품을 최우선 선택하고, 같은 층이면 상자 중앙에 가까운 후보를 선택한다.
        candidates.sort(
            key=lambda item: (
                int(_get_field(item[0], "depth_layer", 1)),
                (item[1][0] - cx) ** 2 + (item[1][1] - cy) ** 2,
            )
        )
        product, pose = candidates[0]
        detected_name = str(_get_field(product, "product_name", "") or "")
        exec_category = (
            detected_name
            if target_category == "drink" and detected_name in ("drink_lying", "drink_standing")
            else target_category
        )

        ok, err = self._run_step(trace, RobotActionStep(
            action_type="pick_place",
            track_id=_get_field(product, "track_id", ""),
            target_pose=pose,
            dest_pose=list(destination),
            product_category=exec_category,
            reason=f"입고상자 앞면 {target_label} {pose} → 플립존 {destination}",
            grasp_point_base=list(_get_field(product, "grasp_point_base", [0.0, 0.0, 0.0, 0.0])),
            approach_vec=list(_get_field(product, "approach_vec", [0.0, 0.0, 0.0])),
        ))
        trace.success = ok
        trace.message = f"입고상자 앞면 {target_label}을(를) 플립존으로 이동했습니다." if ok else f"플립존 이동 실패: {err}"
        return trace

    def _belongs_to_other_occupied_slot(
        self,
        x: float,
        y: float,
        dest_id: str,
        dest_x: float,
        dest_y: float,
        other_occupied_slots: set[str] | frozenset[str] | None,
        y_shift: float = 0.0,
    ) -> bool:
        """검출 좌표 (x, y)가 현재 목표 슬롯(dest_id)보다 이미 점유된 같은 단의 다른 슬롯에 더 가까우면 True."""
        if not dest_id or not other_occupied_slots or "_" not in dest_id:
            return False
        tier_prefix = dest_id.rsplit("_", 1)[0] + "_"
        dist_self = hypot(x - dest_x, y - (dest_y + y_shift))
        for other_id in other_occupied_slots:
            if other_id == dest_id or not other_id.startswith(tier_prefix):
                continue
            other_pose = self.domain.tier_slot_poses.get(other_id)
            if not other_pose:
                continue
            dist_other = hypot(x - other_pose[0], y - (other_pose[1] + y_shift))
            if dist_other + 15.0 < dist_self:
                return True
        return False

    def _align_tier_2_drink(
        self,
        trace: PipelineTrace,
        step: RobotActionStep,
        dest_id: str = "",
        other_occupied_slots: set[str] | frozenset[str] | None = None,
    ) -> str:
        """2단 음료 배치 직후 스캔으로 실제 안착을 검증하고, 진열대에 있을 때만 정렬한다.

        반환값:
        - "OK": 진열대에 상품이 확인되어 정렬 완료(또는 각도 정상 밀어넣기 완료)
        - "MISSING": 스캔 결과 진열대에 상품이 없어 빈 선반 정렬을 생략함(슬롯/재고 롤백 필요)
        - "ERROR": 스캔 또는 정렬 액션 실행 자체 실패
        """
        ok, products, _ = self._scan_and_sync(trace, zone="display", run_vlm=False)
        if not ok:
            return "ERROR"

        dest_x, dest_y = step.dest_pose[:2]
        nearest = None
        nearest_tid = ""
        best_distance = 180.0
        for product in products:
            pose = _get_field(product, "pose_3d_base", [])
            if not is_valid_pose(pose, min_len=4):
                continue
            x, y, z, rz = pad_pose4(pose)
            distance = hypot(x - dest_x, y - dest_y)
            if z < 70.0 or z > 190.0 or distance > best_distance:
                continue
            if self._belongs_to_other_occupied_slot(x, y, dest_id, dest_x, dest_y, other_occupied_slots):
                continue
            yolo_class = _get_field(product, "yolo_class", "")
            name = _get_field(product, "product_name", "")
            key = self.kg.get_robot_product_key(yolo_class, name)
            if key in ("drink", "drink_standing", "drink_lying") or yolo_class in (
                "drink_front", "drink_back", "drink_standing", "drink_lying", "product_back",
            ):
                nearest, best_distance = [x, y, z, rz], distance
                nearest_tid = str(_get_field(product, "track_id", "") or "")

        self._log(
            trace,
            f"[ALIGN_TIER2_SCAN] detected={len(products)}, matched={nearest}",
        )

        if nearest is None:
            # 2단 스캔에서 방금 놓으려던 음료가 전혀 검출되지 않으면 파지/이송 중 낙하한 것이므로
            # 빈 선반을 정렬하지 않고 호출자에서 슬롯 점유·재고를 롤백한 뒤 입고 재스캔으로 재시도한다.
            self._log(trace, "[ALIGN_TIER2_MISSING] 2단 진열대 음료 미검출 → 빈 선반 정렬 생략 및 슬롯/재고 롤백")
            return "MISSING"
        if (
            nearest_tid
            and dest_id
            and nearest_tid != f"placed_{dest_id}"
            and hasattr(self.kg, "clear_observed_keys")
        ):
            self.kg.clear_observed_keys([nearest_tid])

        dx = abs(nearest[0] - dest_x)
        dy = abs(nearest[1] - dest_y)
        obs_rz_zyz = 180.0 if abs(abs(nearest[3]) - 180.0) < 1e-6 else (-nearest[3])
        axis_err = abs((obs_rz_zyz - step.dest_pose[3] + 90.0) % 180.0 - 90.0)
        if dx <= 25.0 and dy <= 15.0 and axis_err <= 7.0:
            self._log(
                trace,
                f"[ALIGN_TIER2_PUSH_ONLY] 2단 음료 각도 정상(dx={dx:.1f}mm, dy={dy:.1f}mm, err={axis_err:.1f}°) → 재파지 생략, 뒤로 밀어넣기만 실행",
            )
            ok, err = self._run_step(trace, RobotActionStep(
                action_type="align_drink",
                track_id=step.track_id,
                target_pose=[0.0, 0.0, 0.0, 0.0],
                dest_pose=list(step.dest_pose),
                product_category="drink_lying",
                reason="2단 음료 뒤로 밀어넣기 정렬 (각도 정상 · 재파지 생략)",
            ))
            if not ok:
                trace.message = err
                return "ERROR"
            return "OK"

        obs_text = [round(v, 1) for v in nearest]
        ok, err = self._run_step(trace, RobotActionStep(
            action_type="align_drink",
            track_id=step.track_id,
            target_pose=nearest,
            dest_pose=list(step.dest_pose),
            product_category="drink_lying",
            reason=f"2단 음료 스캔 좌표로 정렬 (obs={obs_text})",
        ))
        if not ok:
            trace.message = err
            return "ERROR"
        return "OK"

    def _is_postick(self, yolo_class: str, name: str) -> bool:
        return (
            self.kg.get_robot_product_key(yolo_class, name) == "postick"
            or "postick" in yolo_class.lower()
            or "postick" in name.lower()
            or "포스틱" in name
        )

    def _align_tier_1_postick(
        self,
        trace: PipelineTrace,
        step: RobotActionStep,
        dest_id: str = "",
        other_occupied_slots: set[str] | frozenset[str] | None = None,
    ) -> str:
        """1단 진열대 포스틱 배치 직후 스캔으로 실제 안착을 검증하고, 오차가 클 때만 저고도 정밀 정렬을 수행한다."""
        ok, products, _ = self._scan_and_sync(trace, zone="display", run_vlm=False)
        if not ok:
            return "ERROR"

        dest_x, dest_y = step.dest_pose[:2]
        nearest = None
        nearest_tid = ""
        nearest_gp = [0.0, 0.0, 0.0, 0.0]
        best_distance = 175.0
        for product in products:
            pose = _get_field(product, "pose_3d_base", [])
            if not is_valid_pose(pose, min_len=4):
                continue
            x, y, z, rz = pad_pose4(pose)
            distance = hypot(x - dest_x, y - dest_y)
            if z < -30.0 or z > 115.0 or distance > best_distance:
                continue
            if self._belongs_to_other_occupied_slot(x, y, dest_id, dest_x, dest_y, other_occupied_slots):
                continue
            yolo_class = _get_field(product, "yolo_class", "")
            name = _get_field(product, "product_name", "")
            if self._is_postick(yolo_class, name) or yolo_class == "product_back":
                nearest, best_distance = [x, y, z, rz], distance
                nearest_tid = str(_get_field(product, "track_id", "") or "")
                nearest_gp = list(_get_field(product, "grasp_point_base", [0.0, 0.0, 0.0, 0.0]))

        self._log(trace, f"[ALIGN_TIER1_SCAN] detected={len(products)}, matched={nearest}")
        if nearest is None:
            self._log(trace, "[ALIGN_TIER1_MISSING] 1단 진열대 포스틱 미검출 → 빈 선반 정렬 생략 및 슬롯/재고 롤백")
            return "MISSING"
        # 1단 배치 직후 display 스캔에서 슬롯 바깥(Flip Zone 경계)으로 잡힌 동일 포스틱이
        # 별도 flip_zone 유령 객체로 KG에 남아 다음 입고 루프에서 중복 진열을 시도하지 않도록 정리한다.
        if (
            nearest_tid
            and dest_id
            and nearest_tid != f"placed_{dest_id}"
            and hasattr(self.kg, "clear_observed_keys")
        ):
            self.kg.clear_observed_keys([nearest_tid])

        obs_rz_zyz = 180.0 if abs(abs(nearest[3]) - 180.0) < 1e-6 else (-nearest[3])
        axis_err = abs((obs_rz_zyz - step.dest_pose[3] + 90.0) % 180.0 - 90.0)
        pos_err = hypot(nearest[0] - dest_x, nearest[1] - dest_y)
        if axis_err <= 5.0 and pos_err <= 25.0:
            self._log(
                trace,
                f"[ALIGN_TIER1_SKIP] 1단 포스틱 각도·위치 정상(err={axis_err:.1f}°, pos={pos_err:.0f}mm) → 정렬 생략",
            )
            return "OK"

        obs_text = [round(v, 1) for v in nearest]
        ok_align, err_align = self._run_step(trace, RobotActionStep(
            action_type="align_postick",
            track_id=step.track_id,
            target_pose=nearest,
            dest_pose=list(step.dest_pose),
            product_category="postick",
            reason=f"1단 포스틱 저고도 정밀 정렬 (err={axis_err:.1f}°, pos={pos_err:.0f}mm, obs={obs_text})",
            grasp_point_base=nearest_gp,
        ))
        if not ok_align:
            if trace.safety_stop:
                trace.message = err_align
                return "ERROR"
            self._log(trace, f"[ALIGN_TIER1_SKIP] 포스틱 각도 정렬 생략 후 계속 진행 ({err_align})")
        return "OK"

    def _is_pepero(self, yolo_class: str, name: str) -> bool:
        return (
            self.kg.get_robot_product_key(yolo_class, name) == "pepero_almond"
            or "pepero" in yolo_class.lower()
            or "pepero" in name.lower()
            or "빼빼로" in name
        )

    def _verify_tier_3_pepero_presence(
        self,
        trace: PipelineTrace,
        step: RobotActionStep,
        dest_id: str = "",
        other_occupied_slots: set[str] | frozenset[str] | None = None,
    ) -> str:
        """3단 빼빼로 배치 직후 스캔으로 실제 선반 안착 여부만 확인한다(재파지 align_pepero 동작은 수행하지 않음)."""
        ok, products, _ = self._scan_and_sync(trace, zone="display", run_vlm=False)
        if not ok:
            return "ERROR"

        dest_x, dest_y = step.dest_pose[:2]
        nearest = None
        nearest_tid = ""
        best_distance = 160.0
        for product in products:
            pose = _get_field(product, "pose_3d_base", [])
            if not is_valid_pose(pose, min_len=4):
                continue
            x, y, z, rz = pad_pose4(pose)
            # 실기 하단 파지(+30mm Y)와 시뮬 중심(0mm Y) 모두 수용하도록 중심점(+15mm Y) 기준 거리를 평가한다.
            distance = hypot(x - dest_x, y - (dest_y + 15.0))
            if z < 130.0 or z > 265.0 or distance > best_distance:
                continue
            if self._belongs_to_other_occupied_slot(
                x, y, dest_id, dest_x, dest_y, other_occupied_slots, y_shift=15.0,
            ):
                continue
            yolo_class = _get_field(product, "yolo_class", "") or ""
            name = _get_field(product, "product_name", "") or ""
            if yolo_class.lower() == "product_back" or self._is_pepero(yolo_class, name):
                nearest, best_distance = [x, y, z, rz], distance
                nearest_tid = str(_get_field(product, "track_id", "") or "")

        self._log(trace, f"[VERIFY_TIER3_SCAN] detected={len(products)}, matched={nearest}")
        if nearest is None:
            self._log(trace, "[VERIFY_TIER3_MISSING] 3단 진열대 빼빼로 미검출 → 슬롯/재고 롤백 및 재시도")
            return "MISSING"
        if (
            nearest_tid
            and dest_id
            and nearest_tid != f"placed_{dest_id}"
            and hasattr(self.kg, "clear_observed_keys")
        ):
            self.kg.clear_observed_keys([nearest_tid])
        return "OK"

    def _align_tier_3_pepero(self, trace: PipelineTrace, step: RobotActionStep) -> bool:
        ok, products, _ = self._scan_and_sync(trace, zone="display", run_vlm=False)
        if not ok:
            return False

        dest_x, dest_y = step.dest_pose[0], step.dest_pose[1] + 30.0
        nearest = None
        best_distance = 180.0
        for product in products:
            pose = _get_field(product, "pose_3d_base", [])
            if len(pose) != 4 or not is_valid_pose(pose, min_len=4):
                continue
            x, y, z, rz = pad_pose4(pose)
            distance = hypot(x - dest_x, y - dest_y)
            if z < 130.0 or distance > best_distance:
                continue
            yolo_class = _get_field(product, "yolo_class", "") or ""
            name = _get_field(product, "product_name", "") or ""
            if yolo_class.lower() == "product_back" or self._is_pepero(yolo_class, name):
                nearest, best_distance = [x, y, z, rz], distance

        self._log(trace, f"[ALIGN_TIER3_SCAN] detected={len(products)}, matched={nearest}")
        if nearest is None:
            self._log(trace, "[ALIGN_TIER3_SKIP] 3단 슬롯에서 빼빼로가 검출되지 않아 정렬을 생략합니다.")
            return True
        obs_x, obs_y, _, obs_rz = nearest
        obs_rz_zyz = 180.0 if abs(abs(obs_rz) - 180.0) < 1e-6 else (-obs_rz)
        axis_err = abs((obs_rz_zyz + 90.0) % 180.0 - 90.0)
        if abs(obs_x - dest_x) <= 15.0 and abs(obs_y - dest_y) <= 15.0 and axis_err <= 8.0:
            self._log(
                trace,
                f"[ALIGN_TIER3_SKIP] 이미 정렬 범위 내(dx={obs_x - dest_x:.1f}mm, "
                f"dy={obs_y - dest_y:.1f}mm, err={axis_err:.1f}°)라 재파지를 생략합니다.",
            )
            return True
        obs_text = [round(v, 1) for v in nearest]
        ok, err = self._run_step(trace, RobotActionStep(
            action_type="align_pepero",
            track_id=step.track_id,
            target_pose=nearest,
            dest_pose=list(step.dest_pose),
            product_category="pepero_almond",
            reason=f"3단 빼빼로 스캔 좌표로 재파지 정렬 (obs={obs_text})",
        ))
        if not ok:
            trace.message = err
        return ok

    def _run_storeplan_loop(
        self,
        trace: PipelineTrace,
        parsed: OrderConditions,
        zone: str,
        confirm_partial: bool = False,
        return_home: bool = True,
        reuse_verified_scan: bool = False,
    ) -> PipelineTrace:
        """STOREPLAN 통합 폐루프: 스캔 → 2차 LLM TaskSpec → Subgoal별 BFS → 1스텝 실행 → 재스캔."""
        reorient_counts: dict[str, int] = {}
        grasp_retry_counts: dict[str, int] = {}
        buffer_stack: list[BufferEntry] = []

        total_requested = sum(item.quantity for item in parsed.items) if parsed.intent == "order" else 0
        checkout_fulfilled = 0
        last_unfulfillable: str | None = None
        moved = False
        exceeded_loops = True
        skip_next_scan_pose = False
        staged_flip = False
        staged_flip_expected_key: str | None = None
        staged_flip_expected_name: str | None = None
        staged_flip_attempts = 0
        max_staged_flip_attempts = 2
        staged_flip_recenter_count = 0
        staged_flip_post_pullout = False
        staged_slot = None
        resume_inbound = False
        closeup_cache: dict[tuple[str, int, int], tuple[str, str, str]] = {}
        nudge_counts: dict[tuple[str, int, int], int] = {}
        tier_missing_retries: dict[str, int] = {}
        flip_missing_retries = 0
        pending_flip_recovery = False
        flip_direct_rescan_done = False
        staged_standing_tip_attempts = 0

        if zone in ("inbound", "inspect", "display") and hasattr(self.kg, "_observed_memory") and hasattr(self.kg, "clear_observed_keys"):
            # 이전 명령이 Flip Zone 단계에서 실패/중단된 뒤 새 명령을 실행할 때,
            # 이전 실행의 유령 Flip Zone/unknown 기억이 새 작업에 간섭하지 않도록 정리한다.
            stale_keys: list[str] = []
            for tid, rec in list(self.kg._observed_memory.items()):
                raw_pose = rec.get("pose_3d_base")
                p_ok = is_valid_pose(raw_pose, min_len=3)
                loc = self.domain.classify_location(
                    tid, pad_pose4(raw_pose) if p_ok else (0.0, 0.0, 0.0, 0.0), p_ok, []
                )
                if loc in ("flip_zone", "unknown"):
                    stale_keys.append(tid)
            if stale_keys:
                cleared = self.kg.clear_observed_keys(stale_keys)
                self._log(trace, f"[INBOUND_CLEANUP] 이전 미완료 Flip Zone 기억 {cleared}건 초기화 ({stale_keys})")

        for cycle_idx in range(1, self.max_rescan_loops + 1):
            scan_zone = "flip_zone" if staged_flip else zone
            reused_prev_scan = bool(
                reuse_verified_scan and cycle_idx == 1 and not staged_flip and self._last_products
            )
            if reused_prev_scan:
                self._log(
                    trace,
                    "[REUSE_VERIFIED_SCAN] 직전 품절 확인 시 검수 완료된 매대 상태 재사용 (중복 오염·유통기한 확인 생략)",
                )
            else:
                # 입고(inbound) 단계에서는 VLM 없이 좌표/앞뒤만 즉시 스캔하고, 후속 inspect 단계에서 VLM 일괄 검수
                # camera_orbit_scan(drink_standing reorient) 직후에는 로봇이 90° 측면 촬영 자세이므로 scan_pose 이동 생략
                ok, _, _ = self._scan_and_sync(
                    trace,
                    zone=scan_zone,
                    run_vlm=(zone != "inbound"),
                    skip_pose_move=skip_next_scan_pose,
                )
                skip_next_scan_pose = False
                moved = True
                if not ok:
                    return trace

            snap = self.kg.get_world_state_snapshot(display_tiers=self._display_tiers)
            world_state = self.domain.build_world_state(
                snap,
                reorient_counts=reorient_counts,
                buffer_stack=buffer_stack,
            )
            if not reused_prev_scan and zone in ("inspect", "all") and self.enable_closeup_inspect:
                if self._run_closeup_reinspect(
                    trace, world_state, closeup_cache, parsed=parsed, observed_zone=zone
                ):
                    snap = self.kg.get_world_state_snapshot(display_tiers=self._display_tiers)
                    world_state = self.domain.build_world_state(
                        snap,
                        reorient_counts=reorient_counts,
                        buffer_stack=buffer_stack,
                    )
            if zone == "inspect" and self.enable_front_scan:
                has_shelf_drink = any(
                    p.location.startswith("tier_")
                    and (
                        p.robot_product_key in ("drink", "drink_standing", "drink_lying")
                        or p.yolo_class == "drink_front"
                    )
                    and self._matches_inspect_filter(p, parsed, trace)
                    for p in world_state.products
                )
                if has_shelf_drink:
                    front_ok, _, _ = self._scan_and_sync(
                        trace, zone="shelf_front", run_vlm=True, allow_pose_fail=True
                    )
                    if front_ok:
                        snap = self.kg.get_world_state_snapshot(display_tiers=self._display_tiers)
                        world_state = self.domain.build_world_state(
                            snap,
                            reorient_counts=reorient_counts,
                            buffer_stack=buffer_stack,
                        )
            flip_products = [p for p in world_state.products if p.location == "flip_zone"]
            if flip_products:
                pending_flip_recovery = False
            if staged_flip and not flip_products:
                if zone in ("inbound", "inspect") and flip_missing_retries < 2:
                    flip_missing_retries += 1
                    pending_flip_recovery = True
                    staged_standing_tip_attempts = 0
                    if hasattr(self.kg, "clear_observed_keys"):
                        self.kg.clear_observed_keys(["staged_flip_item"])
                    staged_flip = False
                    staged_flip_attempts = 0
                    staged_flip_recenter_count = 0
                    staged_flip_post_pullout = False
                    staged_slot = None
                    self._log(
                        trace,
                        f"[FLIP_ZONE_MISSING_RETRY] Flip Zone에 상품 미검출(이송 중 낙하 추정) → "
                        f"{zone} 재스캔 복귀 ({flip_missing_retries}/2회차)",
                    )
                    trace.cycles.append(
                        {"cycle": cycle_idx, "observed": [], "flip_missing_retry": flip_missing_retries}
                    )
                    continue
                staged_flip_expected_key = staged_flip_expected_name = None
                trace.message = "Flip Zone 재스캔에서 뒤집기 대상 상품의 좌표를 확인하지 못했습니다."
                return trace
            cycle_info: dict[str, Any] = {
                "cycle": cycle_idx,
                "observed": [
                    {
                        "track_id": p.track_id,
                        "name": p.name,
                        "status": p.status,
                        "is_backside": p.is_backside,
                        "depth_layer": p.depth_layer,
                        "location": p.location,
                        "z_mm": round(p.pose[2], 1) if p.pose_valid else None,
                    }
                    for p in world_state.products
                ],
            }

            explorer_ctx: dict[str, Any] | None = None
            if self.scene_explorer is not None and not staged_flip:
                try:
                    exp_res = self.scene_explorer.explore(parsed, self.kg)
                    explorer_ctx = exp_res.to_prompt_dict()
                    cycle_info["explorer_queries"] = exp_res.tool_calls
                    cycle_info["explorer_summary"] = exp_res.summary
                    self._log(
                        trace,
                        f"[SCENE_EXPLORER] Ask {len(exp_res.tool_calls)}건 ({exp_res.elapsed_ms:.0f}ms): {exp_res.summary}",
                    )
                except Exception as exc:
                    self._log(trace, f"[SCENE_EXPLORER_WARN] {exc}")

            try:
                if staged_flip:
                    product = flip_products[0]
                    if (
                        product.yolo_class.lower() == "product_back"
                        and staged_flip_expected_key in ("pepero_almond", "postick", "drink_lying")
                        and product.robot_product_key != staged_flip_expected_key
                    ):
                        self._log(
                            trace,
                            f"[FLIP_CONTEXT_KEEP] {product.track_id} "
                            f"{product.robot_product_key} -> {staged_flip_expected_key}",
                        )
                        is_expected_drink = staged_flip_expected_key == "drink_lying"
                        expected_cat = (
                            "bottle" if is_expected_drink
                            else ("paper_box" if staged_flip_expected_key == "pepero_almond" else "snack_bag")
                        )
                        product = replace(
                            product,
                            robot_product_key=staged_flip_expected_key,
                            robot_category=expected_cat,
                            name=staged_flip_expected_name or staged_flip_expected_key,
                            is_backside=(ENABLE_DRINK_REORIENT if is_expected_drink else True),
                            status=("Unjudgeable" if (is_expected_drink and not ENABLE_DRINK_REORIENT) else "NeedsReorientation"),
                            grasp_point_base=(0.0, 0.0, 0.0, 0.0),
                        )
                        world_state = world_state.replace_product(product)
                    if (
                        not product.is_drink
                        and product.pose_valid
                        and product.pose[2] >= 95.0
                        and staged_standing_tip_attempts < 2
                    ):
                        staged_standing_tip_attempts += 1
                        fz_ref = self.domain.flip_zone_pose or (275.1, 0.1, 15.0, 0.0)
                        px_s, py_s, pz_s, prz_s = product.pose
                        # 직립 단면(88x23mm)의 단축(prz_s) 방향 중 Flip Zone 중심 쪽을 선택해 상단 옆면을 밀어 평평하게 눕힌다.
                        ang_thin = radians(prz_s)
                        nx, ny = cos(ang_thin), sin(ang_thin)
                        if nx * (fz_ref[0] - px_s) + ny * (fz_ref[1] - py_s) < 0.0:
                            nx, ny = -nx, -ny
                        tip_dest = [
                            max(220.0, min(335.0, px_s + 45.0 * nx)),
                            max(-95.0, min(85.0, py_s + 45.0 * ny)),
                            pz_s,
                            0.0,
                        ]
                        tip_cat = (
                            product.execution_category
                            if product.execution_category in ("pepero_almond", "product_back", "paper_box")
                            else "pepero_almond"
                        )
                        ok_tip, err_tip = self._run_step(trace, RobotActionStep(
                            action_type="nudge_from_wall",
                            track_id=product.track_id,
                            product_category=tip_cat,
                            target_pose=[px_s, py_s, pz_s, prz_s],
                            dest_pose=tip_dest,
                            reason=f"Flip Zone에 세워진 '{product.name or product.track_id}'(Z={pz_s:.0f}mm) 눕히기",
                        ))
                        if ok_tip:
                            self._log(
                                trace,
                                f"[FLIP_STANDING_TIP] {product.track_id} 직립 감지(Z={pz_s:.1f}mm) -> 눕히기 완료 후 재스캔",
                            )
                            trace.cycles.append(cycle_info)
                            continue
                        self._log(trace, f"[FLIP_STANDING_TIP_SKIP] ({err_tip})")
                    # Flip Zone 스캔 결과(앞면/뒷면)를 그대로 따라 뒤집기 여부를 결정한다.
                    # (단, ENABLE_DRINK_REORIENT=False이면 음료는 Flip Zone에서도 뒤집기 없이 바로 진열한다.)
                    needs_flip_now = (
                        (ENABLE_DRINK_REORIENT or not product.is_drink)
                        and (
                            product.is_backside
                            or product.status == "NeedsReorientation"
                        )
                    )
                    if needs_flip_now:
                        if staged_flip_attempts >= max_staged_flip_attempts:
                            trace.message = (
                                f"Flip Zone에서 '{product.name or product.track_id}'을(를) "
                                f"{staged_flip_attempts}회 뒤집은 뒤에도 앞면을 확인하지 못했습니다."
                            )
                            return trace
                        if staged_flip_attempts > 0:
                            # 직전 뒤집기에서 아직 뒷면이면 Flip Zone 중심 재정렬 후 다시 뒤집기를 허용한다.
                            reorient_counts.pop(product.track_id, None)
                            product = replace(product, reorient_count=0)
                            world_state = world_state.replace_product(product)
                            self._log(
                                trace,
                                f"[FLIP_RETRY] '{product.name or product.track_id}' 아직 뒷면 → "
                                f"재정렬·재뒤집기 ({staged_flip_attempts + 1}/{max_staged_flip_attempts}회차)",
                            )
                        # Flip Zone 재스캔 결과 진열대(tier_2/tier_3) 근처에 붙었거나 중심에서 크게 밀렸으면
                        # 진열대와 충분한 여유가 있는 바깥쪽 작업 공간으로 먼저 빼거나 정중앙 재정렬 후 뒤집는다.
                        fz_pose = self.domain.flip_zone_pose
                        is_postick_prod = product.execution_category == "postick"
                        yaw_skew = (
                            abs(((product.pose[3] + 180.0) % 360.0) - 180.0)
                            if product.pose_valid
                            else 0.0
                        )
                        recenter_limit = 3 if yaw_skew > 30.0 else 2
                        if fz_pose is not None and product.pose_valid and staged_flip_recenter_count < recenter_limit and not product.is_drink:
                            # 포스틱은 2·3단 진열대 간섭 회피와 하단 시야 확보를 함께 만족하는 (-25mm X, -15mm Y)에서 뒤집는다.
                            safe_fz = (
                                [fz_pose[0] - 25.0, fz_pose[1] - 15.0, fz_pose[2], 0.0]
                                if is_postick_prod
                                else [fz_pose[0], fz_pose[1], fz_pose[2], 0.0]
                            )
                            dist_fz = hypot(product.pose[0] - safe_fz[0], product.pose[1] - safe_fz[1])
                            shelf_crowded = (
                                product.pose[0] > 310.0
                                or (is_postick_prod and product.pose[0] > 285.0 and product.pose[1] > 40.0)
                            )
                            # 질소 봉지(포스틱)는 중앙을 누르는 상면 드래그(nudge_from_wall)를 금지하고
                            # 평평한 코너 파지(pick_place)로만 안전하게 바깥쪽으로 뺀다.
                            dist_limit = 85.0 if is_postick_prod else 45.0
                            yaw_limit = 25.0 if is_postick_prod else 20.0
                            if shelf_crowded and not is_postick_prod and product.pose[0] > 315.0:
                                staged_flip_recenter_count += 1
                                pull_step = RobotActionStep(
                                    action_type="nudge_from_wall",
                                    track_id=product.track_id,
                                    product_category=product.execution_category,
                                    target_pose=list(product.pose),
                                    dest_pose=safe_fz,
                                    reason="진열대 간섭 회피: 작업대 바깥쪽 여유 공간으로 끌어내기",
                                )
                                ok_pull, err_pull = self._run_step(trace, pull_step)
                                if ok_pull:
                                    self._log(trace, f"[FLIP_SHELF_PULLOUT] {product.track_id} 드래그 완료 → 재스캔")
                                    trace.cycles.append(cycle_info)
                                    continue
                                self._log(trace, f"[FLIP_SHELF_PULLOUT_SKIP] ({err_pull})")
                            elif shelf_crowded or dist_fz > dist_limit or (not product.is_drink and yaw_skew > yaw_limit):
                                staged_flip_recenter_count += 1
                                recenter_step = RobotActionStep(
                                    action_type="pick_place",
                                    track_id=product.track_id,
                                    product_category=product.execution_category,
                                    target_pose=list(product.pose),
                                    dest_pose=safe_fz,
                                    reason=(
                                        f"Flip Zone 진열대 여유 위치 재정렬 "
                                        f"(편차 {dist_fz:.0f}mm, {yaw_skew:.0f}°)"
                                    ),
                                    grasp_point_base=list(product.grasp_point_base),
                                )
                                ok_rc, err_rc = self._run_step(trace, recenter_step)
                                if ok_rc:
                                    self._log(
                                        trace,
                                        f"[FLIP_RECENTER] {product.track_id} 재정렬 완료 ({staged_flip_recenter_count}/{recenter_limit}) → Flip Zone 재스캔",
                                    )
                                    trace.cycles.append(cycle_info)
                                    continue
                                self._log(trace, f"[FLIP_RECENTER_SKIP] 재정렬 생략 ({err_rc})")
                        if not product.is_drink and product.pose_valid and yaw_skew > 30.0:
                            trace.message = (
                                f"Flip Zone에서 '{product.name or product.track_id}'의 각도({product.pose[3]:.1f}°)를 "
                                f"±30° 이내로 정렬하지 못해 뒤집기를 안전 중단했습니다."
                            )
                            return trace
                        subgoal = Subgoal(
                            goal_type="front_facing",
                            track_id=product.track_id,
                            reason=f"Flip Zone 안착 자세로 '{product.name or product.track_id}' 180° 뒤집기",
                        )
                    else:
                        # 뒤집기 직후 2·3단 진열대 바로 앞에 붙어 픽업·선회 공간이 좁으면
                        # 먼저 바깥쪽 여유 공간으로 뺀 뒤 재스캔해 진열대로 안전 이송한다.
                        # 포스틱은 질소 봉지 중앙 압박 방지를 위해 nudge_from_wall 대신 코너 pick_place를 사용한다.
                        fz_pose = self.domain.flip_zone_pose
                        is_postick_prod = product.execution_category == "postick"
                        post_shelf_crowded = (
                            fz_pose is not None
                            and product.pose_valid
                            and not staged_flip_post_pullout
                            and not product.is_drink
                            and (
                                product.pose[0] > 315.0
                                or (is_postick_prod and product.pose[0] > 295.0 and product.pose[1] > 80.0)
                            )
                        )
                        if post_shelf_crowded:
                            staged_flip_post_pullout = True
                            pull_dest = [fz_pose[0] - 25.0, fz_pose[1] - 15.0, fz_pose[2], 0.0]
                            pull_action = "pick_place" if is_postick_prod else "nudge_from_wall"
                            pull_step = RobotActionStep(
                                action_type=pull_action,
                                track_id=product.track_id,
                                product_category=product.execution_category,
                                target_pose=list(product.pose),
                                dest_pose=pull_dest,
                                reason="뒤집기 후 진열대 간섭 회피: 바깥쪽 여유 공간으로 이동",
                                grasp_point_base=list(product.grasp_point_base),
                            )
                            ok_pull, err_pull = self._run_step(trace, pull_step)
                            if ok_pull:
                                self._log(trace, f"[FLIP_POST_PULLOUT] {product.track_id} 바깥쪽 이동 → 재스캔")
                                trace.cycles.append(cycle_info)
                                continue
                            self._log(trace, f"[FLIP_POST_PULLOUT_SKIP] ({err_pull})")
                        slot = self._resolve_flip_target_slot(
                            product, snap["catalog"], parsed, staged_slot, world_state,
                        )
                        if slot is None:
                            free_buf = self.domain.first_free_buffer_slot(world_state)
                            if zone == "inbound" and free_buf is not None:
                                buf_pose = list(self.domain.buffer_slot_poses[free_buf])
                                overflow_step = RobotActionStep(
                                    action_type="pick_place",
                                    track_id=product.track_id,
                                    product_category=product.execution_category,
                                    target_pose=list(product.pose),
                                    dest_pose=buf_pose,
                                    reason=f"해당 품목 진열 단 만석 → '{product.name or product.track_id}' 임시 보관({free_buf})",
                                    grasp_point_base=list(product.grasp_point_base),
                                )
                                ok_ov, err_ov = self._run_step(trace, overflow_step)
                                if ok_ov:
                                    self.kg.apply_robot_move(product.track_id, free_buf, buf_pose)
                                    staged_flip = False
                                    staged_flip_expected_key = staged_flip_expected_name = None
                                    self._log(trace, f"[TIER_FULL_BUFFER] {product.track_id} -> {free_buf} 임시 보관 완료")
                                    trace.cycles.append(cycle_info)
                                    if resume_inbound:
                                        continue
                                    exceeded_loops = False
                                    break
                                self._log(trace, f"[TIER_FULL_BUFFER_ERR] ({err_ov})")
                            trace.message = f"'{product.name or product.track_id}'을(를) 진열할 빈 진열대 슬롯이 없습니다."
                            return trace
                        subgoal = Subgoal(
                            goal_type="on_tier_slot",
                            track_id=product.track_id,
                            target=slot,
                            reason=f"뒤집기 완료된 '{product.name or product.track_id}'을(를) {slot}에 진열",
                        )
                    task_spec, sanitize_warnings = TaskSpec(intent="inbound", subgoals=[subgoal]), []
                elif explorer_ctx is not None:
                    task_spec, sanitize_warnings = self.formalizer.formalize(
                        parsed, world_state, snap["catalog"], self.domain, explorer_context=explorer_ctx
                    )
                else:
                    task_spec, sanitize_warnings = self.formalizer.formalize(
                        parsed, world_state, snap["catalog"], self.domain
                    )
            except Exception as exc:
                trace.message = f"TaskFormalizer 오류: {exc}"
                self._log(trace, f"[FORMALIZE_ERR] {exc}")
                trace.cycles.append(cycle_info)
                return trace

            if zone == "inbound" and not staged_flip and task_spec.subgoals:
                ordered_subgoals = self._prioritize_inbound_subgoals(trace, task_spec.subgoals, world_state)
                ordered_subgoals = self._prefer_outer_tier1_slots(ordered_subgoals, world_state)
                if self._maybe_nudge_wall_item(trace, ordered_subgoals, world_state, nudge_counts):
                    trace.cycles.append(cycle_info)
                    continue
                task_spec = TaskSpec(
                    intent=task_spec.intent,
                    subgoals=ordered_subgoals,
                    reasoning=task_spec.reasoning,
                    unfulfillable_reason=task_spec.unfulfillable_reason,
                )

            cycle_info["reasoning"] = task_spec.reasoning
            cycle_info["subgoals"] = [
                {
                    "goal_type": sg.goal_type,
                    "track_id": sg.track_id,
                    "target": sg.target,
                    "reason": sg.reason,
                }
                for sg in task_spec.subgoals
            ]
            cycle_info["unfulfillable_reason"] = task_spec.unfulfillable_reason
            cycle_info["sanitize_warnings"] = list(sanitize_warnings)

            self._log(
                trace,
                f"[STOREPLAN_SPEC] subgoals={len(task_spec.subgoals)} | {task_spec.reasoning or '-'}",
            )
            for warn in sanitize_warnings:
                self._log(trace, f"[SANITIZE_WARN] {warn}")

            last_unfulfillable = task_spec.unfulfillable_reason
            if parsed.intent == "order" and self.fsm.mode == "CUSTOMER":
                # 손님 모드 주문 중에는 진열대 폐기 대상 상품을 직접 버리지 않고 기록만 해둔 뒤,
                # 정상 재고만 전달하거나 품절/판매불가 안내를 제공한다(직원 모드 전환 시 폐기 필요 안내).
                defective_in_order = [
                    p for p in world_state.products
                    if p.status in ("Expired", "MarkerContaminated", "Unreadable", "Unjudgeable")
                    and (
                        self._matches_inspect_filter(p, parsed, trace)
                        or any(
                            sg.goal_type == "in_container" and sg.target == "disposal" and sg.track_id == p.track_id
                            for sg in task_spec.subgoals
                        )
                    )
                ]
                if defective_in_order:
                    self._record_pending_disposal_items(defective_in_order)
                non_disposal_sgs = [
                    sg for sg in task_spec.subgoals
                    if not (sg.goal_type == "in_container" and sg.target == "disposal")
                ]
                if len(non_disposal_sgs) != len(task_spec.subgoals):
                    self._log(
                        trace,
                        f"[CUSTOMER_NO_DISPOSAL] 손님 모드에서 폐기 서브골 "
                        f"{len(task_spec.subgoals) - len(non_disposal_sgs)}건 차단(직원 모드 전환 시 안내 예약)",
                    )
                    task_spec = task_spec.model_copy(update={"subgoals": non_disposal_sgs})
                    if not task_spec.subgoals and not last_unfulfillable:
                        last_unfulfillable = "판매 가능한 정상 재고가 없어 현재 판매 불가(품절) 상태입니다"

            if not task_spec.subgoals:
                if pending_flip_recovery and not flip_direct_rescan_done and zone in ("inbound", "inspect"):
                    flip_direct_rescan_done = True
                    staged_flip = True
                    self._log(
                        trace,
                        "[FLIP_ZONE_FINAL_CHECK] 입고상자 잔여 상품 없음 → 미회수 Flip Zone 상품 최종 재스캔",
                    )
                    trace.cycles.append(cycle_info)
                    continue
                trace.cycles.append(cycle_info)
                exceeded_loops = False
                break

            if parsed.intent == "order" and cycle_idx == 1 and not confirm_partial:
                checkout_goals = [
                    sg for sg in task_spec.subgoals
                    if sg.goal_type == "in_container" and sg.target == "checkout"
                ]
                has_discovery = any(
                    sg.goal_type in ("front_facing", "unblock_layer") for sg in task_spec.subgoals
                )
                # 매대에 미확인 뒷면(reorient_count < 1)이나 2층 적재(depth_layer >= 2) 상품이 남아 있으면
                # 정체를 먼저 확인해야 하므로 성급히 품절 확인질문을 띄우지 않는다.
                has_unverified_in_world = any(
                    p.location not in ("checkout", "disposal")
                    and ((p.is_backside and p.reorient_count < 1) or p.depth_layer >= 2)
                    for p in world_state.products
                )
                if (
                    0 < len(checkout_goals) < total_requested
                    and not has_unverified_in_world
                    and (bool(task_spec.unfulfillable_reason) or not has_discovery)
                ):
                    avail_names = [
                        p.name for sg in checkout_goals
                        if (p := world_state.get_product(sg.track_id)) is not None and p.name
                    ]
                    avail_summary = ", ".join(dict.fromkeys(avail_names)) or "준비 가능한 상품"
                    reason_note = task_spec.unfulfillable_reason or "일부 상품 재고 부족"
                    question = (
                        f"요청하신 상품 중 일부가 품절입니다 ({reason_note}). "
                        f"준비 가능한 '{avail_summary}' {len(checkout_goals)}개라도 먼저 받으시겠어요?"
                    )
                    trace.cycles.append(cycle_info)
                    if moved:
                        self._run_step(
                            trace,
                            RobotActionStep(action_type="home", reason="부분 품절 고객 확인 대기 홈 복귀"),
                        )
                    return self._finish_with_clarification(
                        trace,
                        question=question,
                        reason=reason_note,
                        candidates=avail_names,
                        raw_text=parsed.raw_text,
                        kind="partial_stock",
                        original_parsed=parsed,
                    )

            if zone == "inspect" and task_spec.subgoals:
                raw_cmd = ((parsed.raw_text if parsed else "") or getattr(trace, "input_text", "") or "").lower()
                disposal_only = (
                    any(kw in raw_cmd for kw in ("폐기", "버려", "치워", "유통기한", "오염"))
                    and not any(kw in raw_cmd for kw in ("뒤집", "반전", "정면", "앞면"))
                )
                filtered_sgs = [
                    sg for sg in task_spec.subgoals
                    if sg.goal_type == "buffer_empty"
                    or not sg.track_id
                    or (
                        (p_sg := world_state.get_product(sg.track_id)) is not None
                        and p_sg.location not in ("unknown", "inbound_box")
                        and not (disposal_only and sg.goal_type == "front_facing")
                        and self._matches_inspect_filter(p_sg, parsed, trace)
                    )
                ]
                def _inspect_sg_key(item: tuple[int, Subgoal]) -> tuple[int, float, int]:
                    orig_idx, sg = item
                    prod = world_state.get_product(sg.track_id) if sg.track_id else None
                    if prod is None:
                        return (9, 0.0, orig_idx)
                    rank, y_val = self._inspect_tier_rank(prod)
                    return (rank, y_val, orig_idx)

                ordered_sgs = [sg for _, sg in sorted(enumerate(filtered_sgs), key=_inspect_sg_key)]
                task_spec = task_spec.model_copy(update={"subgoals": ordered_sgs})
                if not task_spec.subgoals:
                    exceeded_loops = False
                    break

            plan = self.planner.plan(world_state, task_spec, self.domain)
            cycle_info["planned_actions"] = [
                {
                    "action_type": s.action_type,
                    "track_id": s.track_id,
                    "dest_id": s.dest_id,
                    "purpose": s.purpose,
                    "needs_rescan": s.needs_rescan,
                    "reason": s.reason,
                }
                for s in plan.symbolic_actions
            ]
            cycle_info["needs_rescan"] = plan.needs_rescan
            cycle_info["safety_stop_reason"] = plan.stop_reason if plan.safety_stop else ""
            trace.cycles.append(cycle_info)

            self._log(
                trace,
                f"[STOREPLAN_BFS] steps={len(plan.actions)}, rescan={plan.needs_rescan}, "
                f"solved={plan.solved_subgoals}/{plan.total_subgoals} ({plan.search_ms:.2f}ms)",
            )
            if plan.safety_stop:
                trace.safety_stop = True
                trace.message = plan.stop_reason
                self._log(trace, f"[SAFETY_STOP] {plan.stop_reason}")
                return trace

            if not plan.actions:
                exceeded_loops = False
                break

            cur_state = world_state
            rescan_for_retry = False
            staged_flip_placed = False
            for step, sym_act in zip(plan.actions, plan.symbolic_actions):
                step_ok, step_err = self._run_step(trace, step)
                moved = True
                if not step_ok:
                    if (
                        step_err == "WALL_COLLISION_RISK"
                        and sym_act.action_type == "pick_place"
                        and sym_act.track_id
                    ):
                        blocked_prod = cur_state.get_product(sym_act.track_id)
                        if (
                            blocked_prod is not None
                            and blocked_prod.location == "inbound_box"
                            and blocked_prod.pose_valid
                            and blocked_prod.execution_category != "postick"
                            and not self._has_tilted_approach(getattr(blocked_prod, "approach_vec", ()))
                        ):
                            bounds = self.domain.zone_bounds.get("inbound_box", {})
                            xr = bounds.get("x_range", [36.1, 425.7])
                            yr = bounds.get("y_range", [-631.4, -341.3])
                            bx_p, by_p, bz_p, brz_p = blocked_prod.pose
                            nkey = (str(blocked_prod.yolo_class), int(round(bx_p / 40.0)), int(round(by_p / 40.0)))
                            if nudge_counts.get(nkey, 0) < 1 and len(xr) >= 2 and len(yr) >= 2:
                                nudge_counts[nkey] = 1
                                cx_b = (float(xr[0]) + float(xr[1])) / 2.0
                                cy_b = (float(yr[0]) + float(yr[1])) / 2.0
                                vx_b, vy_b = cx_b - bx_p, cy_b - by_p
                                norm_b = hypot(vx_b, vy_b)
                                if norm_b >= 10.0:
                                    pull_b = min(60.0, norm_b)
                                    dx_b = max(float(xr[0]) + 85.0, min(float(xr[1]) - 85.0, bx_p + pull_b * vx_b / norm_b))
                                    dy_b = max(float(yr[0]) + 85.0, min(float(yr[1]) - 85.0, by_p + pull_b * vy_b / norm_b))
                                    nudge_ok, _ = self._run_step(trace, RobotActionStep(
                                        action_type="nudge_from_wall",
                                        track_id=blocked_prod.track_id,
                                        product_category=blocked_prod.execution_category,
                                        target_pose=[bx_p, by_p, bz_p, brz_p],
                                        dest_pose=[dx_b, dy_b, bz_p, brz_p],
                                        reason=f"{blocked_prod.name or blocked_prod.track_id} 장애물 간섭 감지 → 상자 중앙으로 끌어온 뒤 재파지",
                                    ))
                                    if nudge_ok:
                                        rescan_for_retry = True
                                        break
                    if self._can_retry_grasp_fail(trace, step, step_err, grasp_retry_counts):
                        rescan_for_retry = True
                        break
                    if buffer_stack:
                        warn = f"버퍼 슬롯에 미복원 상품 {len(buffer_stack)}개가 남아 있습니다."
                        self._log(trace, f"[BUFFER_REMAINING] {warn}")
                        trace.message = f"{step_err} ({warn})"
                    else:
                        trace.message = step_err
                    return trace

                # 실제 실행 성공 후에만 상태·카운트·폐기 이력 갱신
                if sym_act.action_type == "pick_place" and sym_act.dest_id == "disposal":
                    prod = cur_state.get_product(sym_act.track_id)
                    reason = (
                        (prod.disposal_reason if prod and prod.disposal_reason else "")
                        or (prod.status if prod else "")
                        or "Unjudgeable"
                    )
                    self.kg.record_disposal(sym_act.track_id, reason)
                elif sym_act.action_type == "pick_place" and sym_act.dest_id == "checkout":
                    checkout_fulfilled += 1
                elif sym_act.action_type == "reorient":
                    if staged_flip:
                        staged_flip_attempts += 1
                        staged_flip_recenter_count = 0
                    reorient_counts[sym_act.track_id] = reorient_counts.get(sym_act.track_id, 0) + 1
                    if step.product_category == "drink_standing":
                        skip_next_scan_pose = True

                prod = cur_state.get_product(sym_act.track_id)
                prev_state = cur_state
                cur_state = self.domain.apply(cur_state, sym_act)
                moved_prod = cur_state.get_product(sym_act.track_id)
                if sym_act.action_type in ("pick_place", "move_to_buffer", "restore_from_buffer"):
                    self.kg.apply_robot_move(
                        sym_act.track_id,
                        sym_act.dest_id,
                        moved_prod.pose if moved_prod is not None else None,
                    )
                buffer_stack = list(cur_state.buffer_stack)

                shelf_check_status: str | None = None
                if (
                    sym_act.action_type == "pick_place" and sym_act.dest_id.startswith("tier_1")
                    and prod and self._is_postick(prod.yolo_class, prod.name)
                ):
                    shelf_check_status = self._align_tier_1_postick(
                        trace, step, dest_id=sym_act.dest_id, other_occupied_slots=prev_state.occupied_slots,
                    )
                elif (
                    sym_act.action_type == "pick_place" and sym_act.dest_id.startswith("tier_2")
                    and prod and prod.is_drink
                ):
                    shelf_check_status = self._align_tier_2_drink(
                        trace, step, dest_id=sym_act.dest_id, other_occupied_slots=prev_state.occupied_slots,
                    )
                elif (
                    sym_act.action_type == "pick_place" and sym_act.dest_id.startswith("tier_3")
                    and prod and self._is_pepero(prod.yolo_class, prod.name)
                ):
                    # 3단 빼빼로는 좁은 선반 위 추가 재파지(align_pepero)는 하지 않되,
                    # 이송 중 낙하 시 거짓 진열 처리를 막기 위해 안착 존재 여부 스캔만 수행한다.
                    shelf_check_status = self._verify_tier_3_pepero_presence(
                        trace, step, dest_id=sym_act.dest_id, other_occupied_slots=prev_state.occupied_slots,
                    )

                if shelf_check_status == "ERROR":
                    return trace
                if shelf_check_status == "MISSING":
                    if hasattr(self.kg, "rollback_placed_slot"):
                        self.kg.rollback_placed_slot(sym_act.dest_id)
                    cur_state = prev_state
                    buffer_stack = list(cur_state.buffer_stack)
                    retries = tier_missing_retries.get(sym_act.dest_id, 0) + 1
                    tier_missing_retries[sym_act.dest_id] = retries
                    if retries <= 2:
                        rescan_for_retry = True
                        break
                    self._log(
                        trace,
                        f"[SHELF_VERIFY_GIVEUP] {sym_act.dest_id} 연속 미검출({retries}회) → 재시도 생략",
                    )
                if zone in ("inbound", "inspect") and sym_act.action_type == "pick_place" and prod:
                    if sym_act.dest_id == "flip_zone":
                        staged_flip_expected_key = prod.robot_product_key or None
                        staged_flip_expected_name = prod.name or None
                    if sym_act.dest_id == "flip_zone" and sym_act.needs_rescan:
                        staged_flip = True
                        staged_flip_attempts = 0
                        staged_flip_recenter_count = 0
                        staged_flip_post_pullout = False
                        staged_standing_tip_attempts = 0
                        for rk in [
                            k for k in list(reorient_counts.keys())
                            if k == "det_0" or k.startswith(("flip_zone_", "staged_flip"))
                        ]:
                            reorient_counts.pop(rk, None)
                        staged_slot = next((
                            sg.target for sg in task_spec.subgoals
                            if sg.track_id == prod.track_id and sg.goal_type == "on_tier_slot"
                        ), None) or (prod.location if prod.location.startswith("tier_") else None)
                        resume_inbound = prod.depth_layer == 2 or any(
                            p.location == "inbound_box" and p.track_id != prod.track_id
                            for p in cur_state.products
                        )
                    elif staged_flip and prod.location == "flip_zone":
                        staged_flip = False
                        staged_flip_expected_key = staged_flip_expected_name = None
                        staged_flip_placed = True
                    if (
                        shelf_check_status != "MISSING"
                        and (
                            sym_act.dest_id.startswith(("tier_", "buffer_"))
                            or sym_act.dest_id in ("disposal", "checkout")
                        )
                    ):
                        pending_flip_recovery = False
                        flip_direct_rescan_done = False

            if (
                rescan_for_retry
                or plan.needs_rescan
                or (staged_flip_placed and resume_inbound)
                or (
                    zone == "inbound"
                    and not staged_flip
                    and not parsed.items
                    and any(p.location == "inbound_box" for p in cur_state.products)
                    and any(
                        a.action_type == "pick_place" and a.dest_id.startswith("tier_")
                        for a in plan.symbolic_actions
                    )
                )
            ):
                continue

            exceeded_loops = False
            break

        if exceeded_loops:
            trace.message = "최대 재스캔 횟수를 초과했습니다."
            return trace

        if moved and return_home:
            self._run_step(
                trace,
                RobotActionStep(action_type="home", reason=f"{parsed.intent} 처리 완료 홈 복귀"),
            )

        if parsed.intent == "order":
            if checkout_fulfilled >= total_requested and total_requested > 0:
                trace.success = True
                item_names = list(dict.fromkeys(i.name for i in parsed.items if i.name))
                item_str = f"주문하신 {', '.join(item_names)}" if item_names else "주문하신 상품"
                trace.message = f"{item_str} 준비가 완료되었습니다. 구매 쇼핑백에서 상품을 수령해 주세요."
            elif checkout_fulfilled > 0 and confirm_partial:
                trace.success = True
                trace.message = f"요청하신 상품 중 준비 가능한 {checkout_fulfilled}개를 쇼핑백에 담아 드렸습니다. 감사합니다."
            elif checkout_fulfilled > 0:
                trace.success = False
                trace.message = self._format_stock_notice(
                    parsed,
                    fulfilled=checkout_fulfilled,
                    total=total_requested,
                    detail=last_unfulfillable,
                )
            else:
                trace.success = False
                trace.message = self._format_stock_notice(
                    parsed,
                    fulfilled=0,
                    total=total_requested,
                    detail=last_unfulfillable,
                )
            return trace

        if last_unfulfillable and len(trace.executed_actions) <= 2:
            trace.success = False
            trace.message = last_unfulfillable
            return trace

        if pending_flip_recovery:
            trace.success = False
            trace.message = (
                "Flip Zone으로 옮긴 상품이 재스캔에서 인식되지 않아 진열을 완료하지 못했습니다. "
                "작업대 위 상품 상태를 확인해 주세요."
            )
            self._log(trace, f"[INCOMPLETE_FLIP_DROP] {trace.message}")
            return trace

        trace.success = True
        if parsed.intent in ("inspect", "dispose"):
            self._pending_disposal_alerts.clear()
            self._disposal_notice_announced = False
        if parsed.intent == "inbound":
            trace.message = self._summarize_completion(
                "입고 3단 진열대 정리를 완료했습니다.", trace.executed_actions
            )
        else:
            work_actions = [
                a for a in trace.executed_actions
                if a.action_type not in (
                    "scan_pose", "scan_inbound_pose", "scan_flip_pose", "scan_front_pose",
                    "home", "closeup_inspect",
                )
            ]
            if not work_actions:
                trace.message = "매대 검수를 완료했습니다. (폐기·뒤집기 대상 없음)"
            else:
                trace.message = self._summarize_completion(
                    "매대 검수 및 폐기 처리를 완료했습니다.", trace.executed_actions
                )
        return trace

    @staticmethod
    def _summarize_completion(prefix: str, actions: list[RobotActionStep]) -> str:
        """실행된 핵심 로봇 행동들의 reason을 요약해 완료 상황 설명 대사를 생성한다."""
        details = [
            a.reason.strip()
            for a in actions
            if a.action_type not in (
                "scan_pose", "scan_inbound_pose", "scan_flip_pose", "scan_front_pose",
                "home", "closeup_inspect",
            ) and a.reason.strip()
        ]
        if not details:
            return prefix
        return f"{prefix} ({', '.join(details)})"

    def build_ui_snapshot(self) -> dict[str, Any]:
        """관제 UI(`/store/ui_snapshot`)에 발행할 5개 표준 키 JSON 딕셔너리를 생성한다."""
        kg_json = self.kg.to_networkx_json()
        inventory = self.kg.get_inventory_snapshot()
        return {
            "mode": self.fsm.mode,
            "inventory": inventory,
            "disposal_history": kg_json.get("disposal_history", []),
            "kg_graph": {
                "nodes": kg_json.get("nodes", []),
                "links": kg_json.get("links", []),
                "stats": kg_json.get("stats", {}),
            },
            "agent_log": list(self._agent_logs[-20:]),
        }
