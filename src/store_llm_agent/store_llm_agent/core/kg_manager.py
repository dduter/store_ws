"""RDFLib + OWL 2 RL 추론기 기반 매장 지식 그래프 관리, SPARQL 관계 질의 및 NetworkX JSON 변환."""

from __future__ import annotations

from difflib import SequenceMatcher
import json
import math
from pathlib import Path
import re
import time
from typing import Any

import networkx as nx
import owlrl
from rdflib import Graph, Literal, Namespace, RDF, RDFS, URIRef
from rdflib.namespace import XSD
import yaml

STORE = Namespace("http://store.cobot.org/ontology#")

_ONTOLOGY_CLASSES = {
    "Snack": STORE.Snack,
    "BoxSnack": STORE.BoxSnack,
    "BagSnack": STORE.BagSnack,
    "Candy": STORE.Candy,
    "Beverage": STORE.Beverage,
    "Tobacco": STORE.Tobacco,
}

# 비전이 product_name에 담아 보내는 음료 자세 키 = 로봇 grasp_planner categories 키 (in_place_yaw_90 / long_axis_roll_90)
POSTURE_ROBOT_KEYS = frozenset({"drink_standing", "drink_lying"})
# 뒷면 품목을 특정하지 못했을 때 로봇 안전 폴백(3.0N / 84mm)으로 연결되는 키
BACKSIDE_FALLBACK_KEY = "product_back"

_CHOSEONG = "ㄱㄲㄴㄷㄸㄹㅁㅂㅃㅅㅆㅇㅈㅉㅊㅋㅌㅍㅎ"
_JUNGSEONG = "ㅏㅐㅑㅒㅓㅔㅕㅖㅗㅘㅙㅚㅛㅜㅝㅞㅟㅠㅡㅢㅣ"
_JONGSEONG = (
    "", "ㄱ", "ㄲ", "ㄳ", "ㄴ", "ㄵ", "ㄶ", "ㄷ", "ㄹ", "ㄺ", "ㄻ", "ㄼ",
    "ㄽ", "ㄾ", "ㄿ", "ㅀ", "ㅁ", "ㅂ", "ㅄ", "ㅅ", "ㅆ", "ㅇ", "ㅈ", "ㅊ",
    "ㅋ", "ㅌ", "ㅍ", "ㅎ",
)
_FILLER_TOKENS = frozenset({
    "하나", "한개", "두개", "세개", "상품", "물건", "재고", "매장",
    "주세요", "있어요", "있어", "남았어", "팔아요", "빼고", "말고", "제외", "아무거나",
})
_PLACEHOLDER_PROP_VALUES = frozenset({
    "", "기타", "해당없음", "없음", "무맛", "미정", "tbd", "unknown", "none",
})
_CLASS_KEYWORD_MAP = {
    "과자": "Snack",
    "스낵": "Snack",
    "봉지": "BagSnack",
    "봉지과자": "BagSnack",
    "박스": "BoxSnack",
    "상자": "BoxSnack",
    "박스과자": "BoxSnack",
    "상자과자": "BoxSnack",
    "종이상자": "BoxSnack",
    "캔디": "Candy",
    "사탕": "Candy",
    "병": "Beverage",
    "병음료": "Beverage",
    "음료": "Beverage",
    "음료수": "Beverage",
    "마실것": "Beverage",
    "담배": "Tobacco",
}

_SLOT_SYNONYM_MAP: dict[str, dict[str, str]] = {
    "name": {
        "빼빼로": "아몬드 빼빼로",
        "아몬드빼빼로": "아몬드 빼빼로",
        "토마토 주스": "토마토주스",
        "토마토": "토마토주스",
        "주스": "토마토주스",
        "병음료": "토마토주스",
        "음료": "토마토주스",
        "음료수": "토마토주스",
        "물": "토마토주스",
        "bottle": "토마토주스",
    },
    "color": {
        "파란": "파랑",
        "파란색": "파랑",
        "파랑색": "파랑",
        "초록색": "초록",
        "녹색": "초록",
        "빨간": "빨강",
        "빨간색": "빨강",
        "빨강색": "빨강",
        "하얀": "하양",
        "하얀색": "하양",
        "흰색": "하양",
    },
    "taste": {
        "짭짤": "짠맛",
        "짭짤한": "짠맛",
        "짭짤한맛": "짠맛",
        "짠": "짠맛",
        "달달": "단맛",
        "달달한": "단맛",
        "달달한맛": "단맛",
        "달콤": "단맛",
        "달콤한": "단맛",
        "달콤한맛": "단맛",
        "단": "단맛",
    },
    "category": {
        "봉지": "봉지과자",
        "박스": "종이상자",
        "상자": "종이상자",
        "박스과자": "종이상자",
        "상자과자": "종이상자",
        "병": "병음료",
        "음료": "병음료",
        "음료수": "병음료",
    },
}
_OWL_USER_CLASSES = (
    "DisposalCandidate",
    "NeedsReorientProduct",
    "RemoteRestrictedProduct",
    "Snack",
    "BagSnack",
    "BoxSnack",
    "Candy",
    "Beverage",
    "Tobacco",
)


def _to_jamo(text: str) -> str:
    """한글 음절을 자모 단위로 분해해 발음 유사도 비교에 사용한다."""
    out: list[str] = []
    for ch in text.lower():
        code = ord(ch)
        if 0xAC00 <= code <= 0xD7A3:
            offset = code - 0xAC00
            cho = offset // (21 * 28)
            jung = (offset % (21 * 28)) // 28
            jong = offset % 28
            out.append(_CHOSEONG[cho])
            out.append(_JUNGSEONG[jung])
            if jong:
                out.append(_JONGSEONG[jong])
        elif ch.isalnum():
            out.append(ch)
    return "".join(out)


def _ontology_similarity(query_token: str, prop_value: str) -> float:
    """질의 토큰과 온톨로지 속성 문자열 간의 포함·자모 유사도를 계산한다."""
    q = query_token.strip().lower()
    p = prop_value.strip().lower()
    if not q or not p or p in _PLACEHOLDER_PROP_VALUES:
        return 0.0
    if q in p or p in q:
        return 1.0
    if len(q) < 2:
        return 0.0
    sub_parts = [part for part in re.split(r"[(),/\s]+", p) if len(part) >= 2]
    q_jamo = _to_jamo(q)
    # 조사·어미가 붙은 한국어 어절(예: '눈심껏' -> '눈심')도 비교할 수 있도록 앞부분 어근 후보 생성
    q_prefixes = [q[:k] for k in range(2, len(q))] if len(q) >= 3 else []
    best = 0.0
    for target in [p, *sub_parts]:
        if q in target or target in q:
            return 0.95
        t_jamo = _to_jamo(target)
        # 짧은 1~2음절 오탐을 막기 위해 퍼지 자모 매칭은 자모 길이 5 이상부터 허용
        if len(q_jamo) >= 5 and len(t_jamo) >= 5:
            best = max(best, SequenceMatcher(None, q_jamo, t_jamo).ratio())
        for pref in q_prefixes:
            pref_jamo = _to_jamo(pref)
            if len(pref_jamo) >= 5 and len(t_jamo) >= 5:
                pref_ratio = SequenceMatcher(None, pref_jamo, t_jamo).ratio()
                if pref_ratio >= 0.66:
                    best = max(best, 0.75)
    return best


def _extract_concept_tokens(raw: str) -> list[str]:
    """'짭짤한맛(양파, 감자)' 같은 복합 속성 문자열에서 온톨로지 개념 토큰을 분리한다."""
    tokens: list[str] = []
    for part in re.split(r"[(),/\s·]+", raw or ""):
        cleaned = part.strip()
        if cleaned and cleaned.lower() not in _PLACEHOLDER_PROP_VALUES and cleaned not in tokens:
            tokens.append(cleaned)
    return tokens


def _safe_uri_id(prefix: str, value: str) -> URIRef:
    slug = re.sub(r"[^0-9A-Za-z가-힣_]+", "_", value.strip())
    return STORE[f"{prefix}_{slug}"]


def _escape_sparql_str(value: str) -> str:
    """SPARQL 문자열 리터럴 내부의 특수문자를 이스케이프한다."""
    return (
        str(value)
        .replace("\\", "\\\\")
        .replace('"', '\\"')
        .replace("\n", " ")
        .replace("\r", " ")
    )


def _get_field(obj: Any, key: str, default: Any = None) -> Any:
    """dict 또는 ROS 메시지 객체에서 필드 값을 안전하게 추출한다."""
    if isinstance(obj, dict):
        return obj.get(key, default)
    return getattr(obj, key, default)


def _normalize_slot_value(slot_key: str, raw_val: str) -> str:
    cleaned = str(raw_val).strip()
    low = cleaned.lower()
    table = _SLOT_SYNONYM_MAP.get(slot_key)
    if table and low in table:
        return table[low]
    return cleaned


def _normalize_exclude_term(raw_exc: str) -> str:
    cleaned = str(raw_exc).strip()
    low = cleaned.lower()
    for table in _SLOT_SYNONYM_MAP.values():
        if low in table:
            return table[low]
    return cleaned


def _build_slot_filters(slots: dict[str, Any]) -> str:
    """슬롯 딕셔너리를 SPARQL FILTER 절로 변환한다."""
    filters: list[str] = []
    field_var_map = {
        "name": "?name",
        "brand": "?brand",
        "color": "?color",
        "taste": "?taste",
        "category": "?category",
    }
    for slot_key, var_name in field_var_map.items():
        val = slots.get(slot_key)
        if val:
            norm_val = _normalize_slot_value(slot_key, str(val))
            # 상위 카테고리 "과자"/"스낵"은 봉지과자·종이상자 등 Snack 계열 전체 매칭
            if slot_key == "category" and norm_val in ("과자", "스낵"):
                filters.append(
                    'FILTER(CONTAINS(LCASE(STR(?category)), "과자") '
                    '|| CONTAINS(LCASE(STR(?category)), "상자") '
                    '|| CONTAINS(LCASE(STR(?category)), "캔디"))'
                )
            else:
                escaped = _escape_sparql_str(norm_val).lower()
                filters.append(f'FILTER(CONTAINS(LCASE(STR({var_name})), "{escaped}"))')

    excludes = slots.get("exclude") or []
    for exc in excludes:
        if not exc:
            continue
        norm_exc = _normalize_exclude_term(str(exc))
        escaped = _escape_sparql_str(norm_exc).lower()
        concat_expr = (
            'CONCAT(LCASE(STR(?name)), " ", LCASE(STR(?brand)), " ", '
            'LCASE(STR(?color)), " ", LCASE(STR(?taste)), " ", LCASE(STR(?category)))'
        )
        filters.append(f'FILTER(!CONTAINS({concat_expr}, "{escaped}"))')

    if not slots.get("include_remote_auth", False):
        filters.append("FILTER(?remoteAuth = false)")

    return "\n        ".join(filters)


class KGManager:
    """RDFLib + OWL 2 RL 추론기 기반 온톨로지 그래프와 SPARQL 관계 질의를 관리한다."""

    def __init__(self, enable_owlrl: bool = True) -> None:
        self.enable_owlrl = enable_owlrl
        self.graph: Graph = Graph()
        self.graph.bind("store", STORE)
        self._static_asserted: Graph = Graph()
        self._static_asserted.bind("store", STORE)
        self._catalog_by_yolo: dict[str, URIRef] = {}
        self._catalog_by_name: dict[str, URIRef] = {}
        self._catalog_robot_key: dict[URIRef, str] = {}
        self._last_known_product_by_track: dict[str, tuple[str, str]] = {}
        self._posture_by_track: dict[str, str] = {}
        self._observed_memory: dict[str, dict[str, Any]] = {}
        self._observed_containers: list[Any] = []
        self._display_observed: bool = False
        self._disposal_history: list[dict[str, str]] = []
        self._display_tiers: dict[str, list[list[float]]] = {}
        self._buffer_slots: list[list[float]] = []
        self._zone_bounds: dict[str, dict[str, list[float]]] = {}
        self._flip_zone: list[float] | None = None
        self.last_reasoning_ms: float = 0.0

    def _clone_graph(self, src: Graph) -> Graph:
        dst = Graph()
        dst.bind("store", STORE)
        for triple in src:
            dst.add(triple)
        return dst

    def _run_owlrl(self, target: Graph) -> float:
        if not self.enable_owlrl:
            return 0.0
        t0 = time.perf_counter()
        owlrl.DeductiveClosure(owlrl.OWLRL_Semantics).expand(target)
        elapsed = (time.perf_counter() - t0) * 1000.0
        self.last_reasoning_ms = elapsed
        return elapsed

    def _add_attribute_concepts(
        self,
        graph: Graph,
        prod_uri: URIRef,
        prop: URIRef,
        cls: URIRef,
        prefix: str,
        raw_value: str,
    ) -> None:
        for token in _extract_concept_tokens(raw_value):
            concept_uri = _safe_uri_id(prefix, token)
            graph.add((concept_uri, RDF.type, cls))
            graph.add((concept_uri, STORE.hasLabel, Literal(token, datatype=XSD.string)))
            graph.add((prod_uri, prop, concept_uri))

    def load_initial_graph(
        self,
        ttl_path: str | Path,
        catalog_yaml: str | Path | None = None,
        zones_yaml: str | Path | None = None,
    ) -> None:
        """온톨로지 스키마(.ttl), 정적 카탈로그(.yaml), 구역 토폴로지(.yaml)를 로드하고 OWL 2 RL 추론을 초기화한다."""
        self._static_asserted = Graph()
        self._static_asserted.bind("store", STORE)
        self._static_asserted.parse(str(ttl_path), format="turtle")
        self._catalog_by_yolo.clear()
        self._catalog_by_name.clear()
        self._catalog_robot_key.clear()
        self._last_known_product_by_track.clear()
        self._posture_by_track.clear()
        self._observed_memory.clear()
        self._observed_containers.clear()
        self._disposal_history.clear()
        self._display_tiers.clear()
        self._buffer_slots.clear()
        self._zone_bounds.clear()

        if catalog_yaml is not None:
            with open(catalog_yaml, "r", encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}

            raw_products = data.get("products", {})
            categories_cfg = data.get("categories", {})

            items: list[dict[str, Any]] = []
            if isinstance(raw_products, dict):
                for yolo_key, cfg in raw_products.items():
                    if not isinstance(cfg, dict):
                        continue
                    entry = dict(cfg)
                    entry.setdefault("id", yolo_key)
                    entry.setdefault("yolo_class", yolo_key)
                    items.append(entry)
            elif isinstance(raw_products, list):
                items = [entry for entry in raw_products if isinstance(entry, dict)]

            for item in items:
                item_id = str(item["id"])
                uri = STORE[f"cat_{item_id}"]
                self._static_asserted.add((uri, RDF.type, STORE.CatalogProduct))

                ont_cls = _ONTOLOGY_CLASSES.get(item.get("ontology_class", ""))
                if ont_cls is not None:
                    self._static_asserted.add((uri, RDF.type, ont_cls))

                name = str(item.get("name", item_id))
                yolo_cls = str(item.get("yolo_class", item_id))
                robot_cat = str(item.get("robot_category") or item.get("category") or "snack_bag")
                cat_meta = categories_cfg.get(robot_cat, {})
                display_cat = str(
                    item.get("display_category")
                    or cat_meta.get("display_name")
                    or item.get("category", "")
                )
                grasp_w = float(item.get("grasp_width_mm", cat_meta.get("grasp_width_mm", 0.0)))
                size_mm = float(item.get("size_mm", 0.0))
                sweetness_rank = int(item.get("sweetness_rank", 0))
                brand_str = str(item.get("brand", ""))
                color_str = str(item.get("color", ""))
                taste_str = str(item.get("taste", ""))

                self._static_asserted.add((uri, STORE.hasName, Literal(name, datatype=XSD.string)))
                self._static_asserted.add((uri, STORE.hasYoloClass, Literal(yolo_cls, datatype=XSD.string)))
                self._static_asserted.add((uri, STORE.hasBrand, Literal(brand_str, datatype=XSD.string)))
                self._static_asserted.add((uri, STORE.hasColor, Literal(color_str, datatype=XSD.string)))
                self._static_asserted.add((uri, STORE.hasTaste, Literal(taste_str, datatype=XSD.string)))
                self._static_asserted.add((uri, STORE.hasCategory, Literal(display_cat, datatype=XSD.string)))
                self._static_asserted.add((uri, STORE.hasRobotCategory, Literal(robot_cat, datatype=XSD.string)))
                self._static_asserted.add((uri, STORE.hasSizeMm, Literal(size_mm, datatype=XSD.float)))
                self._static_asserted.add((uri, STORE.hasSweetnessRank, Literal(sweetness_rank, datatype=XSD.integer)))
                self._static_asserted.add((uri, STORE.hasGraspWidthMm, Literal(grasp_w, datatype=XSD.float)))
                self._static_asserted.add((
                    uri,
                    STORE.requiresRemoteAuth,
                    Literal(bool(item.get("requires_remote_auth", False)), datatype=XSD.boolean),
                ))

                self._add_attribute_concepts(
                    self._static_asserted, uri, STORE.ofBrand, STORE.Brand, "brand", brand_str
                )
                self._add_attribute_concepts(
                    self._static_asserted, uri, STORE.ofColor, STORE.Color, "color", color_str
                )
                self._add_attribute_concepts(
                    self._static_asserted, uri, STORE.ofTaste, STORE.Taste, "taste", taste_str
                )

                self._catalog_robot_key[uri] = item_id
                self._catalog_by_yolo[yolo_cls.lower()] = uri
                self._catalog_by_yolo.setdefault(item_id.lower(), uri)
                self._catalog_by_name[name.lower()] = uri
                self._catalog_by_name.setdefault(item_id.lower(), uri)
                for alias in item.get("aliases") or []:
                    alias_clean = str(alias).strip().lower()
                    if alias_clean:
                        self._catalog_by_yolo.setdefault(alias_clean, uri)
                        self._catalog_by_name.setdefault(alias_clean, uri)

        if zones_yaml is not None:
            self.register_topology(zones_yaml=zones_yaml)
        else:
            self.graph = self._clone_graph(self._static_asserted)
            self._run_owlrl(self.graph)

    def register_topology(
        self,
        display_tiers: dict[str, list[list[float]]] | None = None,
        buffer_slots: list[list[float]] | None = None,
        zone_bounds: dict[str, dict[str, list[float]]] | None = None,
        zones_yaml: str | Path | None = None,
    ) -> None:
        """매장 구역(진열대 단·슬롯, 버퍼 슬롯, 입고/진열 경계)을 온톨로지 공간 계층에 등록한다."""
        if zones_yaml is not None:
            path = Path(zones_yaml)
            if path.exists():
                with open(path, "r", encoding="utf-8") as f:
                    data = yaml.safe_load(f) or {}
                zones = data.get("zones") or {}
                raw_tiers = zones.get("display_tiers") or {}
                if isinstance(raw_tiers, dict) and display_tiers is None:
                    display_tiers = {
                        str(k): [[float(v) for v in p] for p in slots]
                        for k, slots in raw_tiers.items()
                        if isinstance(slots, list)
                    }
                raw_buf = zones.get("buffer_slots") or []
                if isinstance(raw_buf, list) and buffer_slots is None:
                    buffer_slots = [[float(v) for v in p] for p in raw_buf]
                raw_fz = zones.get("flip_zone")
                if isinstance(raw_fz, list) and len(raw_fz) >= 3:
                    self._flip_zone = [float(v) for v in raw_fz[:4]]
                if zone_bounds is None:
                    zone_bounds = {}
                    for zn in ("display_area", "inbound_box"):
                        raw_z = zones.get(zn)
                        if isinstance(raw_z, dict) and "x_range" in raw_z and "y_range" in raw_z:
                            zone_bounds[zn] = {
                                "x_range": [float(v) for v in raw_z["x_range"][:2]],
                                "y_range": [float(v) for v in raw_z["y_range"][:2]],
                            }

        self._display_tiers = dict(display_tiers or {})
        self._buffer_slots = [list(p) for p in (buffer_slots or [])]
        self._zone_bounds = dict(zone_bounds or {})

        # 공간 계층(ShelfSlot -> ShelfTier -> DisplayArea, BufferSlot -> BufferZone, InboundBoxZone)
        self._static_asserted.add((STORE.zone_display_area, RDF.type, STORE.DisplayArea))
        self._static_asserted.add((STORE.zone_display_area, STORE.hasLabel, Literal("display_area", datatype=XSD.string)))
        self._static_asserted.add((STORE.zone_inbound_box, RDF.type, STORE.InboundBoxZone))
        self._static_asserted.add((STORE.zone_inbound_box, STORE.hasLabel, Literal("inbound_box", datatype=XSD.string)))
        self._static_asserted.add((STORE.zone_buffer, RDF.type, STORE.BufferZone))
        self._static_asserted.add((STORE.zone_buffer, STORE.hasLabel, Literal("buffer", datatype=XSD.string)))

        for tier_name, slots in sorted(self._display_tiers.items()):
            tier_uri = STORE[tier_name]
            self._static_asserted.add((tier_uri, RDF.type, STORE.ShelfTier))
            self._static_asserted.add((tier_uri, STORE.locatedIn, STORE.zone_display_area))
            self._static_asserted.add((tier_uri, STORE.hasLabel, Literal(tier_name, datatype=XSD.string)))
            m = re.search(r"(\d+)$", tier_name)
            if m:
                self._static_asserted.add((tier_uri, STORE.hasTierLevel, Literal(int(m.group(1)), datatype=XSD.integer)))
            for idx, pose in enumerate(slots):
                slot_id = f"{tier_name}_{idx}"
                slot_uri = STORE[f"slot_{slot_id}"]
                self._static_asserted.add((slot_uri, RDF.type, STORE.ShelfSlot))
                self._static_asserted.add((slot_uri, STORE.belongsToTier, tier_uri))
                self._static_asserted.add((slot_uri, STORE.hasLabel, Literal(slot_id, datatype=XSD.string)))
                self._static_asserted.add((slot_uri, STORE.hasPose3D, Literal(json.dumps(pose), datatype=XSD.string)))

        for idx, pose in enumerate(self._buffer_slots):
            buf_id = f"buffer_{idx}"
            buf_uri = STORE[f"slot_{buf_id}"]
            self._static_asserted.add((buf_uri, RDF.type, STORE.BufferSlot))
            self._static_asserted.add((buf_uri, STORE.locatedIn, STORE.zone_buffer))
            self._static_asserted.add((buf_uri, STORE.hasLabel, Literal(buf_id, datatype=XSD.string)))
            self._static_asserted.add((buf_uri, STORE.hasPose3D, Literal(json.dumps(pose), datatype=XSD.string)))

        self.graph = self._clone_graph(self._static_asserted)
        self._run_owlrl(self.graph)

    def get_robot_category(self, yolo_class: str = "", product_name: str = "", default: str = "snack_bag") -> str:
        """yolo_class 또는 상품명으로부터 로봇 제어용 영문 대분류 카테고리(paper_box 등)를 조회한다."""
        uri = (
            self._catalog_by_yolo.get((yolo_class or "").lower())
            or self._catalog_by_name.get((product_name or "").lower())
        )
        if uri is not None:
            val = self.graph.value(uri, STORE.hasRobotCategory)
            if val is not None:
                return str(val)
        return default

    def graph_catalog_name(self, cat_uri: URIRef) -> str:
        """카탈로그 정적 그래프에서 상품 정식 한글명을 조회한다."""
        val = self._static_asserted.value(cat_uri, STORE.hasName)
        return str(val) if val is not None else ""

    def get_robot_product_key(
        self,
        yolo_class: str = "",
        product_name: str = "",
        track_id: str = "",
        default: str = "",
    ) -> str:
        """ExecuteRobotTask.product_category에 전달할 구체 품목 키(pepero_almond, postick, drink, ciga)를 조회한다.

        product_back 감지 시에도 product_name(비전 크기 역추정/VLM 판별) 또는 직전 스캔(track_id) 이력이 있으면 해당 품목 키를 유지한다.
        품목을 끝내 특정하지 못한 뒷면은 로봇 안전 폴백 키 "product_back"(3.0N / 84mm)을 반환한다.
        음료는 비전이 product_name에 자세(drink_standing / drink_lying)를 채워 보내면 해당 자세 키를 그대로 전달한다.
        """
        name_key = (product_name or "").strip().lower()
        if name_key in POSTURE_ROBOT_KEYS:
            return name_key
        uri = (
            self._catalog_by_yolo.get((yolo_class or "").strip().lower())
            or self._catalog_by_name.get(name_key)
        )
        if uri is not None:
            robot_key = self._catalog_robot_key.get(uri, default)
            if (
                robot_key in ("drink", "drink_standing", "drink_lying")
                and track_id
                and track_id in self._posture_by_track
            ):
                return self._posture_by_track[track_id]
            return robot_key
        if track_id and track_id in self._posture_by_track:
            return self._posture_by_track[track_id]
        if track_id and track_id in self._last_known_product_by_track:
            prev_yolo, prev_name = self._last_known_product_by_track[track_id]
            uri = (
                self._catalog_by_yolo.get(prev_yolo.lower())
                or self._catalog_by_name.get(prev_name.lower())
            )
            if uri is not None:
                return self._catalog_robot_key.get(uri, default)
        if (yolo_class or "").strip().lower() == BACKSIDE_FALLBACK_KEY or name_key == BACKSIDE_FALLBACK_KEY:
            return BACKSIDE_FALLBACK_KEY
        return default

    def query_catalog_by_slots(self, slots: dict[str, Any] | None = None) -> list[dict[str, Any]]:
        """스캔 전 1차 정적 카탈로그 후보 상품을 SPARQL로 조회한다."""
        filter_clause = _build_slot_filters(slots or {})
        query = f"""
        PREFIX store: <http://store.cobot.org/ontology#>
        PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
        SELECT ?cat ?name ?yoloClass ?brand ?color ?taste ?category ?robotCategory
               ?sizeMm ?sweetnessRank ?graspWidth ?remoteAuth
        WHERE {{
            ?cat rdf:type store:CatalogProduct ;
                 store:hasName ?name ;
                 store:hasYoloClass ?yoloClass ;
                 store:hasBrand ?brand ;
                 store:hasColor ?color ;
                 store:hasTaste ?taste ;
                 store:hasCategory ?category ;
                 store:hasRobotCategory ?robotCategory ;
                 store:hasSizeMm ?sizeMm ;
                 store:hasSweetnessRank ?sweetnessRank ;
                 store:hasGraspWidthMm ?graspWidth ;
                 store:requiresRemoteAuth ?remoteAuth .
            {filter_clause}
        }}
        ORDER BY ?name
        """
        results: list[dict[str, Any]] = []
        for row in self.graph.query(query):
            results.append({
                "uri": str(row.cat),
                "name": str(row.name),
                "yolo_class": str(row.yoloClass),
                "brand": str(row.brand),
                "color": str(row.color),
                "taste": str(row.taste),
                "category": str(row.category),
                "robot_category": str(row.robotCategory),
                "size_mm": float(row.sizeMm),
                "sweetness_rank": int(row.sweetnessRank),
                "grasp_width_mm": float(row.graspWidth),
                "requires_remote_auth": bool(row.remoteAuth.toPython()),
            })
        return results

    def _resolve_catalog_uri(self, name: str = "", track_id: str = "") -> URIRef | None:
        if name and name.lower() in self._catalog_by_name:
            return self._catalog_by_name[name.lower()]
        if track_id:
            inst_uri = STORE[f"inst_{track_id}"]
            cat = self.graph.value(inst_uri, STORE.instanceOf)
            if isinstance(cat, URIRef):
                return cat
        return None

    def query_by_relation(self, relation_type: str, **params: Any) -> list[dict[str, Any]]:
        """확장형 SPARQL 관계 질의 디스패처 (OWL 2 RL 추론 결과 직접 조회).

        지원 relation_type:
        - same_brand / same_taste / same_color: 지정 상품과 브랜드·맛·색상 개념을 공유하는 피어 상품
        - by_class: OWL 클래스/추론 클래스(Snack, BagSnack, Tobacco, DisposalCandidate 등) 기준 조회
        - in_zone: OWL 이행적(locatedIn) 공간 포함 관계로 구역(display_area, inbound_box, buffer) 내 인스턴스 조회
        - on_tier: propertyChainAxiom(placedOnTier)으로 특정 단(tier_1~tier_3) 위 인스턴스 조회
        - disposal_candidates / needs_reorient / remote_restricted: OWL Restriction 자동 추론 결과 조회
        - blocking_pairs: 2층 가림(blocks / blockedBy inverseOf) 쌍 조회
        - instance_attributes: propertyChainAxiom으로 인스턴스가 상속받은 유효 브랜드/맛/색상 조회
        """
        rel = relation_type.strip().lower()
        handlers = {
            "same_brand": lambda: self._query_peer_by_concept(STORE.ofBrand, **params),
            "same_taste": lambda: self._query_peer_by_concept(STORE.ofTaste, **params),
            "same_color": lambda: self._query_peer_by_concept(STORE.ofColor, **params),
            "by_class": lambda: self._query_by_owl_class(str(params.get("class_name", "Product"))),
            "disposal_candidates": lambda: self._query_by_owl_class("DisposalCandidate"),
            "needs_reorient": lambda: self._query_by_owl_class("NeedsReorientProduct"),
            "remote_restricted": lambda: self._query_by_owl_class("RemoteRestrictedProduct"),
            "in_zone": lambda: self._query_in_zone(str(params.get("zone", "display_area"))),
            "on_tier": lambda: self._query_on_tier(str(params.get("tier", "tier_1"))),
            "blocking_pairs": self._query_blocking_pairs,
            "instance_attributes": lambda: self._query_instance_attributes(str(params.get("track_id", ""))),
        }
        handler = handlers.get(rel)
        if handler is None:
            raise ValueError(f"지원하지 않는 온톨로지 관계 질의입니다: {relation_type}")
        return handler()

    def _query_peer_by_concept(
        self,
        concept_prop: URIRef,
        name: str = "",
        track_id: str = "",
        include_remote_auth: bool = False,
    ) -> list[dict[str, Any]]:
        src_uri = self._resolve_catalog_uri(name=name, track_id=track_id)
        if src_uri is None:
            return []
        prop_name = str(concept_prop).rsplit("#", 1)[-1]
        auth_filter = "" if include_remote_auth else "FILTER(?remoteAuth = false)"
        query = f"""
        PREFIX store: <http://store.cobot.org/ontology#>
        PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
        SELECT DISTINCT ?peer ?name ?yoloClass ?brand ?color ?taste ?category ?remoteAuth ?conceptLabel
        WHERE {{
            <{src_uri}> store:{prop_name} ?concept .
            ?concept store:hasLabel ?conceptLabel .
            ?peer rdf:type store:CatalogProduct ;
                  store:{prop_name} ?concept ;
                  store:hasName ?name ;
                  store:hasYoloClass ?yoloClass ;
                  store:hasBrand ?brand ;
                  store:hasColor ?color ;
                  store:hasTaste ?taste ;
                  store:hasCategory ?category ;
                  store:requiresRemoteAuth ?remoteAuth .
            FILTER(?peer != <{src_uri}>)
            {auth_filter}
        }}
        ORDER BY ?name
        """
        rows: list[dict[str, Any]] = []
        for row in self.graph.query(query):
            rows.append({
                "uri": str(row.peer),
                "name": str(row.name),
                "yolo_class": str(row.yoloClass),
                "brand": str(row.brand),
                "color": str(row.color),
                "taste": str(row.taste),
                "category": str(row.category),
                "shared_concept": str(row.conceptLabel),
                "requires_remote_auth": bool(row.remoteAuth.toPython()),
            })
        return rows

    def _query_by_owl_class(self, class_name: str) -> list[dict[str, Any]]:
        safe_cls = re.sub(r"[^0-9A-Za-z_]", "", class_name)
        if not safe_cls:
            return []
        query = f"""
        PREFIX store: <http://store.cobot.org/ontology#>
        PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
        SELECT DISTINCT ?entity ?name ?trackId ?status ?yoloClass
        WHERE {{
            ?entity rdf:type store:{safe_cls} .
            OPTIONAL {{ ?entity store:hasName ?name . }}
            OPTIONAL {{ ?entity store:hasTrackId ?trackId . }}
            OPTIONAL {{ ?entity store:hasStatus ?status . }}
            OPTIONAL {{ ?entity store:hasYoloClass ?yoloClass . }}
        }}
        ORDER BY ?trackId ?name
        """
        results: list[dict[str, Any]] = []
        for row in self.graph.query(query):
            results.append({
                "uri": str(row.entity),
                "name": str(row.name or ""),
                "track_id": str(row.trackId or ""),
                "status": str(row.status or ""),
                "yolo_class": str(row.yoloClass or ""),
                "owl_class": safe_cls,
            })
        return results

    def _query_in_zone(self, zone: str) -> list[dict[str, Any]]:
        safe_zone = re.sub(r"[^0-9A-Za-z_]", "", zone)
        if not safe_zone:
            return []
        query = f"""
        PREFIX store: <http://store.cobot.org/ontology#>
        PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
        SELECT DISTINCT ?inst ?trackId ?name ?status ?slotLabel
        WHERE {{
            ?inst rdf:type store:ProductInstance ;
                  store:hasTrackId ?trackId ;
                  store:hasName ?name ;
                  store:hasStatus ?status ;
                  store:locatedIn store:zone_{safe_zone} .
            OPTIONAL {{
                ?inst store:placedOnSlot ?slot .
                ?slot store:hasLabel ?slotLabel .
            }}
        }}
        ORDER BY ?trackId
        """
        return [
            {
                "track_id": str(row.trackId),
                "name": str(row.name),
                "status": str(row.status),
                "slot": str(row.slotLabel or safe_zone),
                "zone": safe_zone,
            }
            for row in self.graph.query(query)
        ]

    def _query_on_tier(self, tier: str) -> list[dict[str, Any]]:
        safe_tier = re.sub(r"[^0-9A-Za-z_]", "", tier)
        if not safe_tier:
            return []
        query = f"""
        PREFIX store: <http://store.cobot.org/ontology#>
        PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
        SELECT DISTINCT ?inst ?trackId ?name ?status ?slotLabel
        WHERE {{
            ?inst rdf:type store:ProductInstance ;
                  store:hasTrackId ?trackId ;
                  store:hasName ?name ;
                  store:hasStatus ?status ;
                  store:placedOnTier store:{safe_tier} .
            OPTIONAL {{
                ?inst store:placedOnSlot ?slot .
                ?slot store:hasLabel ?slotLabel .
            }}
        }}
        ORDER BY ?trackId
        """
        return [
            {
                "track_id": str(row.trackId),
                "name": str(row.name),
                "status": str(row.status),
                "slot": str(row.slotLabel or ""),
                "tier": safe_tier,
            }
            for row in self.graph.query(query)
        ]

    def _query_blocking_pairs(self) -> list[dict[str, Any]]:
        query = """
        PREFIX store: <http://store.cobot.org/ontology#>
        SELECT DISTINCT ?upperId ?upperName ?lowerId ?lowerName
        WHERE {
            ?upper store:blocks ?lower ;
                   store:hasTrackId ?upperId ;
                   store:hasName ?upperName .
            ?lower store:blockedBy ?upper ;
                   store:hasTrackId ?lowerId ;
                   store:hasName ?lowerName .
        }
        ORDER BY ?upperId ?lowerId
        """
        return [
            {
                "upper_track_id": str(row.upperId),
                "upper_name": str(row.upperName),
                "lower_track_id": str(row.lowerId),
                "lower_name": str(row.lowerName),
            }
            for row in self.graph.query(query)
        ]

    def _query_instance_attributes(self, track_id: str = "") -> list[dict[str, Any]]:
        tid_filter = f'FILTER(STR(?trackId) = "{_escape_sparql_str(track_id)}")' if track_id else ""
        query = f"""
        PREFIX store: <http://store.cobot.org/ontology#>
        PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
        SELECT ?trackId ?name ?brandLabel ?tasteLabel ?colorLabel
        WHERE {{
            ?inst rdf:type store:ProductInstance ;
                  store:hasTrackId ?trackId ;
                  store:hasName ?name .
            OPTIONAL {{ ?inst store:hasEffectiveBrand/store:hasLabel ?brandLabel . }}
            OPTIONAL {{ ?inst store:hasEffectiveTaste/store:hasLabel ?tasteLabel . }}
            OPTIONAL {{ ?inst store:hasEffectiveColor/store:hasLabel ?colorLabel . }}
            {tid_filter}
        }}
        ORDER BY ?trackId
        """
        grouped: dict[str, dict[str, Any]] = {}
        for row in self.graph.query(query):
            tid = str(row.trackId)
            entry = grouped.setdefault(tid, {
                "track_id": tid,
                "name": str(row.name),
                "brands": [],
                "tastes": [],
                "colors": [],
            })
            if row.brandLabel and str(row.brandLabel) not in entry["brands"]:
                entry["brands"].append(str(row.brandLabel))
            if row.tasteLabel and str(row.tasteLabel) not in entry["tastes"]:
                entry["tastes"].append(str(row.tasteLabel))
            if row.colorLabel and str(row.colorLabel) not in entry["colors"]:
                entry["colors"].append(str(row.colorLabel))
        return list(grouped.values())

    def _sparql_concept_lookup(self, token: str) -> list[dict[str, Any]]:
        """SPARQL을 통해 개념 노드(Brand/Taste/Color) 또는 OWL 클래스 계층과 연결된 상품을 조회한다."""
        escaped = _escape_sparql_str(token).lower()
        results: list[dict[str, Any]] = []
        seen: set[str] = set()

        # 1) 개념 노드(ofBrand/ofTaste/ofColor) 그래프 순회
        concept_query = f"""
        PREFIX store: <http://store.cobot.org/ontology#>
        PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
        SELECT DISTINCT ?cat ?name ?brand ?color ?taste ?category ?remoteAuth ?conceptLabel
        WHERE {{
            ?cat rdf:type store:CatalogProduct ;
                 (store:ofBrand|store:ofTaste|store:ofColor) ?concept ;
                 store:hasName ?name ;
                 store:hasBrand ?brand ;
                 store:hasColor ?color ;
                 store:hasTaste ?taste ;
                 store:hasCategory ?category ;
                 store:requiresRemoteAuth ?remoteAuth .
            ?concept store:hasLabel ?conceptLabel .
            FILTER(
                CONTAINS(LCASE(STR(?conceptLabel)), "{escaped}")
                || (STRLEN(STR(?conceptLabel)) >= 2 && CONTAINS("{escaped}", LCASE(STR(?conceptLabel))))
            )
        }}
        ORDER BY ?name
        """
        for row in self.graph.query(concept_query):
            name = str(row.name)
            if name in seen:
                continue
            seen.add(name)
            results.append({
                "name": name,
                "brand": str(row.brand),
                "color": str(row.color),
                "taste": str(row.taste),
                "category": str(row.category),
                "requires_remote_auth": bool(row.remoteAuth.toPython()),
                "reason": f"그래프 개념 '{row.conceptLabel}' 연결",
            })

        # 2) OWL 클래스 계층 매칭 (예: '과자'/'스낵' 및 '음식과자' 같은 복합어 -> store:Snack)
        tok_clean = token.strip()
        cls_name = _CLASS_KEYWORD_MAP.get(tok_clean)
        if not cls_name:
            cls_name = next(
                (cls for kw, cls in _CLASS_KEYWORD_MAP.items() if len(kw) >= 2 and tok_clean.endswith(kw)),
                None,
            )
        if cls_name:
            for item in self._query_by_owl_class(cls_name):
                name = item.get("name", "")
                if name and name not in seen and item["uri"].endswith(tuple(str(u).split("#")[-1] for u in self._catalog_by_name.values())):
                    seen.add(name)
                    results.append({
                        "name": name,
                        "reason": f"OWL 클래스 '{cls_name}' 하위 품목",
                    })
        return results

    def infer_ontology_relations(
        self,
        slots: dict[str, Any] | None = None,
        raw_text: str = "",
        threshold: float = 0.74,
    ) -> dict[str, Any]:
        """정적 SPARQL 슬롯/개념 그래프 질의와 한글 자모 유사도 추론을 통합 수행한다."""
        clean_slots = dict(slots or {})
        has_slot_filter = any(
            clean_slots.get(k) for k in ("name", "brand", "color", "taste", "category", "exclude")
        )
        if has_slot_filter:
            normal_cands = self.query_catalog_by_slots(clean_slots)
            all_cands = self.query_catalog_by_slots({**clean_slots, "include_remote_auth": True})
            if all_cands:
                return {
                    "match_type": "exact",
                    "normal_candidates": normal_cands,
                    "all_candidates": all_cands,
                    "related_candidates": [],
                    "relation_reasons": [],
                }

        tokens: list[str] = []
        for k in ("name", "brand", "color", "taste", "category"):
            val = clean_slots.get(k)
            if val:
                tokens.append(str(val).strip())
        for tok in re.findall(r"[가-힣a-zA-Z0-9]+", raw_text or ""):
            if len(tok) >= 2 and tok not in _FILLER_TOKENS and tok not in tokens:
                tokens.append(tok)

        # 1) SPARQL 개념 노드(ofBrand/ofTaste/ofColor) 및 OWL 클래스 계층 우선 추론
        graph_hits: list[dict[str, Any]] = []
        graph_reasons: list[str] = []
        seen_names: set[str] = set()
        for tok in tokens:
            if len(tok) < 2:
                continue
            for hit in self._sparql_concept_lookup(tok):
                if hit["name"] not in seen_names:
                    seen_names.add(hit["name"])
                    graph_hits.append(hit)
                    graph_reasons.append(f"{hit['name']}: {hit['reason']}")

        if graph_hits:
            return {
                "match_type": "related",
                "normal_candidates": [],
                "all_candidates": [],
                "related_candidates": graph_hits,
                "relation_reasons": graph_reasons,
            }

        # 2) 카탈로그 리터럴 속성 기반 자모/문자열 유사도 추론 (유사 발음 백업)
        catalog_all = self.query_catalog_by_slots({"include_remote_auth": True})
        scored: list[tuple[float, dict[str, Any], str]] = []
        prop_labels = (
            ("name", "상품명"),
            ("brand", "브랜드"),
            ("taste", "맛"),
            ("color", "색상"),
            ("category", "종류"),
        )
        for item in catalog_all:
            best_score = 0.0
            best_reason = ""
            for tok in tokens:
                for prop_key, prop_ko in prop_labels:
                    prop_val = str(item.get(prop_key, ""))
                    if not prop_val:
                        continue
                    score = _ontology_similarity(tok, prop_val)
                    if score >= threshold and score > best_score:
                        best_score = score
                        best_reason = f"{prop_ko}='{prop_val}' (입력 '{tok}')"
            if best_score >= threshold:
                scored.append((best_score, item, best_reason))

        scored.sort(key=lambda x: (-x[0], str(x[1].get("name", ""))))
        related = [item for _, item, _ in scored]
        reasons = [f"{item['name']}: {reason}" for _, item, reason in scored]
        return {
            "match_type": "related" if related else "none",
            "normal_candidates": [],
            "all_candidates": [],
            "related_candidates": related,
            "relation_reasons": reasons,
        }

    def _infer_spatial_anchor(self, pose_mm: list[float]) -> tuple[URIRef | None, str]:
        """좌표로부터 인스턴스가 속한 슬롯/구역 URI를 판별한다."""
        if len(pose_mm) < 3 or not all(math.isfinite(float(v)) for v in pose_mm[:3]):
            return None, "unknown"
        x, y, z = float(pose_mm[0]), float(pose_mm[1]), float(pose_mm[2])

        if self._flip_zone is not None:
            dx_fz = x - self._flip_zone[0]
            dy_fz = y - self._flip_zone[1]
            if (
                math.hypot(dx_fz, dy_fz) <= 95.0
                or (-130.0 <= dx_fz <= 135.0 and -100.0 <= dy_fz <= 260.0 and z < 130.0)
            ):
                return None, "flip_zone"

        for idx, b_pose in enumerate(self._buffer_slots):
            if math.hypot(x - b_pose[0], y - b_pose[1]) <= 55.0:
                return STORE[f"slot_buffer_{idx}"], f"buffer_{idx}"

        for tier_name, slots in self._display_tiers.items():
            for idx, s_pose in enumerate(slots):
                if math.hypot(x - s_pose[0], y - s_pose[1]) <= 55.0 and abs(z - s_pose[2]) <= 45.0:
                    return STORE[f"slot_{tier_name}_{idx}"], f"{tier_name}_{idx}"

        ib = self._zone_bounds.get("inbound_box")
        if ib and ib["x_range"][0] <= x <= ib["x_range"][1] and ib["y_range"][0] <= y <= ib["y_range"][1]:
            return STORE.zone_inbound_box, "inbound_box"

        da = self._zone_bounds.get("display_area")
        if da and da["x_range"][0] <= x <= da["x_range"][1] and da["y_range"][0] <= y <= da["y_range"][1]:
            return STORE.zone_display_area, "display_area"

        return None, "unknown"

    def _classify_observed_zone(self, pose_mm: list[float]) -> str:
        """부분관측 병합용 구역 분류('inbound_box' | 'flip_zone' | 'display_area' | 'buffer' | 'unknown')."""
        _, anchor = self._infer_spatial_anchor(pose_mm)
        if anchor == "inbound_box":
            return "inbound_box"
        if anchor == "flip_zone":
            return "flip_zone"
        if anchor == "display_area" or anchor.startswith("tier_"):
            return "display_area"
        if anchor.startswith("buffer_"):
            return "buffer"
        return "unknown"

    def _find_matching_memory_key(
        self,
        track_id: str,
        pose_mm: list[float],
        candidate_keys: set[str],
        allow_front_offset: bool = False,
    ) -> str | None:
        """스캔 간 변동되는 track_id 또는 Base 3D 좌표 근접도로 동일 상품 메모리 키를 찾는다.

        정면 스캔(shelf_front)은 상단 윗면 중심이 아닌 앞면 중심 표면 좌표를 반환하므로
        반경·높이 오프셋을 감안해 더 넓은 허용 오차(dxy<=85mm, dz<=125mm)로 매칭한다.
        """
        max_xy = 85.0 if allow_front_offset else 55.0
        max_z = 125.0 if allow_front_offset else 45.0
        has_pose = len(pose_mm) >= 3 and all(math.isfinite(float(v)) for v in pose_mm[:3])
        if track_id in candidate_keys:
            prev_pose = self._observed_memory[track_id].get("pose_3d_base") or []
            if not has_pose or len(prev_pose) < 3:
                return track_id
            if (
                math.hypot(float(pose_mm[0]) - float(prev_pose[0]), float(pose_mm[1]) - float(prev_pose[1])) <= max(95.0, max_xy)
                and abs(float(pose_mm[2]) - float(prev_pose[2])) <= max(65.0, max_z)
            ):
                return track_id

        if not has_pose:
            return None
        best_key: str | None = None
        best_dist = float("inf")
        x, y, z = float(pose_mm[0]), float(pose_mm[1]), float(pose_mm[2])
        for key in candidate_keys:
            prev_pose = self._observed_memory[key].get("pose_3d_base") or []
            if len(prev_pose) < 3:
                continue
            dxy = math.hypot(x - float(prev_pose[0]), y - float(prev_pose[1]))
            dz = abs(z - float(prev_pose[2]))
            if dxy <= max_xy and dz <= max_z:
                dist = dxy + dz
                if dist < best_dist:
                    best_dist = dist
                    best_key = key
        return best_key

    def clear_observed_keys(self, keys: set[str] | list[str]) -> int:
        """지정된 track_id의 이전 관측 메모리를 제거한다(예: 새 입고 시작 시 이전 실패 실행의 잔류 Flip Zone 기억 정리)."""
        removed = 0
        for key in list(keys):
            if key in self._observed_memory:
                self._observed_memory.pop(key, None)
                self._posture_by_track.pop(key, None)
                self._last_known_product_by_track.pop(key, None)
                removed += 1
        return removed

    def apply_robot_move(
        self,
        track_id: str,
        dest_id: str,
        dest_pose: list[float] | tuple[float, ...] | None = None,
    ) -> None:
        """부분관측 중 로봇 이동이 완료된 상품의 메모리 위치/제거 상태 및 RDF 그래프를 즉시 동기화한다."""
        if not track_id or track_id not in self._observed_memory:
            return
        if dest_id in ("checkout", "disposal"):
            self._observed_memory.pop(track_id, None)
            self._posture_by_track.pop(track_id, None)
            self._last_known_product_by_track.pop(track_id, None)
            self._rebuild_graph_from_memory()
            return
        if dest_pose is not None and len(dest_pose) >= 3:
            pose4 = [float(dest_pose[0]), float(dest_pose[1]), float(dest_pose[2]), float(dest_pose[3]) if len(dest_pose) >= 4 else 0.0]
            rec = self._observed_memory[track_id]
            rec["pose_3d_base"] = pose4
            rec["depth_layer"] = 1
            if dest_id.startswith("tier_"):
                rec["is_backside"] = False
                rec["robot_placed_slot"] = dest_id
                if rec.get("status") == "NeedsReorientation":
                    rec["status"] = "Normal"
                # 다음 부분 스캔(inbound / flip_zone)이 'det_0' 같은 임시 ID를 재사용해도
                # 이미 진열대에 안착시킨 상품 메모리가 덮어쓰이지 않도록 슬롯 전용 키로 고정한다.
                if track_id.startswith(("det_", "inbound_", "flip_")):
                    new_key = f"placed_{dest_id}"
                    rec["track_id"] = new_key
                    self._observed_memory.pop(track_id, None)
                    self._observed_memory[new_key] = rec
                    if track_id in self._posture_by_track:
                        self._posture_by_track[new_key] = self._posture_by_track.pop(track_id)
                    if track_id in self._last_known_product_by_track:
                        self._last_known_product_by_track[new_key] = self._last_known_product_by_track.pop(track_id)
            elif dest_id == "flip_zone" and track_id.startswith(("det_", "inbound_")):
                new_key = "staged_flip_item"
                rec["track_id"] = new_key
                self._observed_memory.pop(track_id, None)
                self._observed_memory[new_key] = rec
                if track_id in self._posture_by_track:
                    self._posture_by_track[new_key] = self._posture_by_track.pop(track_id)
                if track_id in self._last_known_product_by_track:
                    self._last_known_product_by_track[new_key] = self._last_known_product_by_track.pop(track_id)
            self._rebuild_graph_from_memory()

    def rollback_placed_slot(self, slot_id: str) -> bool:
        """진열 직후 확인 스캔에서 상품이 실제 안착되지 않은 것으로 판명된 슬롯 점유/재고를 롤백한다."""
        if not slot_id:
            return False
        placed_key = f"placed_{slot_id}"
        removed = False
        for key in list(self._observed_memory.keys()):
            rec = self._observed_memory.get(key) or {}
            if key == placed_key or rec.get("robot_placed_slot") == slot_id:
                self._observed_memory.pop(key, None)
                self._posture_by_track.pop(key, None)
                self._last_known_product_by_track.pop(key, None)
                removed = True
        if removed:
            self._rebuild_graph_from_memory()
        return removed

    def has_observed_display(self) -> bool:
        """진열대 구역(display/inspect/all)이 최소 1회 이상 온톨로지에 동기화되었는지 반환한다."""
        return bool(self._display_observed)

    def get_inventory_snapshot(self) -> list[dict[str, Any]]:
        """현재 메모리(`_observed_memory`)에 남아 있는 실제 재고 목록을 정식 상품명으로 반환한다."""
        items: list[dict[str, Any]] = []
        for track_id, rec in self._observed_memory.items():
            yolo_class = str(rec.get("yolo_class", ""))
            product_name = str(rec.get("product_name", ""))
            cat_uri = (
                self._catalog_by_yolo.get(yolo_class.lower())
                or self._catalog_by_name.get(product_name.lower())
            )
            if cat_uri is not None:
                cat_name = self.graph_catalog_name(cat_uri)
                if cat_name and (not product_name or product_name.strip().lower() in POSTURE_ROBOT_KEYS):
                    product_name = cat_name
            pose_raw = list(rec.get("pose_3d_base") or [])
            items.append({
                "track_id": str(track_id),
                "name": product_name,
                "status": str(rec.get("status", "")),
                "depth_layer": int(rec.get("depth_layer", 1)),
                "location": self._classify_observed_zone(pose_raw),
            })
        return items

    def sync_from_scan(
        self,
        products: list[Any],
        containers: list[Any] | None = None,
        observed_zone: str = "all",
    ) -> None:
        """ScanWorkspace 결과를 지식 그래프에 동기화하고 OWL 2 RL 추론을 실행한다.

        - observed_zone=='all': 전체 장면 재구성 (기존과 동일)
        - observed_zone in ('inbound', 'inspect', 'display_area', 'shelf_front', 'front'):
          부분 관측 병합 — 이번 시야 구역만 갱신(또는 정면 보강)하고 시야 밖 구역 상태는 보존한다.
        """
        zone_key = (observed_zone or "all").strip().lower()
        is_enrichment = zone_key in ("shelf_front", "front")
        is_align_check = zone_key == "display"
        if zone_key in ("inbound", "inbound_box"):
            scope_zones = {"inbound_box"}
        elif zone_key == "flip_zone":
            scope_zones = {"flip_zone"}
        elif zone_key in ("inspect", "display", "display_area", "shelf_front", "front"):
            scope_zones = {"display_area"}
        else:
            scope_zones = set()

        is_full = (not scope_zones) or (not self._observed_memory)
        prev_poses_before_clear: dict[str, list[float]] = (
            {
                k: list(v.get("pose_3d_base") or [])
                for k, v in self._observed_memory.items()
                if len(v.get("pose_3d_base") or []) >= 2
            }
            if is_full
            else {}
        )
        if is_full:
            self._observed_memory.clear()
            self._posture_by_track.clear()

        if containers is not None and (len(containers) > 0 or is_full):
            self._observed_containers = list(containers)

        candidate_keys = set(self._observed_memory.keys())
        matched_or_added_keys: set[str] = set()

        for idx, prod in enumerate(products):
            yolo_class = str(_get_field(prod, "yolo_class", ""))
            # 비상품 클래스(vest: 형광조끼)는 로봇 파지·매장 재고 대상으로 유입되지 않도록 필터링
            if yolo_class.strip().lower() == "vest":
                continue

            track_id = str(_get_field(prod, "track_id", f"unk_{idx}"))
            product_name = str(_get_field(prod, "product_name", yolo_class))
            pose_raw = [float(v) for v in _get_field(prod, "pose_3d_base", [0.0, 0.0, 0.0, 0.0])]
            prev_pose = prev_poses_before_clear.get(track_id)
            if (
                prev_pose is not None
                and len(pose_raw) >= 2
                and math.hypot(pose_raw[0] - prev_pose[0], pose_raw[1] - prev_pose[1]) > 70.0
            ):
                # 전체 재스캔에서 다른 위치의 새 상품이 같은 track_id(det_0 등)를 재사용하면 이전 품목 캐시를 상속하지 않는다.
                self._last_known_product_by_track.pop(track_id, None)
                self._posture_by_track.pop(track_id, None)
            grasp_point_raw = [float(v) for v in _get_field(prod, "grasp_point_base", [0.0, 0.0, 0.0, 0.0])]
            approach_raw = [float(v) for v in _get_field(prod, "approach_vec", [0.0, 0.0, 0.0])][:3]
            depth_layer = int(_get_field(prod, "depth_layer", 1))
            is_backside = bool(_get_field(prod, "is_backside", False)) or (yolo_class.lower() == "product_back")

            store_key = track_id
            inherited_placed_slot = ""
            if not is_full:
                matched_key = self._find_matching_memory_key(
                    track_id, pose_raw, candidate_keys, allow_front_offset=is_enrichment
                )
                if (
                    matched_key != track_id
                    and track_id in self._observed_memory
                    and self._classify_observed_zone(self._observed_memory[track_id].get("pose_3d_base") or []) not in scope_zones
                ):
                    # 시야 밖 다른 구역(예: 진열대)에 동일 track_id가 존재하면 덮어쓰지 않도록 구역 접두어를 붙인다.
                    store_key = f"{zone_key}_{track_id}"
                if matched_key is not None:
                    prev_rec = self._observed_memory.get(matched_key, {})
                    inherited_placed_slot = str(prev_rec.get("robot_placed_slot", "") or "")
                    if inherited_placed_slot and is_align_check:
                        # 입고 중 빠른 정렬 스캔(zone='display')에서는 슬롯 고정 키('placed_tier_*')가 다시 'det_*'로 되돌아가지 않게 유지
                        store_key = f"placed_{inherited_placed_slot}"
                    if matched_key != store_key:
                        # 스캔 간 ID가 바뀌었으면 기존 이력/자세 캐시를 새 store_key로 인계
                        if matched_key in self._last_known_product_by_track and store_key not in self._last_known_product_by_track:
                            self._last_known_product_by_track[store_key] = self._last_known_product_by_track[matched_key]
                        if matched_key in self._posture_by_track and store_key not in self._posture_by_track:
                            self._posture_by_track[store_key] = self._posture_by_track[matched_key]
                        self._observed_memory.pop(matched_key, None)
                    candidate_keys.discard(matched_key)
                    if is_enrichment and (not product_name or product_name.lower() == BACKSIDE_FALLBACK_KEY):
                        prev_name = str(prev_rec.get("product_name", ""))
                        if prev_name and prev_name.lower() != BACKSIDE_FALLBACK_KEY:
                            self._last_known_product_by_track.setdefault(
                                store_key, (str(prev_rec.get("yolo_class", "")), prev_name)
                            )
                    # 정면 스캔은 앞면 표면 좌표를 주므로, 파지·슬롯 매칭용 기존 상단 좌표가 있으면 보존
                    if is_enrichment and len(prev_rec.get("pose_3d_base") or []) >= 3:
                        pose_raw = list(prev_rec["pose_3d_base"])
                    if is_enrichment and len(prev_rec.get("grasp_point_base") or []) >= 4:
                        grasp_point_raw = list(prev_rec["grasp_point_base"])
                    if is_enrichment and len(prev_rec.get("approach_vec") or []) >= 3:
                        approach_raw = list(prev_rec["approach_vec"])

            rec_entry: dict[str, Any] = {
                "track_id": store_key,
                "product_name": product_name,
                "yolo_class": yolo_class,
                "pose_3d_base": pose_raw,
                "grasp_point_base": grasp_point_raw,
                "approach_vec": approach_raw,
                "depth_layer": depth_layer,
                "is_backside": is_backside,
                "status": str(_get_field(prod, "status", "Unjudgeable")),
                "disposal_reason": str(_get_field(prod, "disposal_reason", "")),
                "expiration_raw": str(_get_field(prod, "expiration_raw", "")),
                "confidence": float(_get_field(prod, "confidence", 0.0)),
                "grasp_width_mm": float(_get_field(prod, "grasp_width_mm", 0.0)),
                "front_inspected": is_enrichment,
            }
            if inherited_placed_slot:
                rec_entry["robot_placed_slot"] = inherited_placed_slot
            self._observed_memory[store_key] = rec_entry
            matched_or_added_keys.add(store_key)

        if not is_full and not is_enrichment and scope_zones:
            # 이번 관측 구역에 속했는데 스캔에서 사라진 항목만 제거하고, 시야 밖 구역은 유지
            for key in list(self._observed_memory.keys()):
                if key in matched_or_added_keys:
                    continue
                if is_align_check and self._observed_memory[key].get("robot_placed_slot"):
                    # 입고 중 빠른 정렬 확인 스캔(zone='display')에서 일시 미검출로 기배치 슬롯이 지워지지 않도록 보존
                    continue
                rec_zone = self._classify_observed_zone(self._observed_memory[key].get("pose_3d_base") or [])
                if rec_zone in scope_zones:
                    self._observed_memory.pop(key, None)
                    self._posture_by_track.pop(key, None)
                    self._last_known_product_by_track.pop(key, None)

        # 관측에서 사라진 검출 ID가 다음 상품에 다시 붙어도 이전 품목을 상속하지 않는다.
        for key in self._last_known_product_by_track.keys() - self._observed_memory.keys():
            self._last_known_product_by_track.pop(key, None)
            self._posture_by_track.pop(key, None)

        self._rebuild_graph_from_memory()
        if zone_key in ("all", "display", "display_area", "inspect", "shelf_front", "front") or any(
            self._classify_observed_zone(rec.get("pose_3d_base") or []) == "display_area"
            for rec in self._observed_memory.values()
        ):
            self._display_observed = True

    def _rebuild_graph_from_memory(self) -> None:
        """현재 `_observed_memory` 및 `_observed_containers`로 RDF 그래프와 OWL 2 RL 추론을 재구성한다."""
        g = self._clone_graph(self._static_asserted)
        layer1_items: list[tuple[URIRef, list[float]]] = []
        layer2_items: list[tuple[URIRef, list[float]]] = []

        for track_id, rec in self._observed_memory.items():
            yolo_class = str(rec["yolo_class"])
            product_name = str(rec["product_name"])
            inst_uri = STORE[f"inst_{track_id}"]
            g.add((inst_uri, RDF.type, STORE.ProductInstance))

            cat_uri = (
                self._catalog_by_yolo.get(yolo_class.lower())
                or self._catalog_by_name.get(product_name.lower())
            )
            if product_name.strip().lower() in POSTURE_ROBOT_KEYS:
                self._posture_by_track[track_id] = product_name.strip().lower()
            elif cat_uri is not None and self._catalog_robot_key.get(cat_uri, "") not in (
                "drink", "drink_standing", "drink_lying",
            ):
                # 동일 track_id(예: det_1)가 새 스캔에서 비음료(포스틱 등)로 재할당되면 이전 음료 자세 캐시를 제거한다.
                self._posture_by_track.pop(track_id, None)
            if cat_uri is not None:
                g.add((inst_uri, STORE.instanceOf, cat_uri))
                self._last_known_product_by_track[track_id] = (yolo_class, product_name)
                # 자세 키(drink_standing 등)·별칭이 아닌 카탈로그 정식 상품명으로 정규화해 LLM에 전달
                cat_name = self.graph_catalog_name(cat_uri)
                if cat_name and product_name.strip().lower() in POSTURE_ROBOT_KEYS:
                    product_name = cat_name

            pose_raw = list(rec["pose_3d_base"])
            pose_json = json.dumps(pose_raw)
            depth_layer = int(rec["depth_layer"])
            is_backside = bool(rec["is_backside"])

            g.add((inst_uri, STORE.hasTrackId, Literal(track_id, datatype=XSD.string)))
            g.add((inst_uri, STORE.hasName, Literal(product_name, datatype=XSD.string)))
            g.add((inst_uri, STORE.hasYoloClass, Literal(yolo_class, datatype=XSD.string)))
            g.add((inst_uri, STORE.hasStatus, Literal(rec["status"], datatype=XSD.string)))
            g.add((inst_uri, STORE.hasDisposalReason, Literal(rec["disposal_reason"], datatype=XSD.string)))
            g.add((inst_uri, STORE.hasExpirationRaw, Literal(rec["expiration_raw"], datatype=XSD.string)))
            g.add((inst_uri, STORE.hasPose3D, Literal(pose_json, datatype=XSD.string)))
            g.add((inst_uri, STORE.depthLayer, Literal(depth_layer, datatype=XSD.integer)))
            g.add((inst_uri, STORE.isBackside, Literal(is_backside, datatype=XSD.boolean)))
            g.add((inst_uri, STORE.hasConfidence, Literal(rec["confidence"], datatype=XSD.float)))
            g.add((inst_uri, STORE.hasGraspWidthMm, Literal(rec["grasp_width_mm"], datatype=XSD.float)))

            anchor_uri, _ = self._infer_spatial_anchor(pose_raw)
            if anchor_uri is not None:
                g.add((inst_uri, STORE.placedOnSlot, anchor_uri))

            if len(pose_raw) >= 2:
                if depth_layer >= 2:
                    layer2_items.append((inst_uri, pose_raw))
                else:
                    layer1_items.append((inst_uri, pose_raw))

        for upper_uri, u_pose in layer2_items:
            for lower_uri, l_pose in layer1_items:
                if math.hypot(u_pose[0] - l_pose[0], u_pose[1] - l_pose[1]) <= 65.0:
                    g.add((upper_uri, STORE.blocks, lower_uri))

        for cont in self._observed_containers:
            c_type = str(_get_field(cont, "container_type", "unknown")).lower()
            cont_uri = STORE[f"container_{c_type}"]
            g.add((cont_uri, RDF.type, STORE.Container))
            if c_type == "checkout":
                g.add((cont_uri, RDF.type, STORE.CheckoutContainer))
            elif c_type == "disposal":
                g.add((cont_uri, RDF.type, STORE.DisposalContainer))

            drop_pose = list(_get_field(cont, "drop_pose_base", [0.0, 0.0, 0.0]))
            g.add((cont_uri, STORE.hasContainerType, Literal(c_type, datatype=XSD.string)))
            g.add((cont_uri, STORE.isContainerValid, Literal(bool(_get_field(cont, "valid", False)), datatype=XSD.boolean)))
            g.add((cont_uri, STORE.hasDropPose3D, Literal(json.dumps([float(v) for v in drop_pose]), datatype=XSD.string)))
            g.add((cont_uri, STORE.hasConfidence, Literal(float(_get_field(cont, "confidence", 0.0)), datatype=XSD.float)))

        self._run_owlrl(g)
        self.graph = g

    def query_sellable_by_slots(self, slots: dict[str, Any] | None = None) -> list[dict[str, Any]]:
        """스캔 후 Normal 상태이면서 뒤집히지 않은 판매 가능 상품 인스턴스를 조회한다."""
        filter_clause = _build_slot_filters(slots or {})
        query = f"""
        PREFIX store: <http://store.cobot.org/ontology#>
        PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
        SELECT ?inst ?trackId ?name ?yoloClass ?brand ?color ?taste ?category ?robotCategory
               ?sizeMm ?sweetnessRank ?expirationRaw ?pose3d ?depthLayer ?graspWidth ?remoteAuth
        WHERE {{
            ?inst rdf:type store:ProductInstance ;
                  store:hasTrackId ?trackId ;
                  store:hasStatus ?status ;
                  store:isBackside ?backside ;
                  store:hasExpirationRaw ?expirationRaw ;
                  store:hasPose3D ?pose3d ;
                  store:depthLayer ?depthLayer ;
                  store:hasGraspWidthMm ?instGraspWidth ;
                  store:instanceOf ?cat .
            ?cat store:hasName ?name ;
                 store:hasYoloClass ?yoloClass ;
                 store:hasBrand ?brand ;
                 store:hasColor ?color ;
                 store:hasTaste ?taste ;
                 store:hasCategory ?category ;
                 store:hasRobotCategory ?robotCategory ;
                 store:hasSizeMm ?sizeMm ;
                 store:hasSweetnessRank ?sweetnessRank ;
                 store:hasGraspWidthMm ?catGraspWidth ;
                 store:requiresRemoteAuth ?remoteAuth .
            FILTER(STR(?status) = "Normal")
            FILTER(?backside = false)
            BIND(IF(?instGraspWidth > 0, ?instGraspWidth, ?catGraspWidth) AS ?graspWidth)
            {filter_clause}
        }}
        ORDER BY ?expirationRaw ?depthLayer ?trackId
        """
        results: list[dict[str, Any]] = []
        for row in self.graph.query(query):
            results.append({
                "track_id": str(row.trackId),
                "name": str(row.name),
                "yolo_class": str(row.yoloClass),
                "brand": str(row.brand),
                "color": str(row.color),
                "taste": str(row.taste),
                "category": str(row.category),
                "robot_category": str(row.robotCategory),
                "size_mm": float(row.sizeMm),
                "sweetness_rank": int(row.sweetnessRank),
                "expiration_raw": str(row.expirationRaw),
                "pose_3d_base": json.loads(str(row.pose3d)),
                "grasp_point_base": list(
                    (self._observed_memory.get(str(row.trackId)) or {}).get("grasp_point_base")
                    or [0.0, 0.0, 0.0, 0.0]
                ),
                "approach_vec": list(
                    (self._observed_memory.get(str(row.trackId)) or {}).get("approach_vec")
                    or [0.0, 0.0, 0.0]
                ),
                "depth_layer": int(row.depthLayer),
                "grasp_width_mm": float(row.graspWidth),
                "requires_remote_auth": bool(row.remoteAuth.toPython()),
            })
        return results

    def get_world_state_snapshot(
        self,
        display_tiers: dict[str, list[list[float]]] | None = None,
    ) -> dict[str, Any]:
        """판단 로직(Task Formalizer / Action Planner)에 넘길 World Model Ask 스냅샷을 반환한다."""
        query = """
        PREFIX store: <http://store.cobot.org/ontology#>
        PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
        SELECT ?inst ?trackId ?name ?yoloClass ?status ?isBackside ?expirationRaw ?disposalReason ?pose3d ?depthLayer
        WHERE {
            ?inst rdf:type store:ProductInstance ;
                  store:hasTrackId ?trackId ;
                  store:hasName ?name ;
                  store:hasYoloClass ?yoloClass ;
                  store:hasStatus ?status ;
                  store:isBackside ?isBackside ;
                  store:hasExpirationRaw ?expirationRaw ;
                  store:hasDisposalReason ?disposalReason ;
                  store:hasPose3D ?pose3d ;
                  store:depthLayer ?depthLayer .
        }
        ORDER BY ?trackId
        """
        observed_products: list[dict[str, Any]] = []
        for row in self.graph.query(query):
            inst_uri = row.inst
            yolo_cls = str(row.yoloClass)
            name = str(row.name)
            entailed = [
                cls_name for cls_name in _OWL_USER_CLASSES
                if (inst_uri, RDF.type, STORE[cls_name]) in self.graph
            ]
            tid_str = str(row.trackId)
            observed_products.append({
                "track_id": tid_str,
                "name": name,
                "yolo_class": yolo_cls,
                "robot_category": self.get_robot_category(yolo_cls, name),
                "robot_product_key": self.get_robot_product_key(yolo_cls, name, track_id=tid_str),
                "status": str(row.status),
                "is_backside": bool(row.isBackside.toPython()),
                "expiration_raw": str(row.expirationRaw),
                "disposal_reason": str(row.disposalReason),
                "pose_3d_base": json.loads(str(row.pose3d)),
                "grasp_point_base": list(
                    (self._observed_memory.get(tid_str) or {}).get("grasp_point_base")
                    or [0.0, 0.0, 0.0, 0.0]
                ),
                "approach_vec": list(
                    (self._observed_memory.get(tid_str) or {}).get("approach_vec")
                    or [0.0, 0.0, 0.0]
                ),
                "depth_layer": int(row.depthLayer),
                "entailed_types": entailed,
            })

        return {
            "catalog": self.query_catalog_by_slots({"include_remote_auth": True}),
            "observed_products": observed_products,
            "containers": self.get_containers(),
            "display_tiers": dict(display_tiers or self._display_tiers),
            "owlrl": {
                "enabled": self.enable_owlrl,
                "triples": len(self.graph),
                "last_reasoning_ms": round(self.last_reasoning_ms, 2),
                "blocking_pairs": self._query_blocking_pairs(),
            },
        }

    def query_alternatives(
        self,
        failed_item: dict[str, Any],
        exclude_track_ids: set[str] | list[str] | None = None,
    ) -> list[dict[str, Any]]:
        """주문 상품 불량/품절 시 SPARQL 온톨로지 그래프(맛·브랜드·카테고리) 기반으로 Normal 대체 상품을 찾는다."""
        excluded_ids = set(exclude_track_ids or [])
        seen: set[str] = set()
        alternatives: list[dict[str, Any]] = []

        def _collect(cands: list[dict[str, Any]]) -> None:
            for cand in cands:
                tid = cand["track_id"]
                if tid in excluded_ids or tid in seen:
                    continue
                seen.add(tid)
                alternatives.append(cand)

        # 0) 동일 품목(같은 상품명)의 다른 정상 재고 최우선 탐색 (1종당 최대 3개 재고 구조 반영)
        if failed_item.get("name"):
            _collect(self.query_sellable_by_slots({
                "name": failed_item["name"],
                "exclude": failed_item.get("exclude", []),
            }))

        # 1) failed_item에 name/track_id가 있으면 OWL 개념 그래프(ofTaste / ofBrand) 피어 우선 탐색
        peer_names: list[str] = []
        if failed_item.get("name") or failed_item.get("track_id"):
            for rel_type in ("same_taste", "same_brand"):
                for peer in self.query_by_relation(
                    rel_type,
                    name=str(failed_item.get("name", "")),
                    track_id=str(failed_item.get("track_id", "")),
                ):
                    if peer["name"] not in peer_names:
                        peer_names.append(peer["name"])
            for pname in peer_names:
                _collect(self.query_sellable_by_slots({
                    "name": pname,
                    "exclude": failed_item.get("exclude", []),
                }))

        # 2) 속성 조합 기반 SPARQL 단계별 탐색
        search_tiers: list[dict[str, Any]] = []
        if failed_item.get("category") and failed_item.get("taste"):
            search_tiers.append({
                "category": failed_item["category"],
                "taste": failed_item["taste"],
                "exclude": failed_item.get("exclude", []),
            })
        if failed_item.get("category"):
            search_tiers.append({
                "category": failed_item["category"],
                "exclude": failed_item.get("exclude", []),
            })
        if failed_item.get("taste"):
            search_tiers.append({
                "taste": failed_item["taste"],
                "exclude": failed_item.get("exclude", []),
            })
        for tier in search_tiers:
            _collect(self.query_sellable_by_slots(tier))

        # 3) 동일 품목·동일 속성 재고가 전무할 때만 Snack 상위 계열(포스틱 ↔ 아몬드 빼빼로)로 폴백
        if not alternatives and (
            failed_item.get("category") in ("봉지과자", "종이상자", "과자", "스낵")
            or failed_item.get("name") in ("포스틱", "아몬드 빼빼로", "빼빼로")
        ):
            _collect(self.query_sellable_by_slots({
                "category": "과자",
                "exclude": failed_item.get("exclude", []),
            }))

        return alternatives

    def get_containers(self) -> dict[str, dict[str, Any]]:
        """현재 동기화된 컨테이너(checkout, disposal) 정보를 반환한다."""
        query = """
        PREFIX store: <http://store.cobot.org/ontology#>
        PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>
        SELECT ?type ?valid ?dropPose ?conf
        WHERE {
            ?c rdf:type store:Container ;
               store:hasContainerType ?type ;
               store:isContainerValid ?valid ;
               store:hasDropPose3D ?dropPose ;
               store:hasConfidence ?conf .
        }
        """
        containers: dict[str, dict[str, Any]] = {}
        for row in self.graph.query(query):
            c_type = str(row.type)
            containers[c_type] = {
                "container_type": c_type,
                "valid": bool(row.valid.toPython()),
                "drop_pose_base": json.loads(str(row.dropPose)),
                "confidence": float(row.conf),
            }
        return containers

    def record_disposal(self, track_id: str, reason: str) -> None:
        """폐기 처리된 상품의 사유를 그래프와 이력에 기록한다."""
        inst_uri = STORE[f"inst_{track_id}"]
        self.graph.set((inst_uri, STORE.hasDisposalReason, Literal(reason, datatype=XSD.string)))
        self._disposal_history.append({"track_id": track_id, "reason": reason})

    def to_networkx_json(self) -> dict[str, Any]:
        """RDFLib 그래프의 인스턴스·카탈로그·컨테이너 관계를 NetworkX JSON으로 변환한다."""
        nx_graph = nx.DiGraph()

        def _short(term: Any) -> str:
            text = str(term)
            if "#" in text:
                return text.rsplit("#", 1)[-1]
            return text

        for subj in self.graph.subjects(RDF.type, STORE.CatalogProduct):
            sid = _short(subj)
            label = str(self.graph.value(subj, STORE.hasName) or sid)
            nx_graph.add_node(sid, kind="catalog", label=label)

        for subj in self.graph.subjects(RDF.type, STORE.ProductInstance):
            # OWL 2 RL에서 hasPose3D 도메인 추론으로 ShelfSlot/BufferSlot이 ProductInstance로 파생된 경우 제외
            if (subj, STORE.hasTrackId, None) not in self.graph:
                continue
            sid = _short(subj)
            name = str(self.graph.value(subj, STORE.hasName) or sid)
            status = str(self.graph.value(subj, STORE.hasStatus) or "")
            entailed = [
                cls_name for cls_name in _OWL_USER_CLASSES
                if (subj, RDF.type, STORE[cls_name]) in self.graph
            ]
            nx_graph.add_node(
                sid,
                kind="instance",
                label=f"{name} ({status})",
                status=status,
                entailed_types=entailed,
            )
            cat_uri = self.graph.value(subj, STORE.instanceOf)
            if cat_uri is not None:
                nx_graph.add_edge(sid, _short(cat_uri), relation="instanceOf")

        for subj in self.graph.subjects(RDF.type, STORE.Container):
            sid = _short(subj)
            c_type = str(self.graph.value(subj, STORE.hasContainerType) or sid)
            valid = bool((self.graph.value(subj, STORE.isContainerValid) or Literal(False)).toPython())
            nx_graph.add_node(sid, kind="container", label=c_type, valid=valid)

        graph_data = nx.node_link_data(nx_graph, edges="links")
        graph_data["disposal_history"] = list(self._disposal_history)
        graph_data["stats"] = {
            "catalog_count": sum(1 for _, d in nx_graph.nodes(data=True) if d.get("kind") == "catalog"),
            "instance_count": sum(1 for _, d in nx_graph.nodes(data=True) if d.get("kind") == "instance"),
            "container_count": sum(1 for _, d in nx_graph.nodes(data=True) if d.get("kind") == "container"),
            "owlrl_triples": len(self.graph),
        }
        return graph_data
