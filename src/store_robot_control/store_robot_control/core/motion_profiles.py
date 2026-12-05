"""구역(Zone) x 상품(Product) 모션 프로파일 및 Pick/Place 분리 데이터 구조."""

from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass, field
from math import hypot
from pathlib import Path
from typing import Any

import yaml

# 구역 상수: 좌표 임계값 하드코딩을 한 곳으로 격리한다.
ZONE_INBOUND = "inbound_box"
ZONE_FLIP = "flip_zone"
ZONE_DISPLAY_1 = "display_tier_1"
ZONE_DISPLAY_2 = "display_tier_2"
ZONE_DISPLAY_3 = "display_tier_3"
ZONE_CHECKOUT = "checkout"
ZONE_DISPOSAL = "disposal"
ZONE_BUFFER = "buffer"

_DEFAULT_PROFILES: dict[str, Any] = {
    "inbound_box": {
        "surface_z_mm": -115.0,
        "products": {
            "drink_lying": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "depth_offset_mm": 45.0, "extra_depth_mm": 7.0,
                "live_floor_z_mm": -106.0, "dry_floor_z_mm": -103.0,
                "open_width_mm": 95.0, "grasp_width_mm": 47.0, "grasp_force_n": 23.0,
            },
            "drink_standing": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "min_pick_z_mm": 55.0, "cap_clearance_mm": 5.0, "extra_depth_mm": 7.0,
            },
            "pepero_almond": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "extra_depth_mm": 7.0, "layer1_min_bz_mm": -116.5,
                "stacked_depth_offset_mm": 16.5, "live_floor_z_mm": -131.5,
                "open_width_mm": 110.0, "grasp_width_mm": 76.0,
                "grasp_force_n": 5.0, "pick_grasp_force_n": 5.0,
            },
            "postick": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "extra_depth_mm": 7.0, "bite_z_mm": 16.0, "corner_drop_mm": 25.0,
                "direct_3d_depth_offset_mm": 5.0, "direct_3d_dry_floor_mm": -103.0,
                "live_floor_z_mm": -111.0,
            },
            "product_back": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "extra_depth_mm": 7.0, "stacked_depth_offset_mm": 16.5,
            },
        },
    },
    "flip_zone": {
        "surface_z_mm": -1.0,
        "products": {
            "drink_lying": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "depth_offset_mm": 45.0, "live_floor_z_mm": 4.0, "place_z_mm": 5.0,
                "open_width_mm": 95.0, "grasp_width_mm": 47.0, "grasp_force_n": 23.0,
            },
            "drink_standing": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "lay_down_place_offset_mm": 160.0,
            },
            "postick": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "live_pick_base_z_mm": 1.0, "bite_z_mm": 4.0, "live_floor_z_mm": 1.0,
                "same_plane_place_offset_mm": 5.0,
                "live_place_max_offset_mm": 60.0, "dry_place_max_offset_mm": 55.0,
            },
            "pepero_almond": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "live_pick_base_z_mm": -14.0, "live_floor_z_mm": -14.0,
                "low_box_place_min_z_mm": 2.0,
            },
            "product_back": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "live_floor_z_mm": 3.0, "low_box_place_min_z_mm": 2.0,
            },
            "paper_box": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "live_floor_z_mm": 3.0, "low_box_place_min_z_mm": 2.0,
            },
        },
    },
    "display_tier_1": {
        "surface_z_mm": -1.0,
        "products": {
            "postick": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "live_pick_base_z_mm": 1.0, "dry_pick_base_z_mm": 15.0,
                "live_pick_corner_xy": [56.0, -98.0], "dry_pick_corner_xy": [55.0, -85.0],
                "bite_z_mm": 4.0, "live_floor_z_mm": 1.0,
                "live_place_max_offset_mm": 55.0, "dry_place_max_offset_mm": 80.0,
            },
            "pepero_almond": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "live_floor_z_mm": -14.0,
            },
            "default": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "live_floor_z_mm": 3.0,
            },
        },
    },
    "display_tier_2": {
        "surface_z_mm": 105.0,
        "products": {
            "drink": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "pick_fixed_z_mm": 111.0, "depth_offset_mm": 45.0,
                "live_floor_z_mm": 111.0, "place_z_mm": 112.0, "place_max_x_mm": 630.0,
                "pull_min_x_mm": 575.0, "pull_max_x_mm": 640.0, "pull_offset_mm": 20.0,
                "open_width_mm": 80.0, "grasp_width_mm": 35.0, "grasp_force_n": 40.0,
            },
            "default": {"z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0},
        },
    },
    "display_tier_3": {
        "surface_z_mm": 184.0,
        "products": {
            "pepero_almond": {
                "z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0,
                "live_pick_base_z_mm": 174.0, "dry_pick_min_z_mm": 168.3,
            },
            "default": {"z_bias_mm": 0.0, "pick_z_offset_mm": 0.0, "place_z_offset_mm": 0.0},
        },
    },
    "checkout": {
        "surface_z_mm": -115.0,
        "products": {
            "drink_lying": {
                "z_bias_mm": 0.0, "place_z_offset_mm": 0.0, "deep_place_z_mm": -90.0,
            },
            "default": {"z_bias_mm": 0.0, "place_z_offset_mm": 0.0},
        },
    },
    "disposal": {
        "surface_z_mm": -115.0,
        "products": {
            "drink_tier2": {
                "z_bias_mm": 0.0, "place_z_offset_mm": 0.0, "drop_offset_mm": 75.0,
            },
            "default": {"z_bias_mm": 0.0, "place_z_offset_mm": 0.0},
        },
    },
}


class ZoneProfileRegistry:
    """(구역, 상품)별 모션·높이 보정 테이블을 보관하고 독립 조회를 제공한다."""

    def __init__(self, source: Path | dict | None = None):
        data = deepcopy(_DEFAULT_PROFILES)
        loaded: dict[str, Any] = {}
        if isinstance(source, dict):
            loaded = source
        elif isinstance(source, Path) and source.is_file():
            raw = yaml.safe_load(source.read_text(encoding="utf-8")) or {}
            loaded = raw.get("zones") if isinstance(raw.get("zones"), dict) else raw
        for zone_name, zone_cfg in (loaded or {}).items():
            if not isinstance(zone_cfg, dict):
                continue
            dst_zone = data.setdefault(zone_name, {"products": {}})
            if "surface_z_mm" in zone_cfg:
                dst_zone["surface_z_mm"] = float(zone_cfg["surface_z_mm"])
            dst_products = dst_zone.setdefault("products", {})
            for prod_name, prod_cfg in (zone_cfg.get("products") or {}).items():
                if isinstance(prod_cfg, dict):
                    merged = dict(dst_products.get(prod_name) or {})
                    merged.update(prod_cfg)
                    dst_products[prod_name] = merged
        self._zones = data

    def get(self, zone: str, product: str) -> dict[str, Any]:
        """지정한 (구역, 상품) 프로파일 사전을 반환한다. 없으면 default 폴백."""
        zone_cfg = self._zones.get(zone) or {}
        products = zone_cfg.get("products") or {}
        if product in products:
            return dict(products[product])
        if product in ("drink", "drink_lying", "drink_standing"):
            for alt in ("drink", "drink_lying", "drink_standing"):
                if alt in products:
                    return dict(products[alt])
        return dict(products.get("default") or {})

    def z_bias(self, zone: str, product: str) -> float:
        """해당 (구역, 상품)의 Pick과 Place에 공통 적용할 z_bias_mm."""
        return float(self.get(zone, product).get("z_bias_mm", 0.0))

    def pick_z_delta(self, zone: str, product: str) -> float:
        """해당 (구역, 상품)의 Pick 최종 Z 증분(공통 z_bias_mm + pick_z_offset_mm)."""
        cfg = self.get(zone, product)
        return float(cfg.get("z_bias_mm", 0.0)) + float(cfg.get("pick_z_offset_mm", 0.0))

    def place_z_delta(self, zone: str, product: str) -> float:
        """해당 (구역, 상품)의 Place 최종 Z 증분(공통 z_bias_mm + place_z_offset_mm)."""
        cfg = self.get(zone, product)
        return float(cfg.get("z_bias_mm", 0.0)) + float(cfg.get("place_z_offset_mm", 0.0))


def classify_pick_zone(
    target_xy_z: list[float] | tuple[float, ...],
    *,
    is_live_flip_scan: bool = False,
    flip_zone: list[float] | tuple[float, ...] | None = None,
) -> str:
    """소스 좌표와 스캔 컨텍스트로 Pick 구역을 식별한다."""
    x, y, z = float(target_xy_z[0]), float(target_xy_z[1]), float(target_xy_z[2])
    if y < -335.0:
        return ZONE_INBOUND
    if is_live_flip_scan:
        return ZONE_FLIP
    if x >= 500.0 and -220.0 <= y <= 90.0 and z >= 115.0:
        return ZONE_DISPLAY_2
    if y > 100.0 and z >= 120.0:
        return ZONE_DISPLAY_3
    if flip_zone is not None and len(flip_zone) >= 2 and hypot(x - float(flip_zone[0]), y - float(flip_zone[1])) <= 120.0 and z < 100.0:
        return ZONE_FLIP
    if x >= 350.0 and -260.0 <= y <= 90.0 and z < 100.0:
        return ZONE_DISPLAY_1
    return ZONE_FLIP if z < 100.0 else ZONE_DISPLAY_2


def classify_place_zone(
    dest_xy_z: list[float] | tuple[float, ...],
    *,
    flip_zone: list[float] | tuple[float, ...] | None = None,
) -> str:
    """목적지 좌표로 Place 구역을 식별한다."""
    x, y, z = float(dest_xy_z[0]), float(dest_xy_z[1]), float(dest_xy_z[2])
    if x >= 450.0 and y <= -340.0:
        return ZONE_DISPOSAL
    if x <= 20.0 and y <= -335.0:
        return ZONE_CHECKOUT
    if y < -335.0:
        return ZONE_INBOUND
    if flip_zone is not None and len(flip_zone) >= 2:
        fx, fy = float(flip_zone[0]), float(flip_zone[1])
        if z <= 25.0 and -130.0 <= (x - fx) <= 140.0 and -165.0 <= (y - fy) <= 140.0 and x < 350.0:
            return ZONE_FLIP
    if y > 100.0 and z >= 120.0:
        return ZONE_DISPLAY_3
    if x >= 500.0 and -220.0 <= y <= 90.0 and z >= 50.0:
        return ZONE_DISPLAY_2
    if x >= 350.0 and -260.0 <= y <= 90.0 and z <= 30.0:
        return ZONE_DISPLAY_1
    if z >= 50.0:
        return ZONE_DISPLAY_2
    return ZONE_DISPLAY_1


@dataclass
class PickPlan:
    """Pick 단계에서 확정된 독립 실행 계획."""

    zone: str
    pose_4d: list[float]
    raw_source_z: float
    lying_inbound_drink: bool = False
    standing_drink_pick: bool = False
    flip_lying_drink_pick: bool = False
    tier2_lying_drink: bool = False
    tier2_pull_pick: bool = False
    tier2_pull_dx: float = 0.0
    tier2_raw_x: float = 0.0
    directed_package: bool = False
    direct_3d_postick: bool = False
    chosen_postick_corner: tuple[float, float, float] | None = None
    corner_flipped: bool = False


@dataclass
class PlacePlan:
    """Place 단계에서 확정된 독립 실행 계획."""

    zone: str
    pose_4d: list[float]
    dest_base_z: float
    is_disposal_drop: bool = False
    is_checkout_drop: bool = False
    is_container_drop: bool = False
    lay_down: bool = False
    flip_lying_drink_place: bool = False
    same_plane_flip_postick: bool = False
    flip_low_box_place: bool = False
    tier2_drink_place: bool = False
    soft_flip_place: bool = False
    slow_drink_place: bool = False
    extra_meta: dict[str, Any] = field(default_factory=dict)
