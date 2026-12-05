import os
from math import isfinite
from pathlib import Path

import yaml


def find_config_dir() -> Path:
    if config_dir := os.environ.get('STORE_CONFIG_DIR'):
        return Path(config_dir).expanduser().resolve()
    cwd = Path.cwd()
    for parent in (*Path(__file__).resolve().parents, cwd, *cwd.parents):
        config = parent / 'config'
        if (config / 'products_catalog.yaml').is_file():
            return config
    return Path.home() / 'store_ws' / 'config'


def _load_yaml(path: str | Path) -> dict:
    try:
        data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    except FileNotFoundError:
        return {}
    return data if isinstance(data, dict) else {}


def load_catalog_index(catalog_path: str | Path) -> dict[str, dict]:
    catalog = _load_yaml(catalog_path)
    categories = catalog.get('categories') or {}
    defaults = catalog.get('defaults') or {}
    aliases = catalog.get('aliases') or {}
    index = {}
    for key, category in categories.items():
        index[key] = dict(defaults, **category)
        index[key].setdefault('category', key)
        index[key].setdefault('yolo_class', key)

    for key, product in (catalog.get('products') or {}).items():
        info = defaults | categories.get(product.get('category'), {}) | product
        info.setdefault('yolo_class', key)
        index[key] = index[info['yolo_class']] = info
        for alias in product.get('aliases') or []:
            # 자체 키로 매핑된 작업 카테고리는 상품 별칭보다 우선합니다.
            if alias not in categories or aliases.get(alias) != alias:
                index[alias] = info
    for alias, key in aliases.items():
        if key in index:
            index.setdefault(alias, index[key])
    for key, info in list(index.items()):
        index.setdefault(key.lower(), info)
    return index


def lookup_catalog(index: dict[str, dict], yolo_cls: str) -> dict:
    cls = yolo_cls.strip()
    for key in (cls, cls.lower(), f'{cls}_front', f'{cls.lower()}_front'):
        if key in index:
            return index[key]
    return {}


def _coordinates(values, size: int) -> list[float] | None:
    if not isinstance(values, (list, tuple)) or len(values) != size:
        return None
    try:
        coords = [float(value) for value in values]
    except (TypeError, ValueError, OverflowError):
        return None
    return coords if all(map(isfinite, coords)) else None


def load_scan_pose_6d(zones_path: str | Path) -> list[float]:
    poses = _load_yaml(zones_path).get('poses') or {}
    return _coordinates(poses.get('scan_pose_cartesian'), 6) or [
        295.73, 18.08, 402.81, 60.48, -177.73, 57.51,
    ]


def load_scan_front_pose_6d(zones_path: str | Path) -> list[float]:
    poses = _load_yaml(zones_path).get('poses') or {}
    return _coordinates(poses.get('scan_front_pose_cartesian'), 6) or [
        350.0, 0.0, 220.0, 0.0, 90.0, 0.0,
    ]


def estimate_bbox_dimensions_mm(bbox_px, depth_mm, fx, fy) -> tuple[float, float]:
    x1, y1, x2, y2 = bbox_px
    width, height = x2 - x1, y2 - y1
    if not all(isfinite(value) and value > 0.0 for value in (width, height, depth_mm, fx, fy)):
        raise ValueError('경계 상자 크기, 깊이, 초점 거리는 유한한 양수여야 합니다.')
    width_mm, height_mm = width * depth_mm / fx, height * depth_mm / fy
    return min(width_mm, height_mm), max(width_mm, height_mm)


def infer_product_from_dimensions(
    short_mm: float, long_mm: float, *, view_zone: str = 'all',
    bbox_aspect_h_over_w: float | None = None,
) -> str | None:
    if not (isfinite(short_mm) and isfinite(long_mm) and 0.0 < short_mm <= long_mm):
        return None
    front = view_zone in ('shelf_front', 'front')
    bottle_size = 42.0 <= short_mm <= 85.0 and 170.0 <= long_mm <= 245.0
    if front and bottle_size:
        if bbox_aspect_h_over_w is None or bbox_aspect_h_over_w >= 1.5:
            return 'drink_standing'
        if bbox_aspect_h_over_w <= 0.67:
            return 'drink_lying'
        return None
    if short_mm >= 130.0 and long_mm >= 185.0:
        return 'postick'
    if (not front and 42.0 <= short_mm <= 74.0 and 185.0 <= long_mm <= 245.0
            and long_mm / short_mm >= 2.6):
        return 'drink_lying'
    if 68.0 <= short_mm <= 115.0 and 130.0 <= long_mm <= 190.0:
        return 'pepero_almond'
    if not front and 42.0 <= short_mm <= 85.0 and 42.0 <= long_mm <= 88.0:
        return 'drink_standing'
    return None


def infer_drink_posture(bbox_px, depth_mm, fx, fy, *, view_zone: str = 'all') -> str:
    try:
        x1, y1, x2, y2 = bbox_px
        if view_zone in ('shelf_front', 'front'):
            width, height = x2 - x1, y2 - y1
            if width > 0.0 and 0.0 < height <= 0.67 * width:
                return 'drink_lying'
            return 'drink_standing'
        short_mm, long_mm = estimate_bbox_dimensions_mm(bbox_px, depth_mm, fx, fy)
    except (TypeError, ValueError, OverflowError):
        return 'drink_standing'
    if infer_product_from_dimensions(short_mm, long_mm, view_zone=view_zone) == 'drink_lying':
        return 'drink_lying'
    return 'drink_standing'


def load_inbound_bounds(zones_path: str | Path) -> dict:
    zones = _load_yaml(zones_path).get('zones') or {}
    return zones.get('inbound_box') or {}


def load_default_containers(zones_path: str | Path) -> list[dict]:
    zones = _load_yaml(zones_path).get('zones') or {}
    containers = zones.get('containers') or {}
    defaults = {'checkout': [-69.8, -477.4, -40.0], 'disposal': [560.0, -430.0, -10.0]}
    result = []
    for name, default in defaults.items():
        values = containers.get(name)
        if isinstance(values, dict):
            values = values.get('drop_pose_base', values.get('drop_center', values.get('drop_safe')))
        pose = _coordinates(values, 3)
        if pose is None and (pose_4d := _coordinates(values, 4)):
            pose = pose_4d[:3]
        result.append(dict(container_type=name, drop_pose_base=pose or default, valid=True, confidence=1.0))
    return result
