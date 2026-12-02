from datetime import date
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from store_vision.core.catalog_utils import (
    estimate_bbox_dimensions_mm,
    find_config_dir,
    infer_drink_posture,
    infer_product_from_dimensions,
    load_catalog_index,
    load_default_containers,
    load_scan_front_pose_6d,
    load_scan_pose_6d,
    lookup_catalog,
)
from store_vision.core.coordinate_math import (
    camera_to_base_3d,
    compute_grasp_z,
    normalize_rz_360_deg,
    normalize_rz_deg,
    pixel_to_camera_3d,
    pose_6d_to_matrix,
)
from store_vision.core.depth_layer import assign_depth_layers
from store_vision.core.vision_vlm import (
    VlmInspector,
    crop_roi_bgr,
    is_expired,
    parse_expiration_date,
    resolve_vlm_status,
)


CONFIG = Path(__file__).resolve().parents[3] / 'config'
TODAY = date(2026, 11, 26)


def test_pose_identity():
    result = pose_6d_to_matrix([0] * 6)
    assert result.dtype == np.float64
    np.testing.assert_array_equal(result, np.eye(4))


def test_pose_top_down():
    result = pose_6d_to_matrix([100, 200, 300, 0, 180, 0])
    np.testing.assert_allclose(result, [
        [-1, 0, 0, 100],
        [0, 1, 0, 200],
        [0, 0, -1, 300],
        [0, 0, 0, 1],
    ], atol=1e-12)


def test_pose_intrinsic_zyz():
    a, b, c = np.deg2rad([37, -52, 113])
    ra = [[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]
    rb = [[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]]
    rc = [[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]]
    result = pose_6d_to_matrix([14, -27, 76, 37, -52, 113])
    np.testing.assert_allclose(result[:3, :3], np.asarray(ra) @ rb @ rc)
    np.testing.assert_array_equal(result[:3, 3], [14, -27, 76])
    np.testing.assert_array_equal(result[3], [0, 0, 0, 1])


@pytest.mark.parametrize('pose', [[0] * 5, [0] * 7, [0] * 5 + [np.nan], [0] * 5 + [np.inf]])
def test_pose_invalid(pose):
    with pytest.raises(ValueError):
        pose_6d_to_matrix(pose)


def test_pixel_to_camera_and_base():
    point = pixel_to_camera_3d(350, 220, 400, fx=600, fy=400, cx=320, cy=240)
    np.testing.assert_allclose(point, [20, -20, 400, 1])
    np.testing.assert_allclose(camera_to_base_3d(point, np.eye(4), np.eye(4)), [20, -20, 400])
    base = pose_6d_to_matrix([100, 200, 500, 0, 180, 0])
    camera = pose_6d_to_matrix([5, 6, 7, 0, 0, 0])
    np.testing.assert_allclose(camera_to_base_3d(point, base, camera), [75, 186, 93])


def test_pixel_to_camera_requires_positive_depth():
    with pytest.raises(ValueError):
        pixel_to_camera_3d(320, 240, 0, 600, 600, 320, 240)


@pytest.mark.parametrize(('angle', 'expected'), [
    (0, 0), (90, 90), (-90, 90), (270, 90), (-270, 90), (100, -80), (-100, 80),
    (751.5, 31.5), (-89.999, -89.999),
])
def test_normalize_rz(angle, expected):
    assert normalize_rz_deg(angle) == pytest.approx(expected)


@pytest.mark.parametrize(('angle', 'expected'), [
    (-180.0, 180.0), (180.0, 180.0), (270.0, -90.0), (-270.0, 90.0), (725.0, 5.0),
])
def test_normalize_rz_360(angle, expected):
    assert normalize_rz_360_deg(angle) == pytest.approx(expected)


def test_compute_grasp_z_clamp():
    assert compute_grasp_z(50.0, 12.0, z_min_mm=15.0) == 38.0
    assert compute_grasp_z(20.0, 15.0, z_min_mm=15.0) == 15.0


@pytest.mark.parametrize(('depths', 'expected'), [
    ([325, 350, 342], [1, 1, 1]),
    ([350], [1]),
    ([300, 350, 325, 324.9], [2, 1, 1, 2]),
    ([0, -1, np.nan, np.inf, 350], [1, 1, 1, 1, 1]),
    ([0, -1], [1, 1]),
    ([], []),
])
def test_assign_depth_layers(depths, expected):
    detections = [{'depth_mm': depth} for depth in depths]
    assert [row['depth_layer'] for row in assign_depth_layers(detections)] == expected
    assert all('depth_layer' not in row for row in detections)


@pytest.mark.parametrize('raw', ['2026.11.26', '26.11.26', '2026-11-26', ' 2026/11/26 '])
def test_parse_expiration_date(raw):
    assert parse_expiration_date(raw) == TODAY


@pytest.mark.parametrize('raw', ['', 'unreadable', '2026.02.29', '2026.11/26', '2026.13.01'])
def test_invalid_expiration_date(raw):
    assert parse_expiration_date(raw) is None


def test_expiration_check():
    assert is_expired('2026.11.20', today=TODAY) is True
    assert is_expired('2026.11.26', today=TODAY) is False
    assert is_expired('2026.12.01', today=TODAY) is False
    assert is_expired('unreadable', today=TODAY) is None


def _make_mock_openai_client(responses_by_product: dict[str, str | Exception]):
    """Build a minimal mock OpenAI client keyed by product_name in prompt text."""

    class _Completions:
        def create(self, **kwargs):
            user_content = kwargs['messages'][1]['content']
            prompt_text = user_content[0]['text']
            for key, val in responses_by_product.items():
                if key in prompt_text:
                    if isinstance(val, Exception):
                        raise val
                    return SimpleNamespace(
                        choices=[SimpleNamespace(message=SimpleNamespace(content=val))]
                    )
            return SimpleNamespace(
                choices=[
                    SimpleNamespace(
                        message=SimpleNamespace(
                            content='{"expiration_raw": "2026.12.31", "is_contaminated": false, "contamination_reason": ""}'
                        )
                    )
                ]
            )

    return SimpleNamespace(chat=SimpleNamespace(completions=_Completions()))


def test_crop_roi_bgr_clamping_and_invalid():
    frame = np.zeros((100, 120, 3), dtype=np.uint8)
    crop = crop_roi_bgr(frame, [10, 20, 50, 60], pad_ratio=0.1)
    assert crop.shape == (48, 48, 3)

    clamped = crop_roi_bgr(frame, [-10, -5, 130, 110], pad_ratio=0.05)
    assert clamped.shape == (100, 120, 3)

    empty = crop_roi_bgr(frame, [50, 50, 50, 80])
    assert empty.size == 0


def test_resolve_vlm_status_priority():
    assert resolve_vlm_status(True, '2026.11.01', True, 'marker', today=TODAY) == (
        'NeedsReorientation',
        '',
    )
    assert resolve_vlm_status(False, '2026.11.01', False, '', 'vlm_timeout', today=TODAY) == (
        'Unjudgeable',
        'vlm_timeout',
    )
    assert resolve_vlm_status(False, '2026.12.10', True, 'black_marker_stain', today=TODAY) == (
        'MarkerContaminated',
        'black_marker_stain',
    )
    assert resolve_vlm_status(False, '2026.11.20', False, '', today=TODAY) == (
        'Expired',
        'expired:2026.11.20',
    )
    assert resolve_vlm_status(False, '', False, '', today=TODAY) == (
        'Unreadable',
        'unreadable_expiration',
    )
    assert resolve_vlm_status(False, '2026.12.10', False, '', today=TODAY) == ('Normal', '')


def test_vlm_inspector_parallel_batch():
    client = _make_mock_openai_client(
        {
            'pepero': json.dumps(
                {
                    'expiration_raw': '2026.12.15',
                    'is_contaminated': False,
                    'contamination_reason': '',
                }
            ),
            'drink': '```json\n{"expiration_raw": "2026.11.01", "is_contaminated": false, "contamination_reason": ""}\n```',
            'postick': json.dumps(
                {
                    'expiration_raw': '2026.12.20',
                    'is_contaminated': True,
                    'contamination_reason': 'black_marker_stain',
                }
            ),
            'broken': RuntimeError('network down'),
        }
    )
    inspector = VlmInspector(client=client)
    roi = np.full((64, 64, 3), 200, dtype=np.uint8)
    results = inspector.inspect_batch_parallel(
        [
            (0, roi, 'pepero'),
            (1, roi, 'drink'),
            (2, roi, 'postick'),
            (3, roi, 'broken'),
        ],
        max_workers=4,
        today=TODAY,
    )
    assert results[0].status == 'Normal'
    assert results[0].expiration_raw == '2026.12.15'
    assert results[1].status == 'Expired'
    assert results[1].disposal_reason == 'expired:2026.11.01'
    assert results[2].status == 'MarkerContaminated'
    assert results[2].disposal_reason == 'black_marker_stain'
    assert results[3].status == 'Unjudgeable'
    assert 'RuntimeError' in results[3].disposal_reason


def test_perception_node_scan_split_stages():
    from threading import Lock

    from store_interfaces.srv import ScanWorkspace
    from store_vision.nodes.perception_node import PerceptionNode

    call_count = {'n': 0}

    class _CountingClient:
        def __init__(self):
            self.chat = SimpleNamespace(completions=self)

        def create(self, **kwargs):
            _ = kwargs
            call_count['n'] += 1
            return SimpleNamespace(
                choices=[
                    SimpleNamespace(
                        message=SimpleNamespace(
                            content=json.dumps(
                                {
                                    'expiration_raw': '2025.01.01',
                                    'is_contaminated': True,
                                    'contamination_reason': 'black_marker_stain',
                                }
                            )
                        )
                    )
                ]
            )

    debug_msgs = []
    node = SimpleNamespace(
        _lock=Lock(),
        _latest_color=None,
        _latest_depth=np.full((480, 640), 400, dtype=np.uint16),
        _latest_detections=[
            {
                'class_name': 'pepero_almond_front',
                'is_backside': False,
                'conf': 0.95,
                'bbox_px': [100, 100, 200, 220],
                'yaw_deg': 12.5,
            },
            {
                'class_name': 'product_back',
                'is_backside': True,
                'conf': 0.91,
                'bbox_px': [300, 100, 400, 220],
                'yaw_deg': -5.0,
            },
        ],
        _intrinsics=(500.0, 500.0, 320.0, 240.0),
        _has_camera_info=True,
        _containers=[],
        _catalog=load_catalog_index(CONFIG / 'products_catalog.yaml'),
        _layer_gap_mm=25.0,
        _t_gripper2camera=np.eye(4),
        _scan_transform=np.eye(4),
        _scan_front_transform=np.eye(4),
        _pose_client=None,
        _vlm_enabled=True,
        _vlm_max_workers=4,
        _vlm_roi_pad_ratio=0.05,
        vlm_inspector=VlmInspector(client=_CountingClient()),
        vlm_debug_pub=SimpleNamespace(publish=debug_msgs.append),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
    )
    node._base_to_gripper = lambda zone: PerceptionNode._base_to_gripper(node, zone)
    node._refine_pose_from_depth_silhouette = PerceptionNode._refine_pose_from_depth_silhouette
    node._inspect_products = lambda products, color, front_indices: PerceptionNode._inspect_products(
        node, products, color, front_indices
    )

    # Stage 1: run_vlm_inspection=False -> no VLM calls
    req1 = ScanWorkspace.Request(zone='inspect', run_vlm_inspection=False)
    res1 = PerceptionNode.handle_scan(node, req1, ScanWorkspace.Response())
    assert res1.success is True
    assert call_count['n'] == 0
    assert [p.status for p in res1.products] == ['Normal', 'NeedsReorientation']

    # Stage 2 without color frame -> Unjudgeable for front product
    req2 = ScanWorkspace.Request(zone='inspect', run_vlm_inspection=True)
    res2 = PerceptionNode.handle_scan(node, req2, ScanWorkspace.Response())
    assert res2.success is True
    assert [p.status for p in res2.products] == ['Unjudgeable', 'NeedsReorientation']

    # Stage 2 with color frame -> VLM runs ONLY for front-side product + debug topic published
    node._latest_color = np.full((480, 640, 3), 180, dtype=np.uint8)
    res3 = PerceptionNode.handle_scan(node, req2, ScanWorkspace.Response())
    assert res3.success is True
    assert call_count['n'] == 1
    assert res3.products[0].status == 'MarkerContaminated'
    assert res3.products[0].expiration_raw == '2025.01.01'
    assert res3.products[1].status == 'NeedsReorientation'
    assert len(debug_msgs) == 1


@pytest.mark.parametrize(('key', 'canonical', 'category', 'width'), [
    ('pepero_almond_front', 'pepero_almond_front', 'paper_box', 84.0),
    ('pepero', 'pepero_almond_front', 'paper_box', 84.0),
    ('PEPERO', 'pepero_almond_front', 'paper_box', 84.0),
    ('postick_front', 'postick_front', 'snack_bag', 0.0),
    ('drink_front', 'drink_front', 'bottle', 20.0),
    ('product_back', 'product_back', 'product_back', 40.0),
    ('ciga', 'ciga', 'ciga', 57.0),
    ('cigarette_mock', 'ciga', 'ciga', 57.0),
])
def test_real_catalog(key, canonical, category, width):
    item = lookup_catalog(load_catalog_index(CONFIG / 'products_catalog.yaml'), key)
    assert item['yolo_class'] == canonical
    assert item['category'] == category
    assert item['grasp_width_mm'] == width
    assert item.get('name') or item.get('display_name')


def test_catalog_front_fallback_and_unknown():
    index = {'sample_front': {'name': '상품'}}
    assert lookup_catalog(index, 'SAMPLE') == {'name': '상품'}
    assert lookup_catalog(index, 'unknown') == {}


def test_config_directory(monkeypatch, tmp_path):
    monkeypatch.delenv('STORE_CONFIG_DIR', raising=False)
    assert find_config_dir() == CONFIG
    monkeypatch.setenv('STORE_CONFIG_DIR', str(tmp_path))
    assert find_config_dir() == tmp_path


def test_real_workspace_zones():
    zones = CONFIG / 'workspace_zones.yaml'
    assert load_scan_pose_6d(zones) == pytest.approx(
        [331.202362, 17.502460, 489.169159, 178.385834, -160.021973, -91.133484],
    )
    assert load_default_containers(zones) == [
        dict(container_type='checkout', drop_pose_base=[-69.8, -477.4, -40.0], valid=True, confidence=1.0),
        dict(container_type='disposal', drop_pose_base=[520.0, -430.0, -10.0], valid=True, confidence=1.0),
    ]


def test_workspace_overrides_and_missing_file(tmp_path):
    zones = tmp_path / 'zones.yaml'
    assert load_scan_pose_6d(zones) == [295.73, 18.08, 402.81, 60.48, -177.73, 57.51]
    zones.write_text(
        'poses:\n  scan_pose_cartesian: [1, 2, 3, 4, 5, 6]\n'
        'zones:\n  containers:\n    checkout: {drop_center: [10, 20, 30, 40]}\n'
        '    disposal: [11, 22, 33]\n',
    )
    assert load_scan_pose_6d(zones) == [1, 2, 3, 4, 5, 6]
    assert [entry['drop_pose_base'] for entry in load_default_containers(zones)] == [
        [10, 20, 30], [11, 22, 33],
    ]


def test_camera_yaw_to_base_rz_and_se3_validation():
    from pathlib import Path
    from store_vision.core.coordinate_math import (
        camera_yaw_to_base_rz,
        is_valid_se3_matrix,
        pose_6d_to_matrix,
    )

    assert is_valid_se3_matrix(np.eye(4)) is True
    assert is_valid_se3_matrix(np.zeros((4, 4))) is False
    real_cal = Path(__file__).resolve().parents[3] / 'config' / 'calibration' / 'T_gripper2camera.npy'
    if real_cal.exists():
        assert is_valid_se3_matrix(np.load(real_cal)) is True

    # 90도 Z 회전된 카메라에서 이미지 0도 축은 베이스 90도 축이 됩니다.
    t_b2g = pose_6d_to_matrix([0.0, 0.0, 400.0, 90.0, 0.0, 0.0])
    assert camera_yaw_to_base_rz(0.0, t_b2g, np.eye(4)) == 90.0
    assert camera_yaw_to_base_rz(15.0, np.eye(4), np.eye(4)) == 15.0
    assert camera_yaw_to_base_rz(0.0, t_b2g, np.eye(4), directed=True) == 90.0
    assert camera_yaw_to_base_rz(180.0, t_b2g, np.eye(4), directed=True) == -90.0
    assert camera_yaw_to_base_rz(-179.999, np.eye(4), np.eye(4), directed=True) == 180.0


def test_assign_depth_layers_side_by_side_vs_stacked():
    # 키가 다른 단품이 옆에 나란히 놓여 있을 때(XY 거리 250mm > 120mm)는 둘 다 1층
    side_by_side = [
        {'id': 'bottle', 'depth_mm': 220.0, 'xy': (300.0, 0.0)},
        {'id': 'pepero', 'depth_mm': 400.0, 'xy': (300.0, 250.0)},
    ]
    res = assign_depth_layers(side_by_side, layer_gap_mm=25.0)
    assert [r['depth_layer'] for r in res] == [1, 1]

    # 인접 위치(XY 거리 20mm <= 120mm)에 쌓여 있을 때는 위가 2층, 아래가 1층
    stacked = [
        {'id': 'top', 'depth_mm': 300.0, 'xy': (200.0, -450.0)},
        {'id': 'bottom', 'depth_mm': 350.0, 'xy': (210.0, -460.0)},
    ]
    res2 = assign_depth_layers(stacked, layer_gap_mm=25.0)
    assert [r['depth_layer'] for r in res2] == [2, 1]

def test_bbox_dimensions_use_both_focal_lengths():
    assert estimate_bbox_dimensions_mm([10, 20, 73, 124], 500, 500, 250) == (63, 208)
    with pytest.raises(ValueError):
        estimate_bbox_dimensions_mm([0, 0, 63, 208], 0, 500, 250)


@pytest.mark.parametrize("short, long, zone, aspect, expected", [
    (88, 162, 'all', None, 'pepero_almond'),
    (180, 235, 'all', None, 'postick'),
    (63, 208, 'all', 3.3, 'drink_lying'),
    (63, 63, 'all', 1.0, 'drink_standing'),
    (63, 208, 'shelf_front', 3.3, 'drink_standing'),
    (63, 208, 'front', 0.3, 'drink_lying'),
    (63, 208, 'front', 1.0, None),
    (30, 100, 'all', 0.3, None),
])
def test_size_inference(short, long, zone, aspect, expected):
    assert infer_product_from_dimensions(short, long, view_zone=zone, bbox_aspect_h_over_w=aspect) == expected


def test_drink_posture_by_view_zone():
    vertical = [0, 0, 63, 208]
    assert infer_drink_posture(vertical, 500, 500, 500) == 'drink_lying'
    assert infer_drink_posture(vertical, 500, 500, 500, view_zone='front') == 'drink_standing'
    assert infer_drink_posture([0, 0, 208, 63], 500, 500, 500, view_zone='shelf_front') == 'drink_lying'
    assert infer_drink_posture([0, 0, 63, 63], 500, 500, 500) == 'drink_standing'
    assert infer_drink_posture(vertical, 0, 500, 500) == 'drink_standing'


def test_scan_front_pose_loader_and_fallback(tmp_path):
    zones = tmp_path / 'zones.yaml'
    placeholder = [350, 0, 220, 0, 90, 0]
    assert load_scan_front_pose_6d(zones) == placeholder
    assert load_scan_front_pose_6d(CONFIG / 'workspace_zones.yaml') == placeholder
    zones.write_text('poses:\n  scan_front_pose_cartesian: [1, 2, 3, 4, 90, 6]\n')
    assert load_scan_front_pose_6d(zones) == [1, 2, 3, 4, 90, 6]


@pytest.mark.parametrize('name, confidence, enabled, stopped', [
    ('vest', 0.70, True, True),
    ('fluorescent_vest', 0.90, True, True),
    ('vest', 0.69, True, False),
    ('vest', 'NaN', True, False),
    ('vest', None, True, False),
    ('vest', 0.90, False, False),
    ('drink_front', 0.99, True, False),
])
def test_d435i_vest_estop_on_yolo(name, confidence, enabled, stopped):
    import json
    from threading import Lock

    from store_vision.nodes.perception_node import PerceptionNode

    messages = []
    detections = [{'class_name': name, 'conf': confidence}]
    node = SimpleNamespace(
        _lock=Lock(), _d435i_vest_estop_enabled=enabled, _d435i_vest_conf_threshold=0.70,
        _estop_pub=SimpleNamespace(publish=messages.append),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
    )
    PerceptionNode.on_yolo(node, SimpleNamespace(data=json.dumps({'detections': detections})))
    assert [message.data for message in messages] == ([True] if stopped else [])
    assert node._latest_detections == detections

@pytest.mark.parametrize('zone, name, bbox, backside, expected, width', [
    ('all', 'product_back', [10, 10, 98, 172], True, 'pepero_almond', 84.0),
    ('all', 'unknown', [10, 10, 190, 245], True, 'postick', 0.0),
    ('all', 'product_back', [10, 10, 73, 218], True, 'drink_lying', 0.0),
    ('all', 'product_back', [10, 10, 40, 110], True, 'product_back', 40.0),
    ('front', 'product_back', [10, 10, 73, 218], True, 'drink_standing', 20.0),
    ('shelf_front', 'drink', [10, 10, 218, 73], False, 'drink_lying', 0.0),
    ('all', 'drink_front', [10, 10, 73, 73], False, 'drink_standing', 20.0),
])
def test_scan_detection_classification_and_reference(zone, name, bbox, backside, expected, width):
    from threading import Lock

    from store_interfaces.srv import ScanWorkspace

    from store_vision.nodes.perception_node import PerceptionNode

    top = np.eye(4)
    front = np.eye(4)
    front[0, 3] = 350.0
    node = SimpleNamespace(
        _lock=Lock(), _latest_color=None, _latest_depth=np.full((250, 250), 500),
        _latest_detections=[{'class_name': name, 'bbox_px': bbox, 'is_backside': backside}],
        _intrinsics=(500.0, 500.0, 0.0, 0.0), _has_camera_info=True, _containers=[],
        _catalog=load_catalog_index(CONFIG / 'products_catalog.yaml'), _layer_gap_mm=25.0,
        _t_gripper2camera=np.eye(4), _scan_transform=top, _scan_front_transform=front,
        _pose_client=None,
    )
    node._base_to_gripper = lambda zone: PerceptionNode._base_to_gripper(node, zone)
    request = ScanWorkspace.Request(zone=zone)
    result = PerceptionNode.handle_scan(node, request, ScanWorkspace.Response())
    assert result.success
    product, = result.products
    assert product.product_name == expected
    assert product.grasp_width_mm == width
    assert product.yolo_class == ('product_back' if backside else 'drink_front')
    assert product.is_backside == backside
    assert product.status == ('NeedsReorientation' if backside else 'Normal')
    offset = 350.0 if zone in ('front', 'shelf_front') else 0.0
    assert product.pose_3d_base[0] == (bbox[0] + bbox[2]) / 2.0 + offset


@pytest.mark.parametrize(('zone', 'yolo_class', 'mode'), [
    ('inbound', 'drink_front', 'bottle'),
    ('inbound_trial', 'drink_front', 'bottle'),
    ('inbound', 'postick', 'postick'),
    ('inbound_trial', 'postick_front', 'postick'),
    ('inbound', 'pepero_almond', 'pepero'),
    ('inbound_trial', 'pepero_almond_front', 'pepero'),
    ('flip_zone', 'drink_front', None),
    ('display', 'drink_front', None),
])
def test_scan_uses_fresh_matched_depth_and_scan_pose(zone, yolo_class, mode):
    from threading import Lock
    from unittest.mock import Mock

    from store_interfaces.srv import ScanWorkspace

    from store_vision.nodes.perception_node import PerceptionNode

    bbox = [2, 2, 8, 8]
    matched_depth = np.full((10, 10), 500)
    node = SimpleNamespace(
        _lock=Lock(), _latest_color=None, _latest_depth=np.full((10, 10), 700),
        _latest_detections=[{'class_name': yolo_class, 'bbox_px': bbox}],
        _intrinsics=(500.0, 500.0, 0.0, 0.0), _has_camera_info=True, _containers=[],
        _catalog={}, _layer_gap_mm=25.0, _t_gripper2camera=np.eye(4),
        _detection_stamp_ns=200, _depth_frames=[(99, matched_depth), (200, matched_depth)],
        _frame_ready=SimpleNamespace(wait_for=lambda predicate, timeout: predicate()),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100)),
        _pose_client=None, _scan_transform=np.eye(4),
        _refine_pose_from_depth_silhouette=Mock(return_value=(6.0, 7.0, -90.0)),
    )
    node._base_to_gripper = lambda zone: PerceptionNode._base_to_gripper(node, zone)
    request = ScanWorkspace.Request(zone=zone)
    unavailable = PerceptionNode.handle_scan(node, request, ScanWorkspace.Response())
    if zone == 'display':
        assert unavailable.success  # 실시간 자세가 없으면 교시된 scan_pose를 사용한다.
        node._detection_stamp_ns = 99
        stale = PerceptionNode.handle_scan(node, request, ScanWorkspace.Response())
        assert stale.error_code == 'NO_FRESH_SCAN_FRAMES'
        node._detection_stamp_ns = 200
    else:
        assert unavailable.error_code == 'NO_LIVE_ROBOT_POSE'

    node._base_to_gripper = Mock(return_value=np.eye(4))
    result = PerceptionNode.handle_scan(node, request, ScanWorkspace.Response())
    assert result.success
    product, = result.products
    node._base_to_gripper.assert_called_once_with(zone)
    if zone == 'flip_zone':
        assert list(product.pose_3d_base[:3]) == pytest.approx([5.0, 5.0, 500.0])
        node._refine_pose_from_depth_silhouette.assert_not_called()
    else:
        assert list(product.pose_3d_base) == pytest.approx([6.0, 7.0, 500.0, 90.0 if zone == 'display' else -90.0])
        refine = node._refine_pose_from_depth_silhouette
        assert refine.call_count == (2 if zone == 'display' else 1)
        args, kwargs = refine.call_args
        np.testing.assert_array_equal(args[0], matched_depth)
        assert args[1:] == (bbox, 500.0, 5.0, 5.0, 0.0)
        assert kwargs == {'color': None, 'mode': mode, 'fx': 500.0, 'out_meta': {}}


@pytest.mark.parametrize('body_on_right', [True, False])
def test_inbound_bottle_silhouette_shifts_pick_toward_square_body(body_on_right):
    from store_vision.nodes.perception_node import PerceptionNode

    depth = np.full((120, 180), 550.0, dtype=np.float32)
    depth[50:70, 30:90] = 500.0
    depth[40:80, 90:150] = 500.0
    if not body_on_right:
        depth = depth[:, ::-1].copy()

    bbox = [30, 40, 150, 80]
    cx, cy, _ = PerceptionNode._refine_pose_from_depth_silhouette(
        depth, bbox, 500.0, 90.0, 60.0, 0.0,
    )
    u, v, yaw = PerceptionNode._refine_pose_from_depth_silhouette(
        depth, bbox, 500.0, 90.0, 60.0, 0.0, bottle_fx=500.0,
    )
    assert u - cx == pytest.approx(28.0 if body_on_right else -28.0)
    assert v - cy == pytest.approx(0.0)
    assert yaw == pytest.approx(90.0 if body_on_right else -90.0)


@pytest.mark.parametrize("body_on_right", [True, False])
def test_inbound_bottle_outer_slice_prefers_body_over_long_neck(body_on_right):
    from store_vision.nodes.perception_node import PerceptionNode

    depth = np.full((120, 201), 550.0, dtype=np.float32)
    depth[45:76, 20:101] = 500.0
    depth[56:65, 101:126] = 500.0
    depth[41:80, 126:181] = 500.0
    if not body_on_right:
        depth = depth[:, ::-1].copy()

    args = (depth, [20, 41, 181, 80], 500.0, 100.0, 60.0, 0.0)
    cx, cy, _ = PerceptionNode._refine_pose_from_depth_silhouette(*args)
    u, v, yaw = PerceptionNode._refine_pose_from_depth_silhouette(*args, bottle_fx=500.0)

    assert u - cx == pytest.approx(28.0 if body_on_right else -28.0)
    assert v - cy == pytest.approx(0.0)
    assert yaw == pytest.approx(90.0 if body_on_right else -90.0)


@pytest.mark.parametrize('body_on_right', [True, False])
@pytest.mark.parametrize('red_shoulder', [True, False])
def test_inbound_bottle_color_overrides_misleading_depth_width(body_on_right, red_shoulder):
    from store_vision.nodes.perception_node import PerceptionNode

    depth = np.full((120, 180), 550.0, dtype=np.float32)
    depth[40:80, 30:90] = 500.0
    depth[48:72, 90:150] = 500.0
    depth[55:65, 36:46] = 0.0
    color = np.full((120, 180, 3), [140, 170, 195], dtype=np.uint8)
    if red_shoulder:
        color[40:80, 48:70] = [30, 35, 130]
    color[55:65, 36:46] = [220, 225, 230]
    if not body_on_right:
        depth = depth[:, ::-1].copy()
        color = color[:, ::-1].copy()

    args = (depth, [30, 40, 150, 80], 500.0, 90.0, 60.0, 0.0)
    depth_u, depth_v, depth_yaw = PerceptionNode._refine_pose_from_depth_silhouette(
        *args, bottle_fx=500.0,
    )
    u, v, yaw = PerceptionNode._refine_pose_from_depth_silhouette(
        *args, color=color, bottle_fx=500.0,
    )

    direction = 1 if body_on_right else -1
    assert depth_yaw == -90.0 * direction
    assert yaw == 90.0 * direction
    assert u - depth_u == pytest.approx(56.0 * direction)
    assert v - depth_v == pytest.approx(0.0)


@pytest.mark.parametrize('bottom_on_right', [True, False])
@pytest.mark.parametrize('mode', ['postick', 'pepero'])
def test_inbound_package_logo_orients_toward_bottom(mode, bottom_on_right):
    from store_vision.nodes.perception_node import PerceptionNode

    # 평평한 깊이 영상에서 LAB 마스크가 상품 외곽을 찾아야 한다.
    depth = np.full((120, 180), 600.0, dtype=np.float32)
    color = np.full((120, 180, 3), [140, 170, 195], dtype=np.uint8)
    color[40:80, 30:150] = [160, 115, 30] if mode == 'postick' else [40, 150, 40]
    color[45:52, 33:39] = [35, 35, 160]
    color[52:70, 45:72] = [220, 225, 230]
    if mode == 'pepero':
        # 아몬드 빼빼로는 하단 주황/갈색 그림이 빨강으로 오인되지 않고 상단 흰색 글씨로 방향을 판별한다.
        color[48:72, 105:142] = [40, 100, 180]
    if not bottom_on_right:
        color = color[:, ::-1].copy()

    args = (depth, [26, 36, 154, 84], 600.0, 90.0, 60.0, 0.0)
    cx, cy, _ = PerceptionNode._refine_pose_from_depth_silhouette(*args, color=color)
    u, v, yaw = PerceptionNode._refine_pose_from_depth_silhouette(
        *args, color=color, mode=mode, fx=420.0,
    )
    direction = 1 if bottom_on_right else -1
    shift_px = 30.0 * 420.0 / 600.0 if mode == 'pepero' else 0.0
    assert u - cx == pytest.approx(shift_px * direction)
    assert v == pytest.approx(cy)
    assert yaw == 90.0 * direction


@pytest.fixture
def docker_yolo_node_class(monkeypatch):
    import importlib.util
    import sys

    for name, module in (
        ('cv2', SimpleNamespace()), ('torch', SimpleNamespace()),
        ('cv_bridge', SimpleNamespace(CvBridge=object)),
        ('ultralytics', SimpleNamespace(YOLO=object)),
    ):
        monkeypatch.setitem(sys.modules, name, module)
    path = CONFIG.parent / (
        'docker/vision_ws/store_yolo_docker/store_yolo_docker/yolo_docker_node.py'
    )
    spec = importlib.util.spec_from_file_location('test_yolo_docker', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.YoloDockerNode


@pytest.mark.parametrize('camera, product_class, vest_conf, enabled, stopped', [
    ('d435i', 'vest', None, True, True),
    ('d435i', None, 0.85, True, True),
    ('d435i', None, 0.69, True, False),
    ('d435i', None, 0.85, False, False),
    ('webcam', None, 0.85, True, False),
])
def test_docker_vest_camera_roles(docker_yolo_node_class, camera, product_class, vest_conf, enabled, stopped):
    import json

    class Boxes(list):
        @property
        def conf(self):
            return np.array([box.conf[0] for box in self])

    def model(name, confidence):
        box = SimpleNamespace(
            cls=np.array([0]), conf=np.array([confidence]), xyxy=np.array([[1, 1, 10, 10]]),
        )
        return SimpleNamespace(
            names={0: name}, predict=lambda *args, **kwargs: [SimpleNamespace(boxes=Boxes([box]))],
        )

    cls = docker_yolo_node_class
    stops, employee_messages = [], []
    node = SimpleNamespace(
        _d435i_vest_estop_enabled=enabled, _d435i_vest_conf_threshold=0.70,
        _vest_conf_threshold=0.70, conf_threshold=0.40, device='cpu',
        model=model(product_class, 0.70) if product_class else None,
        vest_model=model('fluorescent_vest', vest_conf) if vest_conf is not None else None,
        bridge=SimpleNamespace(imgmsg_to_cv2=lambda *args, **kwargs: np.zeros((20, 20, 3))),
        estop_pub=SimpleNamespace(publish=stops.append),
        vest_pub=SimpleNamespace(publish=employee_messages.append),
        det_pub=SimpleNamespace(publish=lambda _: None),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
        _estimate_yaw_deg=lambda _: 0.0,
    )
    node._has_workspace_vest = lambda model, result: cls._has_workspace_vest(node, model, result)
    message = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0)))
    if camera == 'd435i':
        cls.on_color_image(node, message)
        assert not employee_messages
    else:
        cls.on_webcam_image(node, message)
        assert json.loads(employee_messages[0].data)['detected']
    assert [message.data for message in stops] == ([True] if stopped else [])


def test_dimension_no_overlap_and_strict_vest_conf():
    from store_vision.core.catalog_utils import infer_product_from_dimensions

    # 80x180mm는 빼빼로 영역이며 35N 병(drink_lying)으로 오분류되면 안 됩니다.
    assert infer_product_from_dimensions(80.0, 180.0) == 'pepero_almond'
    assert infer_product_from_dimensions(63.0, 208.0) == 'drink_lying'
    assert infer_product_from_dimensions(63.0, 63.0) == 'drink_standing'

    # bool(True) 및 >1.0 비정상 conf는 비상정지를 유발하지 않아야 합니다.
    import json
    from threading import Lock
    from unittest.mock import Mock
    from std_msgs.msg import String
    from store_vision.nodes.perception_node import PerceptionNode

    node = PerceptionNode.__new__(PerceptionNode)
    node._lock = Lock()
    node._latest_detections = []
    node._d435i_vest_estop_enabled = True
    node._d435i_vest_conf_threshold = 0.7
    node._estop_pub = Mock()
    node.get_logger = Mock(return_value=Mock())
    node.on_yolo(String(data=json.dumps({
        'detections': [
            {'class_name': 'vest', 'conf': True, 'bbox_px': [0, 0, 10, 10]},
            {'class_name': 'vest', 'conf': 2.0, 'bbox_px': [0, 0, 10, 10]},
        ]
    })))
    node._estop_pub.publish.assert_not_called()



def test_resolve_webcam_source(tmp_path):
    from store_vision.nodes.webcam_node import resolve_webcam_source

    by_id = tmp_path / 'by-id'
    by_id.mkdir()
    assert resolve_webcam_source(0, by_id_dir=by_id) == 0
    assert resolve_webcam_source(0, device_path='/dev/video5', by_id_dir=by_id) == '/dev/video5'

    (by_id / 'usb-SunplusIT_Inc_HD_Webcam-video-index0').touch()
    assert resolve_webcam_source(0, by_id_dir=by_id) == 0

    c270 = by_id / 'usb-046d_C270_HD_WEBCAM_200901010001-video-index0'
    c270.touch()
    assert resolve_webcam_source(0, by_id_dir=by_id) == str(c270)



def test_expiration_ocr_helpers():
    import cv2
    from store_vision.core.expiration_ocr import (
        build_vlm_composite,
        extract_date_candidates,
        find_white_label_boxes,
    )

    img = np.zeros((300, 300, 3), dtype=np.uint8)
    cv2.rectangle(img, (60, 80), (220, 150), (245, 245, 245), -1)
    boxes = find_white_label_boxes(img)
    assert len(boxes) == 1
    assert extract_date_candidates(['유통기한 2026.12.05', '2026 . 11 . 30']) == [
        '2026.12.05',
        '2026.11.30',
    ]
    comp = build_vlm_composite(img, boxes)
    assert comp.shape[0] > img.shape[0] and comp.shape[1] >= img.shape[1]


def test_perception_node_hybrid_order():
    from store_interfaces.msg import DetectedProduct
    from store_vision.core.vision_vlm import VlmInspectionResult
    from store_vision.nodes.perception_node import PerceptionNode

    ocr_calls = []
    vlm_calls = []

    class _FakeContam:
        def inspect(self, roi, cls_name):
            _ = roi
            if cls_name == 'drink_front':
                return SimpleNamespace(is_contaminated=False, score=0.01)  # suspect -> skip OCR
            return SimpleNamespace(is_contaminated=False, score=0.0)

    class _FakeOcr:
        def read_roi(self, roi):
            _ = roi
            ocr_calls.append(len(ocr_calls))
            if len(ocr_calls) == 1:
                return {'dates': ['2099.12.31'], 'label_boxes': [[10, 10, 80, 40]]}
            return {'dates': [], 'label_boxes': [[10, 10, 80, 40]]}

    class _FakeVlm:
        api_key = 'dummy'
        _client = None

        def inspect_batch_parallel(self, tasks, max_workers=4):
            _ = max_workers
            out = {}
            for idx, crop, name in tasks:
                vlm_calls.append((idx, crop.shape, name))
                if idx == 0:
                    out[idx] = VlmInspectionResult('', True, 'black_marker_stain', 'MarkerContaminated', 'black_marker_stain')
                else:
                    out[idx] = VlmInspectionResult('2025.01.01', False, '', 'Expired', 'expired:2025.01.01')
            return out

    debug_msgs = []
    node = SimpleNamespace(
        _vlm_roi_pad_ratio=0.05,
        _vlm_max_workers=4,
        contam_detector=_FakeContam(),
        ocr_reader=_FakeOcr(),
        vlm_inspector=_FakeVlm(),
        vlm_debug_pub=SimpleNamespace(publish=debug_msgs.append),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
    )

    p0 = DetectedProduct(yolo_class='drink_front', product_name='drink_lying', bbox_px=[10, 10, 90, 90])
    p1 = DetectedProduct(yolo_class='pepero_almond_front', product_name='pepero_almond', bbox_px=[100, 10, 180, 90])
    p2 = DetectedProduct(yolo_class='postick_front', product_name='postick', bbox_px=[200, 10, 280, 90])
    products = [p0, p1, p2]
    color = np.full((300, 320, 3), 120, dtype=np.uint8)

    PerceptionNode._inspect_products(node, products, color, [0, 1, 2])

    # p0 (contam_suspect) skipped OCR -> ocr_calls only 2 times (p1, p2)
    assert len(ocr_calls) == 2
    # p1 (OCR hit) skipped VLM -> vlm_calls only 2 times (p0, p2)
    assert [c[0] for c in vlm_calls] == [0, 2]
    # p2 received composite crop taller than original ROI
    assert vlm_calls[1][1][0] > 90
    assert products[0].status == 'MarkerContaminated'
    assert products[1].status == 'Normal' and products[1].expiration_raw == '2099.12.31'
    assert products[2].status == 'Expired' and products[2].expiration_raw == '2025.01.01'
    assert len(debug_msgs) == 1


def test_perception_node_multiframe_parallel_contam_priority():
    from collections import deque
    from threading import Lock

    from store_interfaces.msg import DetectedProduct
    from store_vision.core.vision_vlm import VlmInspectionResult
    from store_vision.nodes.perception_node import PerceptionNode

    frame_calls = {'p0': 0, 'p1': 0}

    class _FakeContam:
        def inspect(self, roi, cls_name):
            _ = roi
            if cls_name == 'pepero_almond_front':
                frame_calls['p0'] += 1
                # 3프레임 중 2프레임 이상 오염 확정 -> OCR이 정상 날짜를 읽어도 무조건 오염 우선
                if frame_calls['p0'] >= 2:
                    return SimpleNamespace(is_contaminated=True, score=0.02)
                return SimpleNamespace(is_contaminated=False, score=0.0)
            frame_calls['p1'] += 1
            # 1프레임만 일시적 오탐(score=0.005) -> 다중 프레임 기준 미달이므로 OCR 정상 날짜 유지
            if frame_calls['p1'] == 1:
                return SimpleNamespace(is_contaminated=False, score=0.005)
            return SimpleNamespace(is_contaminated=False, score=0.0)

    class _FakeOcr:
        def read_roi(self, roi):
            _ = roi
            return {'dates': ['2099.12.31'], 'label_boxes': [[10, 10, 80, 40]]}

    class _FakeVlm:
        api_key = 'dummy'
        _client = None

        def inspect_batch_parallel(self, tasks, max_workers=4):
            _ = max_workers
            return {
                idx: VlmInspectionResult('2099.12.31', False, '', 'Normal', '')
                for idx, _crop, _name in tasks
            }

    color = np.full((300, 320, 3), 120, dtype=np.uint8)
    frames = deque([(10.0, color), (10.5, color), (11.1, color)])
    node = SimpleNamespace(
        _vlm_roi_pad_ratio=0.05,
        _vlm_max_workers=4,
        _contam_window_sec=1.0,
        _contam_min_hits=2,
        _lock=Lock(),
        _color_frames=frames,
        _collect_contam_frames=lambda fallback, window_sec=1.0, max_samples=5: [img for _, img in frames],
        contam_detector=_FakeContam(),
        ocr_reader=_FakeOcr(),
        vlm_inspector=_FakeVlm(),
        vlm_debug_pub=SimpleNamespace(publish=lambda _m: None),
        get_logger=lambda: SimpleNamespace(warning=lambda _m: None),
    )

    p0 = DetectedProduct(yolo_class='pepero_almond_front', product_name='pepero_almond', bbox_px=[10, 10, 90, 90])
    p1 = DetectedProduct(yolo_class='postick_front', product_name='postick', bbox_px=[100, 10, 180, 90])
    products = [p0, p1]

    PerceptionNode._inspect_products(node, products, color, [0, 1])

    assert products[0].status == 'MarkerContaminated'
    assert products[1].status == 'Normal' and products[1].expiration_raw == '2099.12.31'


def _make_textured_reference(width: int = 240, height: int = 340) -> np.ndarray:
    import cv2
    img = np.full((height, width, 3), 235, dtype=np.uint8)
    cv2.rectangle(img, (12, 12), (width - 12, height - 12), (30, 110, 45), 4)
    cv2.putText(img, 'SNACK', (32, 72), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (20, 40, 180), 4)
    cv2.putText(img, 'TOP', (68, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (10, 10, 10), 2)
    cv2.circle(img, (75, 200), 34, (40, 140, 220), -1)
    cv2.circle(img, (170, 230), 24, (190, 50, 50), 3)
    pts = np.array([[45, 290], [120, 240], [195, 305]], dtype=np.int32)
    cv2.fillPoly(img, [pts], (60, 80, 160))
    for i in range(0, width, 24):
        cv2.line(img, (i, 145), (i + 10, 160), (90, 90, 90), 2)
    return img


def _rotate_and_scale_canvas(
    img: np.ndarray, angle_cw_deg: float, scale: float = 1.0, canvas_size: int = 560
) -> np.ndarray:
    import cv2
    h, w = img.shape[:2]
    # OpenCV getRotationMatrix2D uses counter-clockwise positive angles, so negate for CW rotation.
    m = cv2.getRotationMatrix2D((w / 2.0, h / 2.0), -angle_cw_deg, scale)
    m[0, 2] += canvas_size / 2.0 - w / 2.0
    m[1, 2] += canvas_size / 2.0 - h / 2.0
    return cv2.warpAffine(img, m, (canvas_size, canvas_size), borderValue=(210, 210, 210))


def test_feature_pose_estimator_rotations_and_scales(tmp_path):
    import cv2
    from store_vision.core.coordinate_math import normalize_rz_360_deg
    from store_vision.core.feature_pose import FeaturePoseEstimator

    ref_dir = tmp_path / 'ref_images' / 'snack_front'
    ref_dir.mkdir(parents=True)
    ref = _make_textured_reference()
    cv2.imwrite(str(ref_dir / 'ref_0.png'), ref)

    est = FeaturePoseEstimator(tmp_path / 'ref_images', min_inliers=12, upright_tol_deg=15.0)
    assert est.loaded_classes == ['snack_front']

    cases = [
        (0.0, 1.0, True),
        (35.0, 0.85, False),
        (90.0, 1.15, False),
        (135.0, 0.75, False),
        (180.0, 1.0, False),
        (-90.0, 1.2, False),
        (-45.0, 0.9, False),
    ]
    for expected_deg, scale, expected_upright in cases:
        warped = _rotate_and_scale_canvas(ref, expected_deg, scale=scale)
        res = est.estimate_from_crop(warped, 'snack')
        assert res.matched, f'failed to match at {expected_deg} deg'
        err = abs(normalize_rz_360_deg(res.rotation_deg - expected_deg))
        assert err <= 5.0, f'expected {expected_deg}, got {res.rotation_deg} (err={err})'
        assert res.is_upright is expected_upright
        assert res.center_uv_roi is not None
        assert abs(res.center_uv_roi[0] - 280.0) <= 12.0
        assert abs(res.center_uv_roi[1] - 280.0) <= 12.0


def test_feature_pose_estimator_rejects_unknown_and_textureless(tmp_path):
    import cv2
    from store_vision.core.feature_pose import FeaturePoseEstimator

    ref_dir = tmp_path / 'ref_images' / 'snack_front'
    ref_dir.mkdir(parents=True)
    cv2.imwrite(str(ref_dir / 'ref_0.png'), _make_textured_reference())

    est = FeaturePoseEstimator(tmp_path / 'ref_images', min_inliers=12)
    assert not est.estimate_from_crop(_make_textured_reference(), 'unknown_product').matched
    assert not est.estimate_from_crop(np.full((120, 120, 3), 128, dtype=np.uint8), 'snack_front').matched
    assert not est.estimate_from_crop(np.zeros((15, 15, 3), dtype=np.uint8), 'snack_front').matched

    rng = np.random.default_rng(42)
    noise = rng.integers(0, 255, size=(240, 240, 3), dtype=np.uint8)
    assert not est.estimate_from_crop(noise, 'snack_front').matched


def test_feature_pose_estimator_real_ref_images():
    import cv2
    from store_vision.core.coordinate_math import normalize_rz_360_deg
    from store_vision.core.feature_pose import FeaturePoseEstimator

    est = FeaturePoseEstimator(CONFIG / 'ref_images', min_inliers=12)
    for cls_name in ('pepero_almond_front', 'postick_front', 'drink_front'):
        ref_path = CONFIG / 'ref_images' / cls_name / 'ref_0.png'
        if not ref_path.exists():
            continue
        img = cv2.imread(str(ref_path))
        assert img is not None
        for expected_deg in (-90.0, 0.0, 90.0, 180.0):
            warped = _rotate_and_scale_canvas(img, expected_deg, scale=1.0, canvas_size=640)
            res = est.estimate_from_crop(warped, cls_name)
            assert res.matched, f'{cls_name} failed at {expected_deg} deg'
            err = abs(normalize_rz_360_deg(res.rotation_deg - expected_deg))
            assert err <= 5.0, f'{cls_name} expected {expected_deg}, got {res.rotation_deg}'


def test_perception_node_feature_pose_refine_and_fallback(tmp_path):
    import cv2
    from store_vision.core.coordinate_math import normalize_rz_360_deg
    from store_vision.core.feature_pose import FeaturePoseEstimator
    from store_vision.nodes.perception_node import PerceptionNode

    ref_dir = tmp_path / 'ref_images' / 'pepero_almond_front'
    ref_dir.mkdir(parents=True)
    ref = _make_textured_reference()
    cv2.imwrite(str(ref_dir / 'ref_0.png'), ref)

    node = SimpleNamespace(feature_pose=FeaturePoseEstimator(tmp_path / 'ref_images', min_inliers=12))
    canvas_0 = _rotate_and_scale_canvas(ref, 0.0, scale=1.0, canvas_size=600)
    u0, v0, yaw0, res0 = PerceptionNode._refine_pose_from_feature_matching(
        node, canvas_0, [140, 100, 460, 500], 500.0, 300.0, 300.0,
        'pepero_almond_front', mode='pepero', fx=600.0,
    )
    assert res0 is not None and res0.matched
    assert abs(normalize_rz_360_deg(yaw0 - 180.0)) <= 5.0
    assert v0 > 300.0  # 바닥(+Y) 방향으로 오프셋 이동

    canvas_90 = _rotate_and_scale_canvas(ref, 90.0, scale=1.0, canvas_size=600)
    _, _, yaw90, res90 = PerceptionNode._refine_pose_from_feature_matching(
        node, canvas_90, [100, 140, 500, 460], 500.0, 300.0, 300.0,
        'pepero_almond_front', mode='pepero', fx=600.0,
    )
    assert res90 is not None and res90.matched
    assert abs(yaw90 - (-90.0)) <= 5.0

    _, _, yaw_fail, res_fail = PerceptionNode._refine_pose_from_feature_matching(
        node, np.full((600, 600, 3), 120, dtype=np.uint8), [100, 100, 300, 300],
        500.0, 200.0, 200.0, 'pepero_almond_front', mode='pepero', fx=600.0,
    )
    assert res_fail is not None and not res_fail.matched
    assert yaw_fail == 0.0


def test_depth_silhouette_disambiguates_180_with_feature_pose_and_preserves_box_pts():
    from store_vision.core.coordinate_math import normalize_rz_360_deg
    from store_vision.nodes.perception_node import PerceptionNode

    depth = np.full((480, 640), 500.0, dtype=np.float32)
    depth[140:340, 270:370] = 460.0  # 100x200 vertical box centered at (320, 240)
    color = np.full((480, 640, 3), 210, dtype=np.uint8)
    color[140:340, 270:370] = (30, 120, 40)

    meta_up: dict = {}
    _, v_up, yaw_up = PerceptionNode._refine_pose_from_depth_silhouette(
        depth, [265, 135, 375, 345], 460.0, 320.0, 240.0, 0.0,
        color=color, mode='pepero', fx=600.0, out_meta=meta_up,
        preferred_major_angle_deg=90.0,  # upright (rot=0 -> major=90 -> yaw=180)
    )
    assert 'box_pts_img' in meta_up and meta_up['box_pts_img'].shape == (4, 2)
    assert abs(normalize_rz_360_deg(yaw_up - 180.0)) <= 2.0
    assert v_up > 240.0

    meta_down: dict = {}
    _, v_down, yaw_down = PerceptionNode._refine_pose_from_depth_silhouette(
        depth, [265, 135, 375, 345], 460.0, 320.0, 240.0, 0.0,
        color=color, mode='pepero', fx=600.0, out_meta=meta_down,
        preferred_major_angle_deg=270.0,  # upside-down (rot=180 -> major=270 -> yaw=0)
    )
    assert 'box_pts_img' in meta_down and meta_down['box_pts_img'].shape == (4, 2)
    assert abs(normalize_rz_360_deg(yaw_down - 0.0)) <= 2.0
    assert v_down < 240.0
