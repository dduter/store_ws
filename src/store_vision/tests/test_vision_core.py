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
from store_vision.core.depth_layer import assign_depth_layers, filter_overwhelmingly_highest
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


def test_filter_overwhelmingly_highest():
    similar = [
        {'id': 'a', 'depth_mm': 375.0},
        {'id': 'b', 'depth_mm': 385.0},
        {'id': 'c', 'depth_mm': 405.0},
    ]
    assert [d['id'] for d in filter_overwhelmingly_highest(similar)] == ['a', 'b', 'c']
    stacked = [
        {'id': 'top1', 'depth_mm': 300.0},
        {'id': 'top2', 'depth_mm': 315.0},
        {'id': 'bottom', 'depth_mm': 380.0},
    ]
    assert [d['id'] for d in filter_overwhelmingly_highest(stacked)] == ['top1', 'top2']
    assert filter_overwhelmingly_highest([]) == []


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
        dict(container_type='disposal', drop_pose_base=[560.0, -430.0, -10.0], valid=True, confidence=1.0),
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


@pytest.mark.parametrize('name, confidence', [
    ('vest', 0.90),
    ('fluorescent_vest', 0.95),
    ('drink_front', 0.99),
])
def test_on_yolo_stores_detections_without_vest_estop(name, confidence):
    import json
    from threading import Lock

    from store_vision.nodes.perception_node import PerceptionNode

    detections = [{'class_name': name, 'conf': confidence}]
    node = SimpleNamespace(
        _lock=Lock(),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
    )
    PerceptionNode.on_yolo(node, SimpleNamespace(data=json.dumps({'detections': detections})))
    assert not hasattr(node, '_estop_pub')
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
        expected_kwargs = {'color': None, 'mode': mode, 'fx': 500.0, 'out_meta': {}}
        if zone in ('inbound', 'inbound_trial') and mode == 'bottle':
            expected_kwargs['bottle_shift_mm'] = 0.0
        assert kwargs == expected_kwargs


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


def test_bottle_mode_avoids_double_shift_when_neck_depth_missing():
    from store_vision.nodes.perception_node import PerceptionNode

    # 전체 병 bbox(50..258px -> 208mm @ depth=500, fx=500) 중 하단 라벨(130..258px -> 128mm)만 깊이가 잡힌 경우:
    # u0, v0 = (60, 154)에서 바닥(+Y) 방향 총 오프셋이 ~28mm 이내로 유지되어야 하며,
    # 라벨 중심(194)에서 추가로 +28mm 밀려 밑단 끝(222)까지 치우치지 않아야 한다.
    depth = np.full((300, 120), 550.0, dtype=np.float32)
    depth[130:258, 35:85] = 500.0
    u, v, yaw = PerceptionNode._refine_pose_from_depth_silhouette(
        depth, [30, 50, 90, 258], 500.0, 60.0, 154.0, 0.0,
        mode='bottle', fx=500.0, preferred_major_angle_deg=90.0,
    )
    assert u == pytest.approx(60.0, abs=1.5)
    assert 170.0 <= v <= 190.0  # 기존 222px(밑단)이 아니라 사각 몸통 중앙(~182px) 부근
    assert abs(yaw) == pytest.approx(180.0)

    # 반대로 208mm 전체 실루엣이 온전히 잡힌 경우에는 중심에서 +28mm 이동을 그대로 유지한다.
    full_depth = np.full((300, 120), 550.0, dtype=np.float32)
    full_depth[50:258, 35:85] = 500.0
    _, v_full, _ = PerceptionNode._refine_pose_from_depth_silhouette(
        full_depth, [30, 50, 90, 258], 500.0, 60.0, 154.0, 0.0,
        mode='bottle', fx=500.0, preferred_major_angle_deg=90.0,
    )
    assert v_full == pytest.approx(154.0 + 28.0, abs=1.5)

    # 입고박스 전용 bottle_shift_mm=0.0 설정 시 뚜껑 방향으로 ~2cm 더 이동해 병 정중앙을 파지한다(완전/부분 실루엣 모두 동일).
    _, v_inbound_full, _ = PerceptionNode._refine_pose_from_depth_silhouette(
        full_depth, [30, 50, 90, 258], 500.0, 60.0, 154.0, 0.0,
        mode='bottle', fx=500.0, preferred_major_angle_deg=90.0, bottle_shift_mm=0.0,
    )
    assert v_inbound_full == pytest.approx(154.0, abs=1.5)

    _, v_inbound_partial, _ = PerceptionNode._refine_pose_from_depth_silhouette(
        depth, [30, 50, 90, 258], 500.0, 60.0, 154.0, 0.0,
        mode='bottle', fx=500.0, preferred_major_angle_deg=90.0, bottle_shift_mm=0.0,
    )
    assert 150.0 <= v_inbound_partial <= 158.0
    assert v_inbound_partial < v - 15.0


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


@pytest.mark.parametrize('camera, product_class, vest_conf, expected_detected', [
    ('d435i', 'drink_front', 0.95, None),
    ('d435i', 'vest', 0.95, None),
    ('webcam', None, 0.85, True),
    ('webcam', None, 0.69, False),
])
def test_docker_vest_camera_roles(docker_yolo_node_class, camera, product_class, vest_conf, expected_detected):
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
    assert not hasattr(cls, '_has_workspace_vest')
    det_messages, employee_messages = [], []
    node = SimpleNamespace(
        _vest_conf_threshold=0.70, conf_threshold=0.40, device='cpu',
        model=model(product_class, 0.70) if product_class else None,
        vest_model=model('fluorescent_vest', vest_conf) if vest_conf is not None else None,
        bridge=SimpleNamespace(imgmsg_to_cv2=lambda *args, **kwargs: np.zeros((20, 20, 3))),
        vest_pub=SimpleNamespace(publish=employee_messages.append),
        det_pub=SimpleNamespace(publish=det_messages.append),
        get_logger=lambda: SimpleNamespace(warning=lambda _: None),
        _estimate_yaw_deg=lambda _: 0.0,
    )
    message = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0)))
    if camera == 'd435i':
        cls.on_color_image(node, message)
        assert not employee_messages
        assert len(det_messages) == 1
    else:
        cls.on_webcam_image(node, message)
        assert json.loads(employee_messages[0].data)['detected'] is expected_detected


def test_dimension_no_overlap():
    from store_vision.core.catalog_utils import infer_product_from_dimensions

    # 80x180mm는 빼빼로 영역이며 35N 병(drink_lying)으로 오분류되면 안 됩니다.
    assert infer_product_from_dimensions(80.0, 180.0) == 'pepero_almond'
    assert infer_product_from_dimensions(63.0, 208.0) == 'drink_lying'
    assert infer_product_from_dimensions(63.0, 63.0) == 'drink_standing'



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


def test_inbound_3d_top_layer_isolates_cross_stacked_pepero_on_postick():
    from store_vision.nodes.perception_node import PerceptionNode

    # 하향 수직 스캔 카메라: Base 중심(250, -480) 상공 Z=490mm (바닥 Z=-115mm -> 거리 605mm)
    # cam +X -> base +X, cam +Y -> base -Y, cam +Z -> base -Z
    t_base2cam = np.array([
        [1.0, 0.0, 0.0, 250.0],
        [0.0, -1.0, 0.0, -480.0],
        [0.0, 0.0, -1.0, 490.0],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=np.float64)
    fx = fy = 600.0
    cx, cy = 320.0, 240.0

    # 1) 1층 단품 포스틱(Z=-56mm -> depth=546mm)은 적층 분리 미발동(None)
    depth_single = np.full((480, 640), 605.0, dtype=np.float32)
    depth_single[145:335, 190:450] = 546.0
    assert PerceptionNode._extract_inbound_top_layer_3d(
        depth_single, [180, 135, 460, 345], t_base2cam, fx, fy, cx, cy,
    ) is None

    # 2) +모양 적층: 가로 포스틱(235x180mm, Z=-58mm -> depth=548mm) 위에
    #    세로 빼빼로(88x162mm, Base X폭 88mm x Base Y길이 162mm, Z=-34mm -> depth=524mm)가 겹치고
    #    YOLO가 두 뒷면을 하나의 큰 bbox [180, 135, 460, 345]로 병합한 상황
    depth_cross = np.full((480, 640), 605.0, dtype=np.float32)
    depth_cross[145:335, 190:450] = 548.0  # 아래층 가로 포스틱 (260x190px)
    depth_cross[154:326, 273:367] = 524.0  # 위층 세로 빼빼로 (94x172px -> ~82x150mm)

    info = PerceptionNode._extract_inbound_top_layer_3d(
        depth_cross, [180, 135, 460, 345], t_base2cam, fx, fy, cx, cy,
    )
    assert info is not None
    assert info['inferred_product'] == 'pepero_almond'
    assert 70.0 <= info['dims_mm'][0] <= 100.0
    assert 135.0 <= info['dims_mm'][1] <= 175.0
    assert abs(info['p_base'][2] - (-34.0)) <= 2.0
    # 빼빼로의 단축(88mm)이 Base X축 방향이므로 그리퍼 파지각(base_rz)은 90°(세로)가 아니라 0°(가로)여야 한다!
    assert abs(info['base_rz']) <= 8.0

    # 3) 경사진 적층 빼빼로(상단 Z=-28mm ~ 하단 Z=-50mm, 중앙 Z=-39mm): 높은 끝단이 아닌 중심 높이(-39mm)를 반환해야 한다
    depth_tilted = np.full((480, 640), 605.0, dtype=np.float32)
    depth_tilted[145:335, 190:450] = 548.0
    for row in range(154, 326):
        frac = (row - 154) / max(1, (325 - 154))
        z_row = -28.0 - 22.0 * frac  # -28mm -> -50mm (중심 -39mm)
        depth_tilted[row, 273:367] = 490.0 - z_row
    tilted_info = PerceptionNode._extract_inbound_top_layer_3d(
        depth_tilted, [180, 135, 460, 345], t_base2cam, fx, fy, cx, cy,
    )
    assert tilted_info is not None
    assert tilted_info['inferred_product'] == 'pepero_almond'
    assert abs(tilted_info['p_base'][2] - (-39.0)) <= 2.5

    # 3-b) 실물 1단계 실패 재현: 세로 포스틱(Z=-58mm, 중앙 볼록 에어돔 Z=-51mm) 위에
    #      가로 빼빼로(Z=-40mm, 88x162mm)가 +자로 얹힌 경우 — 아래 포스틱 볼록면(-51mm)이 합쳐져
    #      폭이 118mm로 부풀거나 중심 Y가 밀리지 않고 정중앙(±2.5mm)과 pepero_almond를 유지해야 한다.
    depth_puffy = np.full((480, 640), 605.0, dtype=np.float32)
    depth_puffy[110:370, 225:415] = 548.0  # 아래층 세로 포스틱 기본면 (-58mm)
    depth_puffy[240:335, 248:392] = 541.0  # 빼빼로 바로 아래쪽 포스틱 볼록 에어돔 (-51mm)
    depth_puffy[192:288, 228:412] = 530.0  # 위층 가로 빼빼로 (-40mm, 184x96px -> ~85x162mm, 중심 Y=-480mm)
    puffy_info = PerceptionNode._extract_inbound_top_layer_3d(
        depth_puffy, [215, 100, 425, 380], t_base2cam, fx, fy, cx, cy,
    )
    assert puffy_info is not None
    assert puffy_info['inferred_product'] == 'pepero_almond'
    assert 74.0 <= puffy_info['dims_mm'][0] <= 96.0
    assert abs(puffy_info['p_base'][1] - (-480.0)) <= 2.5
    assert abs(puffy_info['p_base'][2] - (-40.0)) <= 1.5

    # 3-c) 좌·우 손가락 방향(Roll) + 장축(Pitch) 복합 경사 적층 빼빼로:
    #      단축 좌측(Z=-34mm) ~ 우측(Z=-46mm, 평균 -40mm)일 때 대칭 절사평균 + Roll 하향 보정이 적용되어야 한다.
    depth_roll = np.full((480, 640), 605.0, dtype=np.float32)
    depth_roll[145:335, 190:450] = 548.0
    for col in range(273, 367):
        s_frac = (col - 273) / max(1, (366 - 273))
        for row in range(154, 326):
            l_frac = (row - 154) / max(1, (325 - 154)) - 0.5
            z_pt = -34.0 - 12.0 * s_frac - 6.0 * l_frac  # 평균 Z=-40mm, 좌우 편차 12mm
            depth_roll[row, col] = 490.0 - z_pt
    roll_info = PerceptionNode._extract_inbound_top_layer_3d(
        depth_roll, [180, 135, 460, 345], t_base2cam, fx, fy, cx, cy,
    )
    assert roll_info is not None
    assert roll_info['inferred_product'] == 'pepero_almond'
    assert roll_info['roll_dz_mm'] >= 5.0
    assert -43.5 <= roll_info['p_base'][2] <= -40.0

    # 3-d) 1층 단품 기울어진 빼빼로(좌측 Z=-76mm ~ 우측 Z=-88mm, 중심 -82mm, roll_dz=12mm) Z 보정 검증
    depth_single_tilt = np.full((480, 640), 605.0, dtype=np.float32)
    for col in range(273, 367):
        s_frac = (col - 273) / max(1, (366 - 273))
        z_pt = -76.0 - 12.0 * s_frac
        depth_single_tilt[154:326, col] = 490.0 - z_pt
    single_res = PerceptionNode._estimate_single_layer_tilt_z_3d(
        depth_single_tilt,
        [260, 145, 380, 335],
        np.array([250.0, -480.0, -82.0], dtype=np.float64),
        0.0,
        t_base2cam,
        fx,
        fy,
        cx,
        cy,
    )
    assert single_res is not None
    assert single_res[2] >= 8.0
    assert -85.5 <= single_res[0] <= -82.5

    # 4) 포스틱 스캔 실측 끝단 적응형 코너 파지: 펴진 코너(최외곽 -6.7mm 물림 + 바닥 Z=-105mm) vs
    #    구겨져 안으로 줄어들고 위로 들뜬 코너(실제 컨투어 끝점 + 들뜬 3D 높이 Z=-78mm 추종) 검증
    t_b2g = np.eye(4, dtype=np.float64)
    box_pts = np.array([[228.0, 118.0], [412.0, 118.0], [412.0, 362.0], [228.0, 362.0]], dtype=np.float64)
    p_postick = np.array([250.0, -480.0, -58.0], dtype=np.float64)
    depth_flat_corner = np.full((480, 640), 595.0, dtype=np.float32)  # Z = -105mm (평평하게 펴진 실링 코너)
    m_flat = PerceptionNode._extract_3d_grasp_point(
        'postick', box_pts, depth_flat_corner, 548.0, p_postick.copy(), 0.0,
        t_b2g, t_base2cam, fx, fy, cx, cy, prefer_canonical_corner=True,
    )
    assert m_flat is not None and m_flat[5] == 4
    assert 69.0 <= m_flat[3] <= 71.0 and -99.0 <= m_flat[4] <= -96.0
    assert -106.0 <= m_flat[2] <= -104.0

    depth_folded_corner = depth_flat_corner.copy()
    depth_folded_corner[315:368, 370:418] = 568.0  # 우하단 코너가 구겨져 Z = -78mm로 들뜸
    # 우하단 실제 비닐 컨투어가 (396, 344)로 안쪽으로 말려 줄어든 상황
    shrunk_cnt = np.array([
        [228, 118], [320, 118], [412, 118], [412, 240],
        [398, 340], [396, 344], [392, 346], [320, 362],
        [228, 362], [228, 240], [395, 343], [397, 342],
    ], dtype=np.float64)
    m_fold = PerceptionNode._extract_3d_grasp_point(
        'postick', box_pts, depth_folded_corner, 548.0, p_postick.copy(), 0.0,
        t_b2g, t_base2cam, fx, fy, cx, cy,
        contour_pts_img=shrunk_cnt, prefer_canonical_corner=True,
    )
    assert m_fold is not None and m_fold[5] == 8
    # 선택된 실제 끝점 (396, 344)에 10mm 물림 오프셋을 적용한다.
    np.testing.assert_allclose(m_fold[3:5], [(396 - cx) * 548 / fx - 10, -(344 - cy) * 548 / fy + 10])
    assert -80.0 <= m_fold[2] <= -76.0  # 들뜬 코너 3D 높이(-78mm) 직접 추종!


def test_fuse_depth_frames_temporal_median_and_edge_preserving_hole_fill():
    from store_vision.nodes.perception_node import PerceptionNode

    # 9프레임 중 노이즈(±6mm)와 간헐적 반사 구멍(0)이 섞여 있어도 정확한 중앙값(540mm)을 복원해야 한다.
    rng = np.random.default_rng(42)
    frames = []
    for i in range(9):
        f = np.full((30, 40), 540.0, dtype=np.float32)
        f[:, 25:] = 600.0  # x=25에 60mm 단차 경계
        f += rng.normal(0.0, 2.5, size=f.shape).astype(np.float32)
        if i % 2 == 0:
            f[10:14, 10:14] = 0.0  # 간헐적 비닐 광택 구멍
        f[5:7, 5:7] = 0.0          # 전 프레임 지속되는 평탄부 소형 구멍 -> 보간 대상
        f[15:18, 24:26] = 0.0      # 60mm 단차 경계 위 구멍 -> 보간 금지!
        frames.append(f)

    fused_flip = PerceptionNode._fuse_depth_frames(frames[:5], fill_holes=False)
    assert abs(float(np.median(fused_flip[10:14, 10:14])) - 540.0) <= 2.0
    assert float(fused_flip[5, 5]) == 0.0  # fill_holes=False에서는 지속 구멍 미보간

    fused_in = PerceptionNode._fuse_depth_frames(frames, fill_holes=True)
    assert abs(float(np.median(fused_in[10:14, 10:14])) - 540.0) <= 1.5
    assert abs(float(fused_in[5, 5]) - 540.0) <= 3.0       # 평탄부 비닐 광택 구멍 복원!
    assert float(fused_in[16, 24]) == 0.0                  # 60mm 단차 경계 구멍은 보존!


def test_webcam_mirror_and_remote_handover():
    from threading import Lock
    from types import SimpleNamespace
    from store_vision.nodes.webcam_node import WebcamNode
    from store_vision.nodes.image_utils import image_msg_to_numpy

    published = []
    released = []

    class DummyCap:
        def read(self):
            img = np.zeros((4, 6, 3), dtype=np.uint8)
            img[:, 0, 2] = 255  # 왼쪽 끝 열만 빨간색(255)
            return True, img

        def release(self):
            released.append(True)

    node = object.__new__(WebcamNode)
    node._override = False
    node._mode = 'CUSTOMER'
    node._mock = False
    node._mock_frame = None
    node._mirror = True
    node._release_on_remote = False
    node._cap_lock = Lock()
    node._capture = DummyCap()
    node._retry_at = 0.0
    node._active_source = 0
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: SimpleNamespace(sec=0, nanosec=0)))
    node.get_name = lambda: 'webcam_node'
    node.image_pub = SimpleNamespace(publish=lambda msg: published.append(msg))
    node._health_pub = SimpleNamespace(publish=lambda msg: None)

    WebcamNode._publish_frame(node)
    assert len(published) == 1
    mirrored = image_msg_to_numpy(published[0])
    # 거울 좌우반전으로 왼쪽 끝(col=0) 빨간색이 오른쪽 끝(col=5)으로 이동해야 한다.
    assert int(mirrored[0, 5, 2]) == 255 and int(mirrored[0, 0, 2]) == 0

    # 기본 설정(release_on_remote=False)에서는 원격 모드에서도 웹캠을 끄지 않고 유지해 /stream/webcam 기반 손 스켈레톤을 공급한다.
    WebcamNode.on_override(node, SimpleNamespace(data=True))
    assert node._capture is not None and len(released) == 0
    # release_on_remote=True일 때만 V4L2 점유를 해제한다.
    node._release_on_remote = True
    node._override = False
    WebcamNode.on_override(node, SimpleNamespace(data=True))
    assert node._capture is None and len(released) == 1


def test_elevated_postick_uses_individual_corner_planes_and_neighbor_clearance():
    from store_vision.nodes.perception_node import PerceptionNode

    fx = fy = 620.0
    cx, cy = 320.0, 240.0
    angle = np.deg2rad(21.0)
    c, s = np.cos(angle), np.sin(angle)
    rotation = np.array([[1, 0, 0], [0, -c, -s], [0, s, -c]])
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = [220.0, -275.0, 490.0]
    corners = np.array([[285, -553, -35], [155, -377, -39],
                        [155, -553, -44], [285, -377, -31]], dtype=float)
    cam = (corners - transform[:3, 3]) @ rotation
    uv = cam[:, :2] / cam[:, 2:] * fx + [cx, cy]
    depth = np.zeros((480, 640))
    center = uv.mean(axis=0)
    rows, cols = np.indices(depth.shape)
    ray_z = (rows - cy) * s / fy - c
    for tip, z in zip(uv, corners[:, 2]):
        patch_center = tip + (center - tip) / np.linalg.norm(center - tip) * 16.0
        mask = (abs(cols - patch_center[0]) <= 8) & (abs(rows - patch_center[1]) <= 8)
        depth[mask] = (z - 490.0) / ray_z[mask]

    offsets = np.array([[-14, 14], [14, -14], [14, 14], [-14, -14]])
    expected_xy = corners[:, :2] + offsets
    bounds = {"x_range": [36.1, 425.7], "y_range": [-631.4, -320.0]}
    for index, corner in enumerate(corners):
        # 다른 세 꼭짓점에 인접 상품이 있을 때 목표 꼭짓점의 독립 실측 Z를 선택한다.
        neighbors = [tuple(xy) for j, xy in enumerate(expected_xy) if j != index]
        center_base = np.array([220.0, -465.0, -29.0])
        result = PerceptionNode._extract_3d_grasp_point(
            'postick', uv, depth, 550.0, center_base, 0.0, np.eye(4), transform,
            fx, fy, cx, cy, other_objects_xy=neighbors, inbound_bounds=bounds,
        )
        assert result is not None
        np.testing.assert_allclose(result[:2], expected_xy[index], atol=0.2)
        assert abs(result[2] - corner[2]) < 0.2

    canonical = PerceptionNode._extract_3d_grasp_point(
        'postick', uv, depth, 550.0, np.array([220.0, -465.0, -29.0]), 0.0,
        np.eye(4), transform, fx, fy, cx, cy,
        other_objects_xy=[tuple(expected_xy[0])], prefer_canonical_corner=True,
    )
    assert canonical is not None
    np.testing.assert_allclose(canonical[:3], [*expected_xy[0], corners[0, 2]], atol=0.2)


def test_inbound_stacked_diagonal_drink_front_classified_as_drink_lying():
    from threading import Lock
    from unittest.mock import Mock

    from store_interfaces.srv import ScanWorkspace

    from store_vision.nodes.perception_node import PerceptionNode

    # 2단 적층 대각선 누운 토마토주스(정축 bbox 120x150은 정사각에 가깝지만 Z=-1mm < +35mm)는 drink_lying으로 판별한다.
    base_to_gripper = np.eye(4)
    base_to_gripper[2, 3] = -501.0
    matched_depth = np.full((240, 240), 500)
    node = SimpleNamespace(
        _lock=Lock(),
        _latest_color=None,
        _latest_depth=matched_depth,
        _latest_detections=[{
            'class_name': 'drink_front',
            'bbox_px': [40, 40, 160, 190],
            'is_backside': False,
        }],
        _intrinsics=(500.0, 500.0, 120.0, 120.0),
        _has_camera_info=True,
        _containers=[],
        _catalog=load_catalog_index(CONFIG / 'products_catalog.yaml'),
        _layer_gap_mm=25.0,
        _t_gripper2camera=np.eye(4),
        _detection_stamp_ns=200,
        _depth_frames=[(200, matched_depth)],
        _frame_ready=SimpleNamespace(wait_for=lambda predicate, timeout: predicate()),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100)),
        _pose_client=None,
        _scan_transform=base_to_gripper,
        _base_to_gripper=lambda zone: base_to_gripper,
        _refine_pose_from_depth_silhouette=Mock(side_effect=lambda *_a, out_meta=None, **_kw: (
            out_meta.update({'rotated_wh_px': [63.0, 140.0]}) if out_meta is not None else None,
            (100.0, 115.0, 21.6),
        )[1]),
    )
    res = PerceptionNode.handle_scan(node, ScanWorkspace.Request(zone='inbound'), ScanWorkspace.Response())
    assert res.success
    product, = res.products
    assert product.product_name == 'drink_lying'
    assert product.yolo_class == 'drink_front'
    assert product.pose_3d_base[2] == pytest.approx(-1.0)


def test_global_multiview_scan_accumulates_products_and_serves_global_cached():
    from threading import Lock
    from store_interfaces.srv import ScanWorkspace
    from store_vision.core.world_3d import World3DModel
    from store_vision.nodes.perception_node import PerceptionNode

    t_inb = np.eye(4)
    t_inb[:3, 3] = [200.0, -470.0, 0.0]
    t_disp = np.eye(4)
    t_disp[:3, 3] = [500.0, 200.0, 0.0]
    depth = np.full((240, 240), 500, dtype=np.uint16)

    node = SimpleNamespace(
        _lock=Lock(),
        _latest_color=None,
        _latest_depth=depth,
        _latest_detections=[],
        _intrinsics=(500.0, 500.0, 120.0, 120.0),
        _has_camera_info=True,
        _containers=[],
        _catalog=load_catalog_index(CONFIG / 'products_catalog.yaml'),
        _inbound_bounds={'x_range': [36.1, 425.7], 'y_range': [-631.4, -341.3]},
        _zone_bounds={},
        _layer_gap_mm=25.0,
        _t_gripper2camera=np.eye(4),
        _pose_client=None,
        _world_3d=World3DModel(),
        _publish_world_3d=lambda: None,
        _last_global_scan_products=None,
        _global_zone_observations={},
        _base_to_gripper=lambda _z: current_t,
    )

    assert PerceptionNode.handle_scan(node, ScanWorkspace.Request(zone='multiview_begin:global'), ScanWorkspace.Response()).success

    current_t = t_inb
    node._latest_detections = [{'class_name': 'product_back', 'conf': 0.9, 'bbox_px': [80, 40, 160, 200], 'is_backside': True}]
    assert PerceptionNode.handle_scan(node, ScanWorkspace.Request(zone='multiview_add'), ScanWorkspace.Response()).success

    current_t = t_disp
    node._latest_detections = [{'class_name': 'pepero_almond_front', 'conf': 0.95, 'bbox_px': [80, 40, 160, 200], 'is_backside': False}]
    assert PerceptionNode.handle_scan(node, ScanWorkspace.Request(zone='multiview_add'), ScanWorkspace.Response()).success

    fin = PerceptionNode.handle_scan(node, ScanWorkspace.Request(zone='multiview_finalize:global'), ScanWorkspace.Response())
    assert fin.success
    assert len(fin.products) == 2
    assert {p.track_id for p in fin.products} == {'global_0', 'global_1'}
    assert any(p.pose_3d_base[1] < -340.0 and p.is_backside for p in fin.products)
    assert any(p.pose_3d_base[0] >= 450.0 and p.yolo_class == 'pepero_almond_front' for p in fin.products)

    cached = PerceptionNode.handle_scan(node, ScanWorkspace.Request(zone='global_cached'), ScanWorkspace.Response())
    assert cached.success
    assert [p.track_id for p in cached.products] == ['global_0', 'global_1']


def test_inbound_tilted_objects_emit_inward_normal_approach_vec():
    from store_vision.nodes.perception_node import PerceptionNode

    t_base2cam = np.array([
        [1.0, 0.0, 0.0, 260.0],
        [0.0, -1.0, 0.0, -480.0],
        [0.0, 0.0, -1.0, 490.0],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=np.float64)
    fx = fy = 600.0
    cx, cy = 320.0, 240.0

    # 1) 40 deg tilted Pepero box (dz/dy > 0 -> up-normal toward -Y/+Z -> inward approach_vec has +Y & -Z)
    depth_pep = np.full((480, 640), 595.0, dtype=np.float32)
    tilt_rad = np.deg2rad(40.0)
    for row in range(150, 330):
        y_base = -480.0 - (row - 240.0) / fy * 520.0
        z_base = -40.0 + (y_base + 480.0) * np.tan(tilt_rad)
        depth_pep[row, 270:370] = float(490.0 - z_base)
    av_pep = PerceptionNode._estimate_inbound_approach_vec_3d(
        depth_pep, [265, 145, 375, 335], t_base2cam, fx, fy, cx, cy,
        np.array([260.0, -480.0, -40.0], dtype=np.float64), mode='pepero',
    )
    assert abs(av_pep[0]) < 0.15
    assert av_pep[1] > 0.45
    assert av_pep[2] < -0.5

    # 2) Flat puffy Postick dome on floor -> no spurious tilt (zeros)
    depth_flat_pos = np.full((480, 640), 595.0, dtype=np.float32)
    yy, xx = np.mgrid[130:350, 210:430]
    dome = 40.0 * np.exp(-(((xx - 320.0) ** 2) / 2800.0 + ((yy - 240.0) ** 2) / 3600.0))
    depth_flat_pos[130:350, 210:430] = (590.0 - dome).astype(np.float32)
    av_pos_flat = PerceptionNode._estimate_inbound_approach_vec_3d(
        depth_flat_pos, [205, 125, 435, 355], t_base2cam, fx, fy, cx, cy,
        np.array([260.0, -480.0, -70.0], dtype=np.float64), mode='postick', is_postick=True,
    )
    assert av_pos_flat == [0.0, 0.0, 0.0]

    # 3) Tilted Drink bottle (30 deg along Y) -> inward radial normal approach_vec
    depth_drk = np.full((480, 640), 595.0, dtype=np.float32)
    tilt_d = np.deg2rad(30.0)
    for row in range(150, 330):
        y_base = -480.0 - (row - 240.0) / fy * 520.0
        z_base = -25.0 + (y_base + 480.0) * np.tan(tilt_d)
        depth_drk[row, 285:355] = float(490.0 - z_base)
    av_drk = PerceptionNode._estimate_inbound_approach_vec_3d(
        depth_drk, [280, 145, 360, 335], t_base2cam, fx, fy, cx, cy,
        np.array([260.0, -480.0, -25.0], dtype=np.float64), mode='bottle',
    )
    assert av_drk[1] > 0.35
    assert av_drk[2] < -0.5

    # 4) Leaning Tomato Juice with flat square body + curved/narrow top shoulder (initial p_base drifted onto upper bulge):
    #    _refine_inbound_bottle_body_3d must snap grasp point onto flat body & emit ~30 deg body normal.
    depth_lean = np.full((480, 640), 595.0, dtype=np.float32)
    # Bottle axis in image: row 120 (top/+Y cap) to row 330 (bottom/-Y body) at center x=320
    # Wait: t_base2cam[1,1] = -1, so smaller row => larger Y_base (cap end at +Y, body at -Y)
    tilt_l = np.deg2rad(30.0)
    for row in range(120, 330):
        s_mm = (225.0 - row) * 0.95  # ~-100mm (body base at row 330) to +100mm (cap at row 120)
        y_base = -480.0 + s_mm * np.cos(tilt_l)
        z_plane = -40.0 + s_mm * np.sin(tilt_l)
        if s_mm > 35.0:
            # Upper convex/narrow red-brown shoulder & neck
            half_w_px = max(14, int(round(32 - (s_mm - 35.0) * 0.28)))
            for col in range(320 - half_w_px, 320 + half_w_px):
                bulge = 10.0 * np.cos(((col - 320.0) / max(half_w_px, 1)) * 1.4)
                depth_lean[row, col] = float(490.0 - (z_plane + bulge))
        else:
            # Lower flat square body (63mm wide)
            depth_lean[row, 286:354] = float(490.0 - z_plane)
    refined = PerceptionNode._refine_inbound_bottle_body_3d(
        depth_lean,
        [275, 115, 365, 335],
        np.array([260.0, -420.0, -5.0], dtype=np.float64),  # drifted onto upper shoulder (y=-420)
        0.0,
        t_base2cam,
        fx, fy, cx, cy,
    )
    assert refined is not None
    # Snapped back from shoulder (-420) onto flat square body center (y < -480)
    assert refined['p_base'][1] < -480.0
    assert 24.0 <= refined['tilt_deg'] <= 36.0
