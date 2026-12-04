import json
from threading import Condition, Lock
from unittest.mock import MagicMock

import numpy as np

from store_interfaces.srv import ScanWorkspace
from store_vision.core.world_3d import World3DModel
from store_vision.nodes.perception_node import PerceptionNode


def test_world_3d_multiview_fusion_and_object_clustering():
    model = World3DModel(max_views=3, voxel_size_mm=5.0)
    model.begin_multiview(zone="display")

    h, w = 120, 160
    intrinsics = (200.0, 200.0, 80.0, 60.0)
    t_g2c = np.eye(4, dtype=np.float64)

    # Synthetic tabletop at z_cam = 500mm, with a box object at center (x:60..100, y:45..75) at z_cam = 420mm
    depth = np.full((h, w), 500.0, dtype=np.float32)
    depth[45:75, 60:100] = 420.0
    color = np.full((h, w, 3), 120, dtype=np.uint8)
    color[45:75, 60:100] = [30, 180, 60]

    dets = [
        {"class_name": "pepero_almond_front", "bbox_px": [60, 45, 100, 75], "depth_layer": 2},
    ]

    for dx in (-20.0, 20.0, 0.0):
        t_b2g = np.eye(4, dtype=np.float64)
        t_b2g[:3, 3] = [400.0 + dx, 0.0, 0.0]
        count = model.add_view(
            depth, color, intrinsics, t_b2g, t_g2c,
            detections=dets, stride=2,
        )
        assert count > 0

    snap = model.finalize_multiview()
    assert snap["view_count"] == 3
    assert snap["total_points"] > 0
    assert len(snap["camera_poses"]) == 3
    assert len(snap["objects"]) == 1
    obj = snap["objects"][0]
    assert obj["label"] == "pepero_almond_front"
    assert obj["depth_layer"] == 2
    assert 370.0 <= obj["center"][0] <= 430.0

    payload = model.to_web_payload(max_points=500)
    assert len(payload["points"]) <= 500
    encoded = json.dumps(payload, allow_nan=False)
    assert '"view_count": 3' in encoded


def test_perception_node_multiview_service_flow():
    node = PerceptionNode.__new__(PerceptionNode)
    node._lock = Lock()
    node._frame_ready = Condition(node._lock)
    node._containers = []
    node._latest_depth = np.full((60, 80), 450.0, dtype=np.float32)
    node._latest_color = np.full((60, 80, 3), 200, dtype=np.uint8)
    node._latest_detections = [{"class_name": "postick_front", "bbox_px": [20, 15, 60, 45]}]
    node._intrinsics = (200.0, 200.0, 40.0, 30.0)
    node._has_camera_info = True
    node._t_gripper2camera = np.eye(4, dtype=np.float64)
    node._pose_client = None
    node._scan_transform = np.eye(4, dtype=np.float64)
    node._scan_transform[:3, 3] = [330.0, 0.0, 480.0]
    node._world_3d = World3DModel(max_views=3, voxel_size_mm=6.0)
    node._world_3d_pub = MagicMock()

    res_begin = PerceptionNode.handle_scan(
        node, ScanWorkspace.Request(zone="multiview_begin", run_vlm_inspection=False), ScanWorkspace.Response(),
    )
    assert res_begin.success

    for _ in range(3):
        res_add = PerceptionNode.handle_scan(
            node, ScanWorkspace.Request(zone="multiview_add", run_vlm_inspection=False), ScanWorkspace.Response(),
        )
        assert res_add.success

    res_fin = PerceptionNode.handle_scan(
        node, ScanWorkspace.Request(zone="multiview_finalize", run_vlm_inspection=False), ScanWorkspace.Response(),
    )
    assert res_fin.success
    assert node._world_3d_pub.publish.call_count == 1
    published = json.loads(node._world_3d_pub.publish.call_args[0][0].data)
    assert published["view_count"] == 3
    assert published["total_points"] > 0
    assert len(published["objects"]) == 1


def test_world_3d_partial_zone_update_preserves_outside_points():
    model = World3DModel(max_views=6, voxel_size_mm=6.0)
    h, w = 60, 80
    intrinsics = (200.0, 200.0, 40.0, 30.0)
    t_g2c = np.eye(4, dtype=np.float64)
    depth = np.full((h, w), 400.0, dtype=np.float32)
    color = np.full((h, w, 3), 100, dtype=np.uint8)

    # 1) Global scan: points around x=200 (inbound) and x=600 (display)
    model.begin_multiview(zone="global")
    for cx in (200.0, 600.0):
        t_b2g = np.eye(4, dtype=np.float64)
        t_b2g[:3, 3] = [cx, 0.0, 0.0]
        model.add_view(depth, color, intrinsics, t_b2g, t_g2c, stride=4)
    global_snap = model.finalize_multiview()
    assert global_snap["view_count"] == 2
    assert any(p[0] > 500.0 for p in global_snap["points"])
    assert any(p[0] < 350.0 for p in global_snap["points"])

    # 2) Partial update on inbound zone only -> display points (>500) must remain intact
    model.begin_multiview(zone="inbound")
    t_b2g = np.eye(4, dtype=np.float64)
    t_b2g[:3, 3] = [200.0, 0.0, 0.0]
    model.add_view(depth, color, intrinsics, t_b2g, t_g2c, stride=4)
    partial_snap = model.finalize_multiview(zone_bounds={"x_range": [50.0, 350.0], "y_range": [-200.0, 200.0]})
    assert partial_snap["zone"] == "inbound"
    assert any(p[0] > 500.0 for p in partial_snap["points"])
    assert any(p[0] < 350.0 for p in partial_snap["points"])


def test_multiview_keeps_highest_inlier_forward_xy():
    model = World3DModel()
    h, w = 60, 80
    intrinsics = (200.0, 200.0, 40.0, 30.0)
    t_b2g = np.eye(4, dtype=np.float64)
    t_g2c = np.eye(4, dtype=np.float64)
    depth = np.full((h, w), 400.0, dtype=np.float32)
    color = np.full((h, w, 3), 100, dtype=np.uint8)

    model.begin_multiview(zone="inbound")
    model.add_view(
        depth, color, intrinsics, t_b2g, t_g2c, stride=4,
        detections=[{"class_name": "postick_front", "bbox_px": [20, 10, 60, 50], "forward_xy": [0.0, -1.0], "forward_inliers": 15}],
    )
    model.add_view(
        depth, color, intrinsics, t_b2g, t_g2c, stride=4,
        detections=[{"class_name": "postick_front", "bbox_px": [20, 10, 60, 50], "forward_xy": [0.0, 1.0], "forward_inliers": 80}],
    )
    snap = model.finalize_multiview()
    objs = snap.get("objects", [])
    assert len(objs) == 1
    assert objs[0]["forward_xy"] == [0.0, 1.0]
    assert objs[0]["forward_inliers"] == 80


def test_multiview_majority_keeps_product_back_over_single_noisy_front():
    model = World3DModel(max_views=4, voxel_size_mm=5.0)
    depth = np.full((60, 80), 400.0, dtype=np.float32)
    color = np.full((60, 80, 3), 120, dtype=np.uint8)
    intrinsics = (200.0, 200.0, 40.0, 30.0)
    t_g2c = np.eye(4)
    t_b2g = np.eye(4)

    for lbl in ("product_back", "product_back", "postick_front"):
        model.add_view(
            depth, color, intrinsics, t_b2g, t_g2c,
            detections=[{"class_name": lbl, "bbox_px": [20, 10, 60, 50]}],
        )
    snap = model.finalize_multiview()
    objs = snap.get("objects", [])
    assert len(objs) == 1
    assert objs[0]["label"] == "product_back"
