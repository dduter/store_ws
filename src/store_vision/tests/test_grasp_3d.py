import numpy as np

from store_vision.core.grasp_3d import (
    build_virtual_wall_points,
    plan_3d_grasps_for_object,
)
from store_vision.core.world_3d import _bounded_icp, _fill_masked_depth_holes


def test_fill_masked_depth_holes_recovers_glossy_zeros():
    xs = np.array([10, 11, 12, 13, 10, 11, 12, 13, 11, 12], dtype=np.int32)
    ys = np.array([20, 20, 20, 20, 21, 21, 21, 21, 22, 22], dtype=np.int32)
    ds = np.array([400.0, 0.0, 402.0, 401.0, 399.0, 0.0, 400.0, 401.0, 400.0, 402.0])
    ox, oy, od = _fill_masked_depth_holes(xs, ys, ds, max_depth_mm=1500.0)
    assert len(od) == len(ds)
    assert np.all((od >= 399.0) & (od <= 402.0))


def test_bounded_icp_aligns_small_drift():
    rng = np.random.default_rng(42)
    dst = rng.uniform([100.0, -200.0, 0.0], [300.0, 0.0, 80.0], size=(300, 3))
    drift = np.array([8.0, -5.0, 3.0])
    src = dst + drift
    aligned = _bounded_icp(src, dst, max_corr_mm=25.0, max_trans_mm=15.0)
    err = np.mean(np.linalg.norm(aligned - dst, axis=1))
    assert err < 1.5


def test_pepero_grasp_avoids_virtual_wall_or_neighbor():
    # Box 88x162mm centered at (200, -400, 20), major axis along Y
    xs = np.linspace(156.0, 244.0, 12)
    ys = np.linspace(-481.0, -319.0, 20)
    xg, yg = np.meshgrid(xs, ys)
    obj_xyz = np.stack((xg.ravel(), yg.ravel(), np.full(xg.size, 20.0)), axis=1)

    # Place an obstacle right next to the +X side (at x=265) to test clearance
    obs_x = np.full(40, 265.0)
    obs_y = np.linspace(-450.0, -350.0, 40)
    obs_z = np.full(40, 35.0)
    neighbor = np.stack((obs_x, obs_y, obs_z), axis=1)
    world_xyz = np.vstack((obj_xyz, neighbor))

    cands = plan_3d_grasps_for_object("pepero_almond_front", obj_xyz, world_xyz)
    assert len(cands) > 0
    assert cands[0].open_width_mm == 110.0
    assert cands[0].grasp_width_mm == 76.0


def test_drink_square_bottle_vertical_center_and_perpendicular_yaw():
    # Case 1: Full top + side points of lying square bottle (63x63x180mm) centered at (400, 0, -80)
    xs = np.linspace(310.0, 490.0, 20)
    ys = np.linspace(-31.5, 31.5, 10)
    xg, yg = np.meshgrid(xs, ys)
    top_pts = np.stack((xg.ravel(), yg.ravel(), np.full(xg.size, -48.5)), axis=1)

    zs = np.linspace(-111.5, -48.5, 10)
    xs_s, zs_s = np.meshgrid(xs, zs)
    side_pts = np.stack((xs_s.ravel(), np.full(xs_s.size, 31.5), zs_s.ravel()), axis=1)
    obj_xyz = np.vstack((top_pts, side_pts))

    cands = plan_3d_grasps_for_object("drink_front", obj_xyz, obj_xyz)
    assert len(cands) > 0
    best = cands[0]
    assert best.strategy == "square_bottle_center"
    # Vertical center of [-111.5, -48.5] should be near -80.0mm
    assert -83.0 <= best.center_mm[2] <= -77.0
    assert abs(abs(best.yaw_deg) - 90.0) <= 10.0

    # Case 2: Top surface only (z_top=-48.5) -> falls back to z_top - 31.5 = -80.0mm
    cands_top = plan_3d_grasps_for_object("drink_front", top_pts, top_pts)
    assert len(cands_top) > 0
    assert cands_top[0].strategy == "square_bottle_center"
    assert -82.0 <= cands_top[0].center_mm[2] <= -78.0


def test_drink_cap_direction_from_end_volume():
    # Wide square body at x in [310, 420] (width=63mm, z_top=-48.5), narrow lower cap at x in [420, 490] (width=28mm, z_top=-65)
    bx, by = np.meshgrid(np.linspace(310.0, 420.0, 15), np.linspace(-31.5, 31.5, 10))
    body_top = np.stack((bx.ravel(), by.ravel(), np.full(bx.size, -48.5)), axis=1)
    bz_x, bz_z = np.meshgrid(np.linspace(310.0, 420.0, 15), np.linspace(-111.5, -48.5, 8))
    body_side = np.stack((bz_x.ravel(), np.full(bz_x.size, 31.5), bz_z.ravel()), axis=1)

    cx, cy = np.meshgrid(np.linspace(420.0, 490.0, 10), np.linspace(-14.0, 14.0, 6))
    cap_top = np.stack((cx.ravel(), cy.ravel(), np.full(cx.size, -65.0)), axis=1)

    obj_pos_x = np.vstack((body_top, body_side, cap_top))
    cands_pos = plan_3d_grasps_for_object("drink_front", obj_pos_x, obj_pos_x)
    assert cands_pos and cands_pos[0].forward_xy is not None
    assert cands_pos[0].forward_xy[0] > 0.9
    # Cap at +X (0 deg), T_g2c 180-deg mount -> yaw = +90 deg
    assert abs(cands_pos[0].yaw_deg - 90.0) <= 10.0

    # Mirror around x=400 so cap is at -X
    obj_neg_x = obj_pos_x.copy()
    obj_neg_x[:, 0] = 800.0 - obj_neg_x[:, 0]
    cands_neg = plan_3d_grasps_for_object("drink_front", obj_neg_x, obj_neg_x)
    assert cands_neg and cands_neg[0].forward_xy is not None
    assert cands_neg[0].forward_xy[0] < -0.9
    # Cap at -X (180/-180 deg), T_g2c 180-deg mount -> yaw = -90 deg
    assert abs(cands_neg[0].yaw_deg - (-90.0)) <= 10.0

    from store_vision.core.coordinate_math import approach_vec_to_zyz, closing_yaw_to_inbound_raw_rz
    assert closing_yaw_to_inbound_raw_rz(-142.7, directed=True) == -142.7
    assert closing_yaw_to_inbound_raw_rz(-142.7, directed=False) == 37.3
    assert approach_vec_to_zyz(-35.0, (0.0, 0.0, -1.0)) == (0.0, 180.0, -35.0)
    rx, ry, rz = approach_vec_to_zyz(-35.0, (0.342, 0.0, -0.940))
    from scipy.spatial.transform import Rotation as _Rot
    rot_m = _Rot.from_euler("ZYZ", [rx, ry, rz], degrees=True).as_matrix()
    assert np.allclose(rot_m[:, 2], [0.342, 0.0, -0.940], atol=1e-2)


def test_postick_bag_edge_pinch_avoids_blocked_side():
    # Bag 180x235mm centered at (445, -10, 25)
    xs = np.linspace(355.0, 535.0, 18)
    ys = np.linspace(-127.0, 107.0, 22)
    xg, yg = np.meshgrid(xs, ys)
    zg = 25.0 + 20.0 * np.exp(-((xg - 445.0) ** 2 / 4000.0 + (yg + 10.0) ** 2 / 6000.0))
    obj_xyz = np.stack((xg.ravel(), yg.ravel(), zg.ravel()), axis=1)

    # Virtual wall blocking -X side (x=345)
    walls = build_virtual_wall_points({"x_range": [345.0, 720.0], "y_range": [-250.0, 250.0], "floor_z_mm": 0.0})
    cands = plan_3d_grasps_for_object("postick_front", obj_xyz, obj_xyz, virtual_walls_xyz=walls)
    assert len(cands) > 0
    best = cands[0]
    assert best.strategy == "bag_corner_pinch_45"
    assert best.collision_points == 0
    assert best.center_mm[0] > 375.0
    assert best.center_mm[1] >= -10.0  # prefers top corner (y >= center_y)
    assert best.open_width_mm == 70.0
    assert best.grasp_width_mm == 0.0

    # With pink-arrow forward_xy_hint pointing to -Y (inverted bag), picks -Y top corner
    cands_inv = plan_3d_grasps_for_object(
        "postick_front", obj_xyz, obj_xyz, virtual_walls_xyz=walls, forward_xy_hint=(0.0, -1.0),
    )
    assert cands_inv and cands_inv[0].strategy == "bag_corner_pinch_45"
    assert cands_inv[0].center_mm[1] < -10.0


def test_product_back_auto_routes_by_3d_size():
    # Pepero-sized back (88x162mm) -> box_short_axis
    px, py = np.meshgrid(np.linspace(320.0, 480.0, 16), np.linspace(-44.0, 44.0, 10))
    pep_xyz = np.stack((px.ravel(), py.ravel(), np.full(px.size, -90.0)), axis=1)
    c_pep = plan_3d_grasps_for_object("product_back", pep_xyz, pep_xyz)
    assert c_pep and c_pep[0].strategy == "box_short_axis"

    # Postick-sized back (180x235mm) -> bag_corner_pinch_45
    bx, by = np.meshgrid(np.linspace(300.0, 480.0, 18), np.linspace(-117.0, 117.0, 22))
    pos_xyz = np.stack((bx.ravel(), by.ravel(), np.full(bx.size, -90.0)), axis=1)
    c_pos = plan_3d_grasps_for_object("product_back", pos_xyz, pos_xyz)
    assert c_pos and c_pos[0].strategy == "bag_corner_pinch_45"


def test_extract_main_cluster_strips_leaked_neighbor_points():
    rng = np.random.default_rng(7)
    main_blob = rng.uniform([100.0, -400.0, 20.0], [180.0, -250.0, 40.0], size=(200, 3))
    leaked_blob = rng.uniform([280.0, -400.0, 20.0], [320.0, -350.0, 35.0], size=(30, 3))
    combined = np.vstack((main_blob, leaked_blob))
    from store_vision.core.grasp_3d import extract_main_cluster
    cleaned = extract_main_cluster(combined, eps_mm=24.0)
    assert len(cleaned) == 200
    assert np.max(cleaned[:, 0]) < 200.0


def test_clamped_tilt_and_steep_leaning_vertical_fallback():
    from store_vision.core.grasp_3d import compute_clamped_approach

    # 45 deg tilted surface -> clamped to 30 deg
    n45 = np.array([np.sin(np.deg2rad(45.0)), 0.0, np.cos(np.deg2rad(45.0))])
    app, raw_t, eff_t = compute_clamped_approach(n45, max_tilt_deg=30.0)
    assert 44.0 <= raw_t <= 46.0
    assert eff_t == 30.0
    assert np.isclose(-app[2], np.cos(np.deg2rad(30.0)), atol=1e-2)

    # Steeply leaning box (65 deg) -> vertical top-edge candidate generated
    xs = np.linspace(0.0, 60.0, 12)
    ys = np.linspace(-40.0, 40.0, 10)
    xg, yg = np.meshgrid(xs, ys)
    zg = xg * np.tan(np.deg2rad(65.0))
    obj_xyz = np.stack((xg.ravel() + 200.0, yg.ravel() - 400.0, zg.ravel()), axis=1)
    cands = plan_3d_grasps_for_object("pepero_almond_front", obj_xyz, obj_xyz)
    assert any(c.strategy == "steep_top_edge_vertical" and c.tilt_deg == 0.0 for c in cands)


def test_world_3d_refine_target_view_updates_target_only():
    from store_vision.core.world_3d import World3DModel
    w3d = World3DModel()
    depth = np.full((60, 80), 400.0, dtype=np.float32)
    color = np.full((60, 80, 3), 150, dtype=np.uint8)
    intrinsics = (200.0, 200.0, 40.0, 30.0)
    t_g2c = np.eye(4)
    t_b2g = np.eye(4); t_b2g[:3, 3] = [300.0, -400.0, 0.0]

    w3d.update_single_view(
        depth, color, intrinsics, t_b2g, t_g2c,
        detections=[{"class_name": "pepero_almond_front", "bbox_px": [20, 15, 60, 45]}],
        zone="inbound",
    )
    refined = w3d.refine_target_view(
        depth, color, intrinsics, t_b2g, t_g2c,
        detections=[{"class_name": "pepero_almond_front", "bbox_px": [25, 18, 55, 42]}],
        target_xy_mm=(300.0, -400.0),
    )
    assert len(refined) == 1
    assert refined[0]["id"] == "obj_0"


import pytest


@pytest.mark.parametrize("yaw_deg", [0.0, -35.2, 27.5, -90.0, 90.0, 45.0, -6.3, -44.0, -48.3])
def test_closing_yaw_to_inbound_raw_rz_aligns_tcp_y(yaw_deg):
    from store_vision.core.coordinate_math import closing_yaw_to_inbound_raw_rz, normalize_rz_deg

    raw_rz = closing_yaw_to_inbound_raw_rz(yaw_deg)
    # executor_node applies -brz for inbound downward grasps (with -90 fallback on +90)
    final_rz = -90.0 if abs(raw_rz - 90.0) < 1e-6 else (-raw_rz)
    expected = normalize_rz_deg(-yaw_deg)
    diff = abs((final_rz - expected + 180.0) % 360.0 - 180.0)
    assert min(diff, abs(diff - 180.0)) < 0.2


def test_pepero_full_front_plane_ignores_crumpled_interior_and_prefers_normal():
    # 50 deg leaning Pepero (88x162x23mm) facing +Y/+Z with severely dented interior (-14mm) and rigid edges
    rng = np.random.default_rng(123)
    tilt_rad = np.deg2rad(50.0)
    us = np.linspace(-44.0, 44.0, 15)
    vs = np.linspace(-81.0, 81.0, 23)
    ug, vg = np.meshgrid(us, vs)
    u_flat, v_flat = ug.ravel(), vg.ravel()

    # Rigid edges/corners on plane w=0, interior (|u|<26, |v|<50) deeply crumpled inward
    in_interior = (np.abs(u_flat) < 26.0) & (np.abs(v_flat) < 50.0)
    w_flat = np.where(in_interior, -12.0 + rng.uniform(-5.0, 3.0, size=u_flat.size), rng.uniform(-1.0, 1.0, size=u_flat.size))

    # Plane frame: u along +X, v leaning back (-Y/+Z), normal pointing (+Y, +Z) at 50 deg from +Z
    n_true = np.array([0.0, np.sin(tilt_rad), np.cos(tilt_rad)])
    v_axis = np.array([0.0, -np.cos(tilt_rad), np.sin(tilt_rad)])
    u_axis = np.array([1.0, 0.0, 0.0])
    origin = np.array([285.0, -560.0, -10.0])
    front_pts = origin + u_flat[:, None] * u_axis + v_flat[:, None] * v_axis + w_flat[:, None] * n_true

    # Add narrow 23mm side wall along u=+44
    ws_s, vs_s = np.meshgrid(np.linspace(-23.0, 0.0, 6), vs)
    side_pts = origin + 44.0 * u_axis + vs_s.ravel()[:, None] * v_axis + ws_s.ravel()[:, None] * n_true
    obj_xyz = np.vstack((front_pts, side_pts))

    cands = plan_3d_grasps_for_object("pepero_almond_front", obj_xyz, obj_xyz)
    assert len(cands) > 0
    best = cands[0]
    assert best.strategy == "box_short_axis"
    assert 46.0 <= best.tilt_deg <= 54.0
    assert -16.0 <= best.center_mm[2] <= -4.0


def test_postick_always_grips_outer_corner_or_rim_never_middle_bulge():
    # Postick bag (180x235x57mm) lying on box floor (z=-105) with puffy center (+50mm) and thin wings
    xs = np.linspace(200.0, 380.0, 18)
    ys = np.linspace(-580.0, -345.0, 22)
    xg, yg = np.meshgrid(xs, ys)
    zg = -103.0 + 48.0 * np.exp(-((xg - 290.0) ** 2 / 3200.0 + (yg + 462.5) ** 2 / 4800.0))
    bag_xyz = np.stack((xg.ravel(), yg.ravel(), zg.ravel()), axis=1)

    # Box floor beneath & around bag
    fx, fy = np.meshgrid(np.linspace(120.0, 420.0, 25), np.linspace(-620.0, -340.0, 25))
    floor_xyz = np.stack((fx.ravel(), fy.ravel(), np.full(fx.size, -105.0)), axis=1)
    world_xyz = np.vstack((bag_xyz, floor_xyz))
    walls = build_virtual_wall_points({"x_range": [30.0, 430.0], "y_range": [-640.0, -335.0], "floor_z_mm": -105.0})

    cands = plan_3d_grasps_for_object("postick_front", bag_xyz, world_xyz, virtual_walls_xyz=walls)
    assert len(cands) > 0
    assert all(c.strategy != "bag_top_ridge_pinch" for c in cands)
    best = cands[0]
    assert best.strategy == "bag_corner_pinch_45"
    assert best.center_mm[2] <= -90.0
    corners = np.array([[200.0, -580.0], [380.0, -580.0], [200.0, -345.0], [380.0, -345.0]])
    min_corner_dist = float(np.min(np.linalg.norm(corners - np.array(best.center_mm[:2]), axis=1)))
    assert min_corner_dist <= 12.0
