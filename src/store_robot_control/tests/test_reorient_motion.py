from copy import deepcopy
from pathlib import Path
import ast

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from store_robot_control.core.reorient_motion import (
    ReorientPlanningError, plan_back_tilt_vertical_flip, plan_camera_orbit_scan, plan_edge_pivot_flip,
    plan_gentle_flip, plan_in_place_yaw_90, plan_long_axis_roll_90,
    plan_reorient, plan_two_stage_flip,
)
from store_robot_control.core.safety_guard import SafetyGuard
from conftest import TEST_WORKSPACE


@pytest.fixture
def guard():
    return SafetyGuard(deepcopy(TEST_WORKSPACE))


@pytest.mark.parametrize(("start", "end", "rz"), [(-150, 30, 190), (150, -30, -170)])
def test_flip_both_directions(guard, start, end, rz):
    waypoints = plan_reorient([300, 0, 10, 10], start, guard)
    assert [point.stage for point in waypoints] == [
        "approach", "descend", "grasp", "lift", "flip_180", "place", "release", "retreat",
    ]
    assert [point.pose[2] for point in waypoints] == [260, 15, 15, 220, 220, 15, 15, 260]
    assert [point.j6_deg for point in waypoints] == [start] * 4 + [end] * 4
    assert waypoints[-1].pose[3] == rz


@pytest.mark.parametrize("angle", [0, -30, 30, -151, 151])
def test_no_safe_flip(guard, angle):
    with pytest.raises(ReorientPlanningError) as exc:
        plan_reorient([300, 0, 40, 0], angle, guard)
    assert exc.value.error_code == "J6_LIMIT_VIOLATION"


@pytest.mark.parametrize("bad_pose", [
    [300, 0, float("nan"), 0],
    [300, 0, float("-inf"), 0],
])
def test_non_finite_pose_rejected_before_clamping(guard, bad_pose):
    with pytest.raises(ReorientPlanningError) as exc:
        plan_reorient(bad_pose, -150, guard)
    assert exc.value.error_code == "INVALID_POSE"


@pytest.mark.parametrize("rz", [0.0, -90.0, 90.0, 45.0, -45.0])
@pytest.mark.parametrize("target_z", [15.0, 170.0, 310.0])
def test_two_stage_flip(guard, rz, target_z):
    points = plan_two_stage_flip([350, 20, target_z, rz], guard)
    assert [point.stage for point in points] == [
        "approach", "descend", "grasp", "lift_stage1", "tilt_90", "place_standing",
        "release_stage1", "retreat_stage1", "reapproach_stage2", "descend_stage2",
        "grasp_stage2", "lift_stage2", "lay_down_180", "place_flipped",
        "release_flipped", "retreat",
    ]
    for point in points:
        assert guard.validate_pose(point.pose).ok
        assert guard.check_j6_limit(point.j6_deg)
        assert -150 < point.j6_deg < 150
        assert len(point.orientation_zyz) == 3
    assert points[3].pose[2] == max(260, target_z + 90)
    assert points[5].pose[2] == target_z + 20
    assert points[3].pose[2] > points[5].pose[2] > points[1].pose[2]
    assert points[13].pose[:3] == [350, 20, target_z]
    assert points[0].orientation_zyz == [0.0, 180.0, rz]
    assert points[3].orientation_zyz == [0.0, 180.0, 0.0]
    assert points[4].orientation_zyz == points[12].orientation_zyz == [90.0, 90.0, 90.0]
    assert [point.stage for point in points if point.check_grip] == ["grasp", "grasp_stage2"]
    assert [point.stage for point in points if point.action == "release"] == [
        "release_stage1", "release_flipped",
    ]


def test_two_stage_flip_negative_y_tilts_toward_negative_y(guard):
    points = plan_two_stage_flip([350, -100, 40, 30], guard)
    assert points[4].orientation_zyz == points[12].orientation_zyz == [-90.0, 90.0, -90.0]
    assert points[8].pose[:2] == [350, -135]


@pytest.mark.parametrize("target_z", [311.0, 390.0, 400.0])
def test_two_stage_flip_rejects_insufficient_lift_headroom(guard, target_z):
    with pytest.raises(ReorientPlanningError) as exc:
        plan_two_stage_flip([350, 20, target_z, 0.0], guard)
    assert exc.value.error_code == "OUT_OF_REACH"


def test_two_stage_flip_reapproach_falls_back_at_boundary(guard):
    points = plan_two_stage_flip([350, 420, 40, 0], guard)
    assert points[8].pose[:2] == [350, 420]


@pytest.mark.parametrize(("pose", "code"), [
    ([350, 0, float("nan"), 0], "INVALID_POSE"),
    ([350, 0, 40, float("inf")], "INVALID_POSE"),
    ([350, 0, 401, 0], "OUT_OF_REACH"),
    ([350, 0, 14, 0], "Z_MIN_VIOLATION"),
])
def test_two_stage_flip_rejects_invalid_pose(guard, pose, code):
    with pytest.raises(ReorientPlanningError) as exc:
        plan_two_stage_flip(pose, guard)
    assert exc.value.error_code == code


def test_core_has_no_ros_imports():
    core = Path(__file__).resolve().parents[1] / "store_robot_control" / "core"
    forbidden = {"rclpy", "store_interfaces"}
    for path in core.rglob("*.py"):
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            if isinstance(node, ast.Import):
                assert all(alias.name.split(".")[0] not in forbidden for alias in node.names), path
            elif isinstance(node, ast.ImportFrom) and node.module:
                assert node.module.split(".")[0] not in forbidden, path


@pytest.mark.parametrize("j5, delta", [(90.0, -40.0), (-90.0, 40.0), (0.0, -40.0)])
def test_gentle_flip(guard, j5, delta):
    points = plan_gentle_flip([350.0, 20.0, 200.0, 25.0], j5, 30.0, guard)
    assert [point.stage for point in points] == [
        "approach", "descend", "grasp", "lift", "gentle_tilt_j5",
        "place_flip", "release_flip", "lift_after_flip", "restore_j5", "retreat",
    ]
    assert points[0].pose[2] == 280
    assert points[1].pose[2] == points[2].pose[2] == 200
    assert points[3].pose[2] == 290
    assert points[4].pose[2] > 290
    assert points[5].pose[2] == points[6].pose[2] == 255
    assert points[7].pose[2] == points[4].pose[2]
    assert points[8].pose[2] == 290
    assert points[9].pose[2] == 280
    assert points[2].check_grip
    assert points[4].action == points[8].action == "move_joint_j5"
    assert points[4].j5_delta_deg == -points[8].j5_delta_deg == delta
    assert points[6].action == "release"
    assert all(point.j6_deg == 30 and point.orientation_zyz is None for point in points)


@pytest.mark.parametrize("x,z,j5,j6,kwargs,code", [
    (350, 10, 90, 0, {}, "Z_MIN_VIOLATION"),
    (350, 320, 90, 0, {}, "OUT_OF_REACH"),
    (350, 260, 90, 0, {}, "OUT_OF_REACH"),   # lift_z(350) + J5 원호 상승(~56mm) > z_max(400)
    (600, 40, 90, 0, {}, "OUT_OF_REACH"),    # x(600) + J5 원호 전방(~154mm) > x_max(720)
    (350, 40, 126, 0, {}, "OUT_OF_REACH"),
    (350, 40, 90, 151, {}, "J6_LIMIT_VIOLATION"),
    (350, 40, float("nan"), 0, {}, "INVALID_POSE"),
    (350, 40, 90, 0, {"tilt_deg": 56}, "INVALID_POSE"),
    (350, 40, 90, 0, {"flip_lift_delta_mm": 0}, "INVALID_POSE"),
])
def test_gentle_flip_rejects_invalid_plan(guard, x, z, j5, j6, kwargs, code):
    with pytest.raises(ReorientPlanningError) as exc:
        plan_gentle_flip([x, 20, z, 0], j5, j6, guard, **kwargs)
    assert exc.value.error_code == code


@pytest.mark.parametrize(("j5", "delta"), [(90.0, -35.0), (-90.0, 35.0)])
def test_edge_pivot_flip(guard, j5, delta):
    points = plan_edge_pivot_flip([332.5, 0.0, 40.0, 25.0], j5, 30.0, guard)
    assert [point.stage for point in points] == [
        "approach", "descend", "grasp", "pivot_lift", "pivot_tilt_j5",
        "drag_over", "release_flip", "lift_after_flip", "restore_j5", "retreat",
    ]
    assert points[0].pose == [297.5, 0.0, 260.0, 25.0]
    assert points[1].pose == points[2].pose == [297.5, 0.0, 40.0, 25.0]
    assert points[2].action == "grasp" and points[2].check_grip
    assert points[3].pose == points[8].pose == [315.0, 0.0, 110.0, 25.0]
    assert points[4].pose == pytest.approx([522.061630, 0.0, 175.286122, 25.0], abs=1e-3)
    assert points[4].action == points[8].action == "move_joint_j5"
    assert (points[4].j5_delta_deg, points[8].j5_delta_deg) == (delta, -delta)
    assert points[5].pose == points[6].pose == pytest.approx([577.061630, 0.0, 65.0, 25.0], abs=1e-3)
    assert points[6].action == "release"
    assert points[7].pose == pytest.approx([577.061630, 0.0, 175.286122, 25.0], abs=1e-3)
    assert points[9].pose == [332.5, 0.0, 260.0, 25.0]
    assert all(point.j6_deg == 30.0 for point in points)


@pytest.mark.parametrize("j5", [54.0, -54.0, 30.0, -30.0, 126.0])
def test_edge_pivot_flip_rejects_unsafe_j5(guard, j5):
    with pytest.raises(ReorientPlanningError) as exc:
        plan_edge_pivot_flip([332.5, 0.0, 40.0, 0.0], j5, 0.0, guard)
    assert exc.value.error_code == "OUT_OF_REACH"


@pytest.mark.parametrize("x", [500.0, 550.0])
def test_edge_pivot_flip_rejects_workspace_boundary(guard, x):
    with pytest.raises(ReorientPlanningError) as exc:
        plan_edge_pivot_flip([x, 0.0, 40.0, 0.0], 90.0, 0.0, guard)
    assert exc.value.error_code == "OUT_OF_REACH"


@pytest.mark.parametrize("kwargs", [{"drag_forward_mm": float("inf")}, {"min_j5_abs_deg": 14.0}])
def test_edge_pivot_flip_rejects_invalid_settings(guard, kwargs):
    with pytest.raises(ReorientPlanningError) as exc:
        plan_edge_pivot_flip([332.5, 0.0, 40.0, 0.0], 90.0, 0.0, guard, **kwargs)
    assert exc.value.error_code == "INVALID_POSE"


def test_edge_pivot_flip_rejects_j6_limit(guard):
    with pytest.raises(ReorientPlanningError) as exc:
        plan_edge_pivot_flip([332.5, 0.0, 40.0, 0.0], 90.0, 151.0, guard)
    assert exc.value.error_code == "J6_LIMIT_VIOLATION"


def test_back_tilt_vertical_flip_plan(guard):
    points = plan_back_tilt_vertical_flip([350, 20, 40, 0], 150, guard)
    assert [point.stage for point in points] == [
        "approach_back", "descend_back", "grasp", "lift_back", "mid_upright",
        "flip_over", "release_flip", "lift_after_flip", "retreat",
    ]
    assert [point.action for point in points] == [
        "move_joint_ik", "move_joint_ik", "grasp", "move_joint_ik", "move_joint_ik",
        "move_joint_ik", "release", "move_joint_ik", "move_linear",
    ]
    assert [point.stage for point in points if point.check_grip] == ["grasp"]
    assert points[0].pose == pytest.approx([350, -45, 205, 0])
    assert points[1].pose == points[2].pose == pytest.approx([350, -45, 40, 0])
    assert points[0].pose == points[3].pose
    assert points[4].pose == pytest.approx([350, 20, 185, 0])
    assert points[5].pose == pytest.approx([350, 165, 155, 0])
    assert points[5].pose == points[6].pose
    assert points[4].pose == points[7].pose
    assert points[8].pose == [350, 20, 260, 0]

    # 소각도 회전(rz=25°) 시 Doosan 하향 ZYZ 공구 Y축 (+sin, +cos) 기준으로 -Y 끝단과 +Y 넘기기가 회전하는지 확인
    rotated = plan_back_tilt_vertical_flip([350, 20, 40, 25], 150, guard)
    assert rotated[0].pose[:2] == pytest.approx([322.529812, -38.910006], abs=1e-3)
    assert rotated[5].pose[:2] == pytest.approx([411.279650, 151.414630], abs=1e-3)


@pytest.mark.parametrize(("lift_delta_mm", "lift_z"), [(110.0, 150.0), (20.0, 90.0)])
def test_postick_x_entry_vertical_flip_plan(guard, lift_delta_mm, lift_z):
    points = plan_back_tilt_vertical_flip(
        [350, 20, 40, 0], 0, guard, entry_axis="x",
        corner_x_offset_mm=75.0, edge_offset_mm=114.0, back_tilt_deg=50.0,
        fwd_tilt_deg=60.0, lift_delta_mm=lift_delta_mm, mid_z_delta_mm=275.0,
        release_z_delta_mm=125.0, sweep_y_mm=180.0,
    )
    poses = {point.stage: point.pose for point in points}
    assert poses["approach_back"] == poses["lift_back"] == pytest.approx([425, -94, lift_z, 0])
    assert poses["mid_upright"] == pytest.approx([425, -8.5, 315, 0])
    assert poses["flip_over"] == pytest.approx([425, 171.5, 165, 0])


@pytest.mark.parametrize(("target", "j6", "params", "code"), [
    ([721, 0, 40, 0], 0, {}, "OUT_OF_REACH"),
    ([350, -390, 40, 0], 0, {}, "OUT_OF_REACH"),
    ([350, 300, 40, 0], 0, {}, "OUT_OF_REACH"),
    ([350, 0, 400, 0], 0, {}, "OUT_OF_REACH"),
    ([350, 0, 350, 0], 0, {}, "OUT_OF_REACH"),
    ([350, 0, 14, 0], 0, {}, "Z_MIN_VIOLATION"),
    ([350, 0, 40, 90], 0, {}, "INVALID_POSE"),
    ([350, 0, 40, -35], 0, {}, "INVALID_POSE"),
    ([350, 0, 40, 0], 151, {}, "J6_LIMIT_VIOLATION"),
    ([350, 0, 40, 0], 0, {"back_tilt_deg": -1.0}, "INVALID_POSE"),
    ([350, 0, 40, 0], 0, {"back_tilt_deg": 76.0}, "INVALID_POSE"),
    ([350, 0, 40, 0], 0, {"entry_axis": "z"}, "INVALID_POSE"),
    ([350, 0, 40, 0], 0, {"fwd_tilt_deg": 19.0}, "INVALID_POSE"),
    ([350, 0, 40, 0], 0, {"mid_tilt_deg": 61}, "INVALID_POSE"),
    ([350, 0, 40, 0], 0, {"fwd_tilt_deg": 96}, "INVALID_POSE"),
    ([350, 0, 40, 0], 0, {"edge_offset_mm": 0}, "INVALID_POSE"),
    ([350, 0, 40, 0], 0, {"sweep_y_mm": -1}, "INVALID_POSE"),
    ([350, 0, 40, 0], 0, {"lift_delta_mm": float("inf")}, "INVALID_POSE"),
    ([350, 0, 40, 0], 0, {"mid_z_delta_mm": -1}, "INVALID_POSE"),
    ([350, 0, 40, 0], 0, {"release_z_delta_mm": float("nan")}, "INVALID_POSE"),
])
def test_back_tilt_vertical_flip_rejects_unsafe_plan(guard, target, j6, params, code):
    with pytest.raises(ReorientPlanningError) as exc:
        plan_back_tilt_vertical_flip(target, j6, guard, **params)
    assert exc.value.error_code == code

@pytest.mark.parametrize("current, expected", [(20.0, -70.0), (-20.0, 70.0), (60.0, -30.0), (0.0, 90.0)])
def test_in_place_yaw_90(guard, current, expected):
    points = plan_in_place_yaw_90([350, 20, 40, 15], current, guard)
    assert len(points) == 8
    assert (points[4].stage, points[4].action, points[4].j6_deg) == ("rotate_90", "move_joint_j6", expected)
    assert points[-1].pose[3] == 15 + expected - current
    assert points[2].check_grip
    assert all(guard.validate_pose(point.pose).ok for point in points)


@pytest.mark.parametrize("x", [275.1, 300.0, 420.0])
@pytest.mark.parametrize("rz", [-90, -23, 0, 48, 90])
def test_long_axis_roll_preserves_tool_y(guard, x, rz):
    points = plan_long_axis_roll_90([x, 20, 180, rz], guard)
    assert [point.stage for point in points] == [
        "approach", "tilt_approach", "descend", "grasp", "lift", "roll_mid", "roll_90",
        "place_rolled", "release", "retract_off_cap", "retreat",
    ]
    assert [point.pose[2] for point in points[:9]] == [260, 260, 180, 180, 240, 240, 240, 190, 190]
    assert points[9].pose[2] > points[8].pose[2]
    assert points[10].pose[2] == 260
    assert points[3].check_grip and points[8].action == "release"
    assert points[6].pose[0] == pytest.approx(x)
    end_rz = rz - 90.0 if rz >= 0.0 else rz + 90.0
    yaw_delta = end_rz - rz
    start = Rotation.from_euler("ZYZ", points[1].orientation_zyz, degrees=True)
    mid = Rotation.from_euler("ZYZ", points[5].orientation_zyz, degrees=True)
    end = Rotation.from_euler("ZYZ", points[6].orientation_zyz, degrees=True)
    expected_mid = (
        Rotation.from_euler("Z", -yaw_delta / 2.0, degrees=True)
        * start
        * Rotation.from_euler("Y", -37.5, degrees=True)
    )
    expected_end = (
        Rotation.from_euler("Z", -yaw_delta, degrees=True)
        * start
        * Rotation.from_euler("Y", -75.0, degrees=True)
    )
    np.testing.assert_allclose(mid.as_matrix(), expected_mid.as_matrix(), atol=1e-12)
    np.testing.assert_allclose(end.as_matrix(), expected_end.as_matrix(), atol=1e-12)
    for point in points:
        rot = Rotation.from_euler("ZYZ", point.orientation_zyz, degrees=True)
        assert rot.as_matrix()[2, 2] < -0.3  # 손목이 수평(0) 이하로 내려오지 않고 상방 여유를 유지
    assert [point.stage for point in points if point.action == "move_joint_6d"] == [
        "tilt_approach", "roll_mid", "roll_90", "retreat",
    ]
    assert [point.stage for point in points if point.action == "move_linear"] == [
        "approach", "descend", "lift", "place_rolled", "retract_off_cap",
    ]
    assert points[-1].orientation_zyz == [0, 180, end_rz]
    assert all(guard.validate_pose(point.pose).ok for point in points)


def test_long_axis_roll_retract_falls_back_at_boundary(guard):
    boundary = plan_long_axis_roll_90([300, -420, 180, 0], guard, retract_mm=900.0)
    retract_b = next(point for point in boundary if point.stage == "retract_off_cap")
    assert retract_b.pose[2] == 240.0

    # 상방 여유가 retract_mm보다 작아도 후퇴 벡터가 -toolZ와 정확히 공선이어야 합니다.
    clamped = plan_long_axis_roll_90([300, 0, 180, 0], guard, retract_mm=900.0)
    place = next(point for point in clamped if point.stage == "place_rolled")
    retract_c = next(point for point in clamped if point.stage == "retract_off_cap")
    assert retract_c.pose[2] == pytest.approx(260.0)
    delta = np.array(retract_c.pose[:3]) - np.array(place.pose[:3])
    neg_tool_z = -Rotation.from_euler("ZYZ", place.orientation_zyz, degrees=True).as_matrix()[:, 2]
    np.testing.assert_allclose(delta / np.linalg.norm(delta), neg_tool_z, atol=1e-12)


@pytest.mark.parametrize("pose, kwargs, code", [
    ([350, 20, 40, 91], {}, "INVALID_POSE"),
    ([350, 20, 40, 0], {"roll_deg": 101}, "INVALID_POSE"),
    ([350, 20, 40, 0], {"roll_deg": float("nan")}, "INVALID_POSE"),
    ([350, 20, 40, 0], {"pre_tilt_deg": -1}, "INVALID_POSE"),
    ([350, 20, 40, 0], {"pre_tilt_deg": 90}, "INVALID_POSE"),
    ([350, 20, 40, 0], {"roll_deg": 100, "pre_tilt_deg": 5}, "INVALID_POSE"),
    ([350, 20, 40, 0], {"lift_delta_mm": 0}, "INVALID_POSE"),
    ([350, 20, 40, 0], {"release_z_offset_mm": -1}, "INVALID_POSE"),
    ([350, 20, 40, 0], {"retract_mm": -1}, "INVALID_POSE"),
    ([350, 20, 350, 0], {}, "OUT_OF_REACH"),
    ([350, 20, 40, 0], {"release_z_offset_mm": 61}, "OUT_OF_REACH"),
    ([350, 20, 10, 0], {}, "Z_MIN_VIOLATION"),
])
def test_long_axis_roll_rejects_invalid_plan(guard, pose, kwargs, code):
    with pytest.raises(ReorientPlanningError) as exc:
        plan_long_axis_roll_90(pose, guard, **kwargs)
    assert exc.value.error_code == code


def test_camera_orbit_geometry(guard):
    guard.bounds["x_min"] = 100.0
    target = [275.1, 0.1, 15.0, 0.0]
    points = plan_camera_orbit_scan(target, guard)
    assert [p.stage for p in points] == ["approach_orbit", "orbit_45", "orbit_67.5", "orbit_90"]
    assert all(p.action == "move_joint_6d" for p in points)
    assert points[0].pose[:2] == points[1].pose[:2]
    assert points[0].orientation_zyz == points[1].orientation_zyz
    assert points[0].pose[2] == pytest.approx(points[1].pose[2] + 120.0)
    for point, phi in zip(points[1:], (135, 112.5, 90)):
        tcp = np.asarray(point.pose[:3])
        tool = Rotation.from_euler("ZYZ", point.orientation_zyz, degrees=True).as_matrix()
        camera = tcp + tool @ [32.75, 78.03, -216.29]
        delta = camera[:2] - target[:2]
        assert np.linalg.norm(delta) == pytest.approx(310.0)
        assert np.degrees(np.arctan2(delta[1], delta[0])) == pytest.approx(phi)
        assert camera[2] == pytest.approx(270.0)
        ray = np.array([*target[:2], 95.0]) - camera
        assert tool[:, 2] == pytest.approx(ray / np.linalg.norm(ray))
        assert -tool[2, 1] < 0.0
        assert np.linalg.norm(tcp[:2] - target[:2]) >= 120.0
        assert tcp[2] >= 50.0
        assert guard.validate_pose(point.pose).ok


@pytest.mark.parametrize("kwargs", [
    {"orbit_radius_mm": 179.0}, {"orbit_z_mm": float("nan")}, {"aim_z_mm": 270.0},
    {"start_angle_deg": 0.0}, {"start_angle_deg": 91.0}, {"end_angle_deg": 136.0},
    {"num_steps": 1}, {"num_steps": 2.5}, {"approach_z_mm": float("inf")},
    {"cam_offset_xyz_mm": (0, 0)}, {"cam_offset_xyz_mm": (0, float("nan"), 0)},
])
def test_camera_orbit_invalid_settings(guard, kwargs):
    with pytest.raises(ReorientPlanningError) as exc:
        plan_camera_orbit_scan([350, 0, 15, 0], guard, **kwargs)
    assert exc.value.error_code == "INVALID_POSE"


def test_camera_orbit_workspace_fallback(guard):
    target = [400, 390, 15, 0]
    points = plan_camera_orbit_scan(target, guard)
    assert all(point.pose[1] < target[1] for point in points)
    assert all(guard.validate_pose(point.pose).ok for point in points)
    guard.bounds["y_min"] = 380
    with pytest.raises(ReorientPlanningError) as exc:
        plan_camera_orbit_scan(target, guard)
    assert exc.value.error_code == "OUT_OF_REACH"


def test_camera_orbit_prefers_negative_y_for_deep_target(guard):
    target = [400, -200, 15, 0]
    points = plan_camera_orbit_scan(target, guard)
    assert all(point.pose[1] < target[1] for point in points)
