from dataclasses import dataclass
from math import atan2, cos, degrees, hypot, isfinite, radians, sin
from typing import Optional

from .safety_guard import SafetyGuard


@dataclass
class MotionWaypoint:
    stage: str
    pose: list[float]
    j6_deg: float
    orientation_zyz: Optional[list[float]] = None
    action: str = "move_linear"
    check_grip: bool = False
    j5_delta_deg: float = 0.0


class ReorientPlanningError(ValueError):
    def __init__(self, error_code, message):
        super().__init__(message)
        self.error_code = error_code


def camera_orbit_options(config):
    """실행기와 모의 로봇이 같은 궤도 설정을 사용합니다."""
    keys = {
        "orbit_radius_mm": "radius_mm",
        "orbit_z_mm": "z_mm",
        "aim_z_mm": "aim_z_mm",
        "start_angle_deg": "start_deg",
        "end_angle_deg": "end_deg",
        "num_steps": "steps",
        "approach_z_mm": "approach_z_mm",
    }
    return {arg: config[key] for arg, suffix in keys.items()
            if (key := f"camera_orbit_{suffix}") in config}


def plan_camera_orbit_scan(
    target_pose, safety_guard: SafetyGuard, *, orbit_radius_mm=310.0,
    orbit_z_mm=270.0, aim_z_mm=95.0, start_angle_deg=45.0,
    end_angle_deg=90.0, num_steps=3, approach_z_mm=210.0,
    cam_offset_xyz_mm=(32.75, 78.03, -216.29),
):
    """세워진 병의 라벨을 향하는 비접촉 카메라 궤도를 계산합니다."""
    check = safety_guard.validate_pose(target_pose)
    if not check.ok:
        raise ReorientPlanningError(check.error_code, check.message)
    x, y, _, _ = check.clamped_pose
    try:
        ox, oy, oz = map(float, cam_offset_xyz_mm)
        radius, height, aim, start, end, approach = map(float, (
            orbit_radius_mm, orbit_z_mm, aim_z_mm,
            start_angle_deg, end_angle_deg, approach_z_mm,
        ))
    except (TypeError, ValueError, OverflowError) as exc:
        raise ReorientPlanningError("INVALID_POSE", "카메라 궤도 설정에 숫자가 필요합니다.") from exc
    if (not all(map(isfinite, (ox, oy, oz, radius, height, aim, start, end, approach)))
            or radius < 180.0 or not 0.0 < start <= end <= 135.0
            or not isinstance(num_steps, int) or isinstance(num_steps, bool) or num_steps < 2
            or height <= aim or approach < 50.0):
        raise ReorientPlanningError("INVALID_POSE", "카메라 궤도 설정이 허용 범위를 벗어났습니다.")

    def waypoint(stage, xyz, orientation):
        check = safety_guard.validate_pose([*xyz, orientation[2]])
        if not check.ok:
            raise ReorientPlanningError(check.error_code, check.message)
        if xyz[2] < 50.0 or hypot(xyz[0] - x, xyz[1] - y) < 120.0:
            raise ReorientPlanningError("OUT_OF_REACH", "카메라 궤도의 TCP 여유가 부족합니다.")
        return MotionWaypoint(stage, check.clamped_pose, 0.0, orientation, action="move_joint_6d")

    def orbit(side):
        distance = hypot(radius, height - aim)
        horizontal, down = radius / distance, (height - aim) / distance
        points = []
        for index in range(num_steps):
            angle = start + (end - start) * (index / (num_steps - 1))
            phi = radians(side * (180.0 - angle))
            hx, hy = -cos(phi), -sin(phi)
            # 카메라 +Y는 tool -Y입니다. tool +Y를 위로 향하게 합니다.
            tx = (-hy, hx, 0.0)
            ty = (hx * down, hy * down, horizontal)
            tz = (hx * horizontal, hy * horizontal, -down)
            camera = (x - radius * hx, y - radius * hy, height)
            tcp = [p - (ox * a + oy * b + oz * c)
                   for p, a, b, c in zip(camera, tx, ty, tz)]
            # toolZ 방향에서 ZYZ의 처음 두 각을 얻습니다. toolX가 수평이므로 마지막 각은 90도입니다.
            orientation = [degrees(atan2(hy, hx)), degrees(atan2(horizontal, -down)), 90.0]
            points.append(waypoint(f"orbit_{angle:g}", tcp, orientation))
        first = points[0]
        approach_z = min(safety_guard.bounds["z_max"], max(approach, first.pose[2] + 120.0))
        if approach_z < approach or approach_z <= first.pose[2]:
            raise ReorientPlanningError("OUT_OF_REACH", "카메라 접근 높이의 여유가 부족합니다.")
        return [waypoint("approach_orbit", [*first.pose[:2], approach_z], first.orientation_zyz), *points]

    side = 1.0 if y >= -100.0 else -1.0
    try:
        return orbit(side)
    except ReorientPlanningError as preferred_error:
        try:
            return orbit(-side)
        except ReorientPlanningError:
            raise preferred_error from None


def plan_reorient(target_pose, current_j6_deg: float, safety_guard: SafetyGuard):
    return plan_in_place_yaw(target_pose, current_j6_deg, safety_guard)


def plan_in_place_yaw_90(target_pose, current_j6_deg: float, safety_guard: SafetyGuard):
    return plan_in_place_yaw(target_pose, current_j6_deg, safety_guard, yaw_delta_deg=90.0)


def plan_in_place_yaw(target_pose, current_j6_deg: float, safety_guard: SafetyGuard,
                      yaw_delta_deg=180.0):
    try:
        x, y, target_z, rz = map(float, target_pose)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ReorientPlanningError("INVALID_POSE", "유한한 좌표 4개가 필요합니다.") from exc
    if not all(map(isfinite, (x, y, target_z, rz, float(current_j6_deg)))):
        raise ReorientPlanningError("INVALID_POSE", "좌표와 J6 각도는 유한해야 합니다.")
    guard = safety_guard
    z = max(guard.z_min_at(x, y), target_z)
    lift_z = guard.poses["reorient_lift_z_mm"]
    if not guard.check_j6_limit(current_j6_deg):
        raise ReorientPlanningError("J6_LIMIT_VIOLATION", "현재 J6 각도가 허용 범위를 벗어났습니다.")
    deltas = [
        delta for delta in (yaw_delta_deg, -yaw_delta_deg)
        if guard.j6_min_deg < current_j6_deg + delta < guard.j6_max_deg
    ]
    if not deltas:
        raise ReorientPlanningError(
            "J6_LIMIT_VIOLATION", f"허용 범위 내에서 J6를 {yaw_delta_deg:g}도 회전할 수 없습니다.",
        )
    delta = min(deltas, key=lambda value: abs(current_j6_deg + value))
    final_j6 = current_j6_deg + delta
    stage = "flip_180" if yaw_delta_deg == 180.0 else f"rotate_{yaw_delta_deg:g}"
    if lift_z < z:
        raise ReorientPlanningError("OUT_OF_REACH", "회전 높이가 배치 높이보다 낮습니다.")
    waypoints = [
        MotionWaypoint("approach", [x, y, guard.safe_transit_z(z), rz], current_j6_deg),
        MotionWaypoint("descend", [x, y, z, rz], current_j6_deg),
        MotionWaypoint("grasp", [x, y, z, rz], current_j6_deg, action="grasp", check_grip=True),
        MotionWaypoint("lift", [x, y, lift_z, rz], current_j6_deg),
        MotionWaypoint(stage, [x, y, lift_z, rz + delta], final_j6, action="move_joint_j6"),
        MotionWaypoint("place", [x, y, z, rz + delta], final_j6),
        MotionWaypoint("release", [x, y, z, rz + delta], final_j6, action="release"),
        MotionWaypoint("retreat", [x, y, guard.safe_transit_z(z), rz + delta], final_j6),
    ]
    for waypoint in waypoints:
        check = guard.validate_pose(waypoint.pose)
        if not check.ok:
            raise ReorientPlanningError(check.error_code, check.message)
    return waypoints


def _wrap180(angle: float) -> float:
    wrapped = (angle + 180.0) % 360.0 - 180.0
    return 180.0 if abs(wrapped + 180.0) < 1e-9 else wrapped


def _xz_tilt_zyz(rz_deg: float, alpha_deg: float) -> list[float]:
    """R_y(180°) @ R_z(rz) @ R_y(-alpha) 의 동등한 ZYZ 표현.

    rz=0일 때 toolY=[0, 1, 0](병 길이축), toolZ=[+sin(alpha), 0, -cos(alpha)]로
    X-Z 평면에서 J5 각도를 조향해 뚜껑을 잡은 병을 길이축 중심으로 회전시킵니다.
    """
    if abs(alpha_deg) < 1e-9:
        return [0.0, 180.0, rz_deg]
    if alpha_deg > 0.0:
        return [_wrap180(-rz_deg), 180.0 - alpha_deg, 0.0]
    return [_wrap180(180.0 - rz_deg), 180.0 + alpha_deg, 180.0]


def plan_long_axis_roll_90(target_pose, safety_guard: SafetyGuard, lift_delta_mm=60.0,
                           release_z_offset_mm=10.0, roll_deg=75.0, pre_tilt_deg=40.0,
                           retract_mm=55.0):
    guard = safety_guard
    check = guard.validate_pose(target_pose)
    if not check.ok:
        raise ReorientPlanningError(check.error_code, check.message)
    x, y, target_z, rz = check.clamped_pose
    try:
        lift_delta_mm, release_z_offset_mm, roll_deg, pre_tilt_deg, retract_mm = map(
            float, (lift_delta_mm, release_z_offset_mm, roll_deg, pre_tilt_deg, retract_mm),
        )
    except (TypeError, ValueError, OverflowError) as exc:
        raise ReorientPlanningError("INVALID_POSE", "회전 각도와 높이 오프셋은 숫자여야 합니다.") from exc
    if (not all(map(isfinite, (lift_delta_mm, release_z_offset_mm, roll_deg, pre_tilt_deg, retract_mm)))
            or not 0.0 < roll_deg <= 100.0 or not 0.0 <= pre_tilt_deg < roll_deg
            or lift_delta_mm <= 0.0 or release_z_offset_mm < 0.0
            or retract_mm < 0.0 or abs(rz) > 90.0):
        raise ReorientPlanningError("INVALID_POSE", "길이축 회전에 필요한 각도와 높이 오프셋이 잘못되었습니다.")

    z_min = guard.z_min_at(x, y)
    z_grasp = max(z_min, target_z)
    transit_z = guard.safe_transit_z(z_grasp)
    lift_z = z_grasp + lift_delta_mm
    z_release = max(z_min + release_z_offset_mm, z_grasp + release_z_offset_mm)
    if max(lift_z, transit_z) > guard.bounds["z_max"] or lift_z <= z_release:
        raise ReorientPlanningError("OUT_OF_REACH", "길이축 회전에 필요한 상승 여유를 확보할 수 없습니다.")

    # 세로(rz=0°)로 놓인 병을 먼저 +X 방향 크게(-pre_tilt_deg, 예: -50°) 기울여 잡은 뒤,
    # 들어 올린 직후부터 J1 조향으로 가로(end_rz=rz±90°)로 돌리며 반대쪽 작게(+20°) 놓아 굴려 뒤집습니다.
    start_alpha = -pre_tilt_deg
    end_alpha = start_alpha + roll_deg
    if max(abs(start_alpha), abs(end_alpha)) > 70.0:
        raise ReorientPlanningError(
            "INVALID_POSE", "길이축 회전 시작·종료 기울기는 수직 기준 ±70도 이내여야 합니다.",
        )
    mid_alpha = (start_alpha + end_alpha) / 2.0

    start_rz = rz
    end_rz = rz - 90.0 if rz >= 0.0 else rz + 90.0
    mid_rz = (start_rz + end_rz) / 2.0

    top_down_start = [0.0, 180.0, start_rz]
    top_down_end = [0.0, 180.0, end_rz]
    start_zyz = _xz_tilt_zyz(start_rz, start_alpha)
    mid_zyz = _xz_tilt_zyz(mid_rz, mid_alpha)
    end_zyz = _xz_tilt_zyz(end_rz, end_alpha)

    # 해제 후 -toolZ 방향(대각선 상방)으로 부드럽게 빼내어 병과 간섭을 방지합니다.
    end_rz_rad = radians(end_rz)
    ux_end, uy_end = cos(end_rz_rad), -sin(end_rz_rad)
    end_rad = radians(end_alpha)
    cos_end = cos(end_rad)
    max_retract = (transit_z - z_release) / cos_end if cos_end > 1e-6 else retract_mm
    eff_retract = min(retract_mm, max(0.0, max_retract))
    x_ret = x - eff_retract * sin(end_rad) * ux_end
    y_ret = y - eff_retract * sin(end_rad) * uy_end
    z_ret = z_release + eff_retract * cos_end
    if not guard.validate_pose([x_ret, y_ret, z_ret, end_zyz[2]]).ok:
        x_ret, y_ret, z_ret = x, y, max(lift_z, z_release)

    def waypoint(stage, px, py, z, orientation, action="move_linear", *, check_grip=False):
        pose = [px, py, z, orientation[2]]
        check = guard.validate_pose(pose)
        if not check.ok:
            raise ReorientPlanningError(check.error_code, check.message)
        return MotionWaypoint(stage, pose, start_rz, orientation.copy(), action, check_grip)

    waypoints = [waypoint("approach", x, y, transit_z, top_down_start)]
    if abs(start_alpha) > 1e-9:
        waypoints.append(waypoint("tilt_approach", x, y, transit_z, start_zyz, "move_joint_6d"))
    waypoints.extend([
        waypoint("descend", x, y, z_grasp, start_zyz),
        waypoint("grasp", x, y, z_grasp, start_zyz, "grasp", check_grip=True),
        waypoint("lift", x, y, lift_z, start_zyz),
        waypoint("roll_mid", x, y, lift_z, mid_zyz, "move_joint_6d"),
        waypoint("roll_90", x, y, lift_z, end_zyz, "move_joint_6d"),
        waypoint("place_rolled", x, y, z_release, end_zyz),
        waypoint("release", x, y, z_release, end_zyz, "release"),
        waypoint("retract_off_cap", x_ret, y_ret, z_ret, end_zyz),
        waypoint("retreat", x, y, transit_z, top_down_end, "move_joint_6d"),
    ])
    return waypoints


def plan_two_stage_flip(target_pose, safety_guard: SafetyGuard, flip_lift_delta_mm=90.0,
                        standing_offset_z_mm=20.0, reapproach_offset_mm=35.0,
                        tilt_ry_deg=90.0):
    guard = safety_guard
    check = guard.validate_pose(target_pose)
    if not check.ok:
        raise ReorientPlanningError(check.error_code, check.message)
    x, y, target_z, rz = check.clamped_pose
    if not -90.0 <= rz <= 90.0:
        raise ReorientPlanningError("INVALID_POSE", "재정렬에 필요한 rz 범위는 ±90도입니다.")
    if not all(map(isfinite, (flip_lift_delta_mm, standing_offset_z_mm,
                              reapproach_offset_mm, tilt_ry_deg))):
        raise ReorientPlanningError("INVALID_POSE", "재정렬 오프셋과 기울기는 유한해야 합니다.")
    if flip_lift_delta_mm <= 0 or standing_offset_z_mm < 0:
        raise ReorientPlanningError("INVALID_POSE", "반전 상승 높이는 양수, 직립 오프셋은 0 이상이어야 합니다.")
    z_grasp = max(guard.z_min_at(x, y), target_z)
    transit_z = guard.safe_transit_z(z_grasp)
    lift_z = max(z_grasp + flip_lift_delta_mm, guard.safe_transit_z_mm)
    z_stand = max(guard.z_min_at(x, y), z_grasp + standing_offset_z_mm)
    if lift_z > guard.bounds["z_max"] or transit_z > guard.bounds["z_max"]:
        raise ReorientPlanningError(
            "OUT_OF_REACH",
            f"반전 상승 높이({lift_z:.1f}mm)가 상한({guard.bounds['z_max']:.1f}mm)을 초과합니다.",
        )
    if lift_z <= z_grasp or lift_z <= z_stand:
        raise ReorientPlanningError(
            "OUT_OF_REACH", "반전과 재파지에 필요한 상승 여유를 확보할 수 없습니다.",
        )

    # 실물 M0609 + RG2(240mm)는 전방(+X) 90° 기울기 시 J3(>160°) 또는 J5(>135°) 한계에 걸립니다.
    # 들어올릴 때 하향 기준(0, 180, 0)으로 정렬한 뒤, 로봇 중심 방향으로 손목이 접히도록
    # 측면(±Y, ZYZ=(±90, 90, ±90)) 90° 기울기를 두 번 누적해 180° 반전을 수행합니다.
    side = 1.0 if y >= 0.0 else -1.0
    top_down_pick = [0.0, 180.0, rz]
    top_down_flip = [0.0, 180.0, 0.0]
    tilted = [side * 90.0, tilt_ry_deg, side * 90.0]
    x_re = x
    y_re = y + side * reapproach_offset_mm
    if not guard.validate_pose([x_re, y_re, lift_z, 0.0]).ok:
        x_re, y_re = x, y

    def waypoint(stage, px, py, z, orientation, action="move_linear"):
        # J6는 하향 기준 자세를 기준으로 추정하며, 실행 중에는 실제 관절도 확인합니다.
        j6 = rz if orientation is top_down_pick else 0.0
        pose = [px, py, z, orientation[2]]
        check = guard.validate_pose(pose)
        if not check.ok:
            raise ReorientPlanningError(check.error_code, check.message)
        if not guard.check_j6_limit(j6):
            raise ReorientPlanningError("J6_LIMIT_VIOLATION", "예상 J6 각도가 허용 범위를 벗어났습니다.")
        return MotionWaypoint(stage, pose, j6, orientation.copy(), action, action == "grasp")

    return [
        waypoint("approach", x, y, transit_z, top_down_pick),
        waypoint("descend", x, y, z_grasp, top_down_pick),
        waypoint("grasp", x, y, z_grasp, top_down_pick, "grasp"),
        waypoint("lift_stage1", x, y, lift_z, top_down_flip),
        waypoint("tilt_90", x, y, lift_z, tilted),
        waypoint("place_standing", x, y, z_stand, tilted),
        waypoint("release_stage1", x, y, z_stand, tilted, "release"),
        waypoint("retreat_stage1", x, y, lift_z, tilted),
        waypoint("reapproach_stage2", x_re, y_re, lift_z, top_down_flip),
        waypoint("descend_stage2", x_re, y_re, z_stand, top_down_flip),
        waypoint("grasp_stage2", x_re, y_re, z_stand, top_down_flip, "grasp"),
        waypoint("lift_stage2", x_re, y_re, lift_z, top_down_flip),
        waypoint("lay_down_180", x, y, lift_z, tilted),
        waypoint("place_flipped", x, y, z_grasp, tilted),
        waypoint("release_flipped", x, y, z_grasp, tilted, "release"),
        waypoint("retreat", x, y, transit_z, tilted),
    ]


def plan_gentle_flip(target_pose, current_j5_deg: float, current_j6_deg: float,
                     safety_guard: SafetyGuard, tilt_deg: float = 40.0,
                     flip_lift_delta_mm: float = 90.0, max_j5_abs_deg: float = 125.0,
                     release_clearance_mm: float = 55.0, tool_length_mm: float = 361.0):
    guard = safety_guard
    check = guard.validate_pose(target_pose)
    if not check.ok:
        raise ReorientPlanningError(check.error_code, check.message)
    values = (
        current_j5_deg, current_j6_deg, tilt_deg, flip_lift_delta_mm,
        max_j5_abs_deg, release_clearance_mm, tool_length_mm,
    )
    if (not all(map(isfinite, values)) or not 10.0 <= tilt_deg <= 55.0
            or flip_lift_delta_mm <= 0 or release_clearance_mm < 0 or tool_length_mm < 0):
        raise ReorientPlanningError("INVALID_POSE", "재정렬 각도 또는 상승 높이 설정이 유효하지 않습니다.")
    if not guard.check_j6_limit(current_j6_deg):
        raise ReorientPlanningError("J6_LIMIT_VIOLATION", "J6 각도가 허용 범위를 벗어났습니다.")

    x, y, target_z, rz = check.clamped_pose
    z_grasp = max(guard.z_min_at(x, y), target_z)
    transit_z = guard.safe_transit_z(z_grasp)
    lift_z = max(z_grasp + flip_lift_delta_mm, guard.safe_transit_z_mm)
    if max(lift_z, transit_z) > guard.bounds["z_max"] or lift_z <= z_grasp:
        raise ReorientPlanningError("OUT_OF_REACH", "재정렬에 필요한 상승 여유를 확보할 수 없습니다.")

    delta_j5 = -tilt_deg if current_j5_deg >= 0.0 else tilt_deg
    tilted_j5 = current_j5_deg + delta_j5
    if max(abs(current_j5_deg), abs(tilted_j5)) > max_j5_abs_deg:
        raise ReorientPlanningError("OUT_OF_REACH", "J5 안전 각도 범위를 초과합니다.")

    # J5가 0° 방향으로 펴지며 생기는 TCP 원호 궤적(방사 외측 + 상승)을 작업 범위 내에서 검증합니다.
    radial = hypot(x, y)
    ux, uy = (x / radial, y / radial) if radial > 1e-6 else (1.0, 0.0)
    swept_x, swept_y, swept_z = x, y, lift_z
    for fraction in (0.5, 1.0):
        angle = radians(tilt_deg * fraction)
        swept_x = x + ux * tool_length_mm * sin(angle)
        swept_y = y + uy * tool_length_mm * sin(angle)
        swept_z = lift_z + tool_length_mm * (1.0 - cos(angle))
        arc_check = guard.validate_pose([swept_x, swept_y, swept_z, rz])
        if not arc_check.ok:
            raise ReorientPlanningError(
                arc_check.error_code, "J5 회전 중 TCP 궤적이 작업 범위를 벗어납니다.",
            )

    # 기울인 자세에서 공중 낙하를 막기 위해 지지면 여유 높이까지 내려온 뒤 그리퍼를 엽니다.
    place_z = min(swept_z, max(guard.z_min_at(swept_x, swept_y) + 45.0, z_grasp + release_clearance_mm))

    waypoints = [
        MotionWaypoint("approach", [x, y, transit_z, rz], current_j6_deg),
        MotionWaypoint("descend", [x, y, z_grasp, rz], current_j6_deg),
        MotionWaypoint("grasp", [x, y, z_grasp, rz], current_j6_deg, action="grasp", check_grip=True),
        MotionWaypoint("lift", [x, y, lift_z, rz], current_j6_deg),
        MotionWaypoint("gentle_tilt_j5", [swept_x, swept_y, swept_z, rz], current_j6_deg,
                       action="move_joint_j5", j5_delta_deg=delta_j5),
        MotionWaypoint("place_flip", [swept_x, swept_y, place_z, rz], current_j6_deg),
        MotionWaypoint("release_flip", [swept_x, swept_y, place_z, rz], current_j6_deg, action="release"),
        MotionWaypoint("lift_after_flip", [swept_x, swept_y, swept_z, rz], current_j6_deg),
        MotionWaypoint("restore_j5", [x, y, lift_z, rz], current_j6_deg,
                       action="move_joint_j5", j5_delta_deg=-delta_j5),
        MotionWaypoint("retreat", [x, y, transit_z, rz], current_j6_deg),
    ]
    for waypoint in waypoints:
        check = guard.validate_pose(waypoint.pose)
        if not check.ok:
            raise ReorientPlanningError(check.error_code, check.message)
        if not guard.check_j6_limit(waypoint.j6_deg):
            raise ReorientPlanningError("J6_LIMIT_VIOLATION", "예상 J6 각도가 허용 범위를 벗어났습니다.")
    return waypoints


def plan_edge_pivot_flip(target_pose, current_j5_deg: float, current_j6_deg: float,
                         safety_guard: SafetyGuard, edge_offset_mm: float = 35.0,
                         pivot_lift_mm: float = 70.0, pivot_tilt_deg: float = 35.0,
                         drag_forward_mm: float = 55.0, release_z_offset_mm: float = 25.0,
                         min_j5_abs_deg: float = 20.0, max_j5_abs_deg: float = 125.0,
                         tool_length_mm: float = 361.0):
    guard = safety_guard
    check = guard.validate_pose(target_pose)
    if not check.ok:
        raise ReorientPlanningError(check.error_code, check.message)
    values = (
        current_j5_deg, current_j6_deg, edge_offset_mm, pivot_lift_mm, pivot_tilt_deg,
        drag_forward_mm, release_z_offset_mm, min_j5_abs_deg, max_j5_abs_deg, tool_length_mm,
    )
    if (not all(map(isfinite, values)) or edge_offset_mm <= 0 or pivot_lift_mm <= 0
            or not 20.0 <= pivot_tilt_deg <= 75.0 or drag_forward_mm <= 0
            or release_z_offset_mm < 0 or min_j5_abs_deg < 15.0 or tool_length_mm < 0):
        raise ReorientPlanningError("INVALID_POSE", "가장자리 반전 설정이 유효하지 않습니다.")
    if not guard.check_j6_limit(current_j6_deg):
        raise ReorientPlanningError("J6_LIMIT_VIOLATION", "J6 각도가 허용 범위를 벗어났습니다.")

    x, y, target_z, rz = check.clamped_pose
    radial = hypot(x, y)
    ux, uy = (x / radial, y / radial) if radial > 1e-6 else (1.0, 0.0)
    pick_x, pick_y = x - ux * edge_offset_mm, y - uy * edge_offset_mm
    lift_x, lift_y = x - ux * edge_offset_mm / 2, y - uy * edge_offset_mm / 2
    z_grasp = max(guard.z_min_at(x, y), target_z)
    transit_z = guard.safe_transit_z(z_grasp)
    lift_z = z_grasp + pivot_lift_mm
    if not z_grasp < lift_z <= guard.bounds["z_max"]:
        raise ReorientPlanningError("OUT_OF_REACH", "피벗 상승 높이가 작업 범위를 벗어납니다.")

    delta_j5 = -pivot_tilt_deg if current_j5_deg >= 0.0 else pivot_tilt_deg
    tilted_j5 = current_j5_deg + delta_j5
    if (abs(current_j5_deg) > max_j5_abs_deg
            or not min_j5_abs_deg <= abs(tilted_j5) <= max_j5_abs_deg
            or current_j5_deg * tilted_j5 <= 0):
        raise ReorientPlanningError("OUT_OF_REACH", "J5 특이점 또는 안전 각도 범위를 벗어납니다.")

    for fraction in (0.5, 1.0):
        angle = radians(pivot_tilt_deg * fraction)
        swept_x = lift_x + ux * tool_length_mm * sin(angle)
        swept_y = lift_y + uy * tool_length_mm * sin(angle)
        swept_z = lift_z + tool_length_mm * (1.0 - cos(angle))
        arc_check = guard.validate_pose([swept_x, swept_y, swept_z, rz])
        if not arc_check.ok:
            raise ReorientPlanningError(
                arc_check.error_code, "J5 회전 중 TCP 궤적이 작업 범위를 벗어납니다.",
            )

    drag_x = swept_x + ux * drag_forward_mm
    drag_y = swept_y + uy * drag_forward_mm
    release_z = min(swept_z, max(guard.z_min_at(drag_x, drag_y) + 40.0, z_grasp + release_z_offset_mm))

    def waypoint(stage, px, py, pz, action="move_linear", j5_delta=0.0):
        pose = [px, py, pz, rz]
        check = guard.validate_pose(pose)
        if not check.ok:
            raise ReorientPlanningError(check.error_code, check.message)
        if not guard.check_j6_limit(current_j6_deg):
            raise ReorientPlanningError("J6_LIMIT_VIOLATION", "예상 J6 각도가 허용 범위를 벗어났습니다.")
        return MotionWaypoint(stage, pose, current_j6_deg, action=action,
                              check_grip=action == "grasp", j5_delta_deg=j5_delta)

    return [
        waypoint("approach", pick_x, pick_y, transit_z),
        waypoint("descend", pick_x, pick_y, z_grasp),
        waypoint("grasp", pick_x, pick_y, z_grasp, "grasp"),
        waypoint("pivot_lift", lift_x, lift_y, lift_z),
        waypoint("pivot_tilt_j5", swept_x, swept_y, swept_z, "move_joint_j5", delta_j5),
        waypoint("drag_over", drag_x, drag_y, release_z),
        waypoint("release_flip", drag_x, drag_y, release_z, "release"),
        waypoint("lift_after_flip", drag_x, drag_y, swept_z),
        waypoint("restore_j5", lift_x, lift_y, lift_z, "move_joint_j5", -delta_j5),
        waypoint("retreat", x, y, transit_z),
    ]


def plan_back_tilt_vertical_flip(
    target_pose, current_j6_deg: float, safety_guard: SafetyGuard, *,
    edge_offset_mm: float = 65.0, corner_x_offset_mm: float = 0.0,
    entry_axis: str = "y",
    mid_y_offset_mm: float = 0.0, sweep_y_mm: float = 145.0,
    back_tilt_deg: float = 30.0, mid_tilt_deg: float = 0.0, fwd_tilt_deg: float = 45.0,
    lift_delta_mm: float = 165.0, mid_z_delta_mm: float = 145.0,
    release_z_delta_mm: float = 115.0,
):
    guard = safety_guard
    check = guard.validate_pose(target_pose)
    if not check.ok:
        raise ReorientPlanningError(check.error_code, check.message)

    distances = (edge_offset_mm, lift_delta_mm, mid_z_delta_mm, release_z_delta_mm)
    angles = (back_tilt_deg, mid_tilt_deg, fwd_tilt_deg)
    if (not all(map(isfinite, (*distances, corner_x_offset_mm, mid_y_offset_mm, sweep_y_mm, *angles)))
            or entry_axis not in ("x", "y")
            or min(distances) <= 0
            or sweep_y_mm < 0
            or not 0.0 <= back_tilt_deg <= 75.0
            or not 0.0 <= mid_tilt_deg <= 60.0
            or not 20.0 <= fwd_tilt_deg <= 95.0):
        raise ReorientPlanningError("INVALID_POSE", "상하 반전의 기울기 또는 거리 설정이 유효하지 않습니다.")
    if not guard.check_j6_limit(current_j6_deg):
        raise ReorientPlanningError("J6_LIMIT_VIOLATION", "현재 J6 각도가 허용 범위를 벗어났습니다.")

    x, y, target_z, rz = check.clamped_pose
    if abs(rz) > 30.0:
        raise ReorientPlanningError("INVALID_POSE", "상하 반전은 상품 정렬 각도 |rz| <= 30도 범위에서만 지원합니다.")
    # Doosan 하향 ZYZ [0, 180, rz]의 공구 축 기준으로 진입·넘기기 궤적을 계획합니다.
    rz_rad = radians(rz)
    cx = x + corner_x_offset_mm * cos(rz_rad)
    cy = y - corner_x_offset_mm * sin(rz_rad)
    gx = cx - edge_offset_mm * sin(rz_rad)
    gy = cy - edge_offset_mm * cos(rz_rad)
    if entry_axis == "x":
        # 앞쪽(+X) 파지 후 제자리 위(Y=-40, Z=315)로 높이 든 뒤, 반대 J4 각도(ry=+120°)로 +Y 빈 공간 쪽으로 넘깁니다.
        mid_shift_y = -28.5
        mx = cx + mid_shift_y * sin(rz_rad)
        my = cy + mid_shift_y * cos(rz_rad)
        ex = mx + sweep_y_mm * sin(rz_rad)
        ey = my + sweep_y_mm * cos(rz_rad)
    else:
        mx = cx + mid_y_offset_mm * sin(rz_rad)
        my = cy + mid_y_offset_mm * cos(rz_rad)
        ex = mx + sweep_y_mm * sin(rz_rad)
        ey = my + sweep_y_mm * cos(rz_rad)
    z_grasp = max(guard.z_min_at(x, y), target_z)
    transit_z = guard.safe_transit_z(z_grasp)
    z_max = guard.bounds["z_max"]
    min_lift_z = 90.0 if entry_axis == "x" else 160.0
    lift_z = min(z_max, max(min_lift_z, z_grasp + lift_delta_mm))
    mid_z = min(z_max, max(130.0, z_grasp + mid_z_delta_mm))
    end_z = min(mid_z, max(75.0, z_grasp + release_z_delta_mm))
    if lift_z <= z_grasp or mid_z <= end_z:
        raise ReorientPlanningError("OUT_OF_REACH", "반전에 필요한 상승 또는 하강 여유가 부족합니다.")

    def waypoint(stage, pose, action="move_joint_ik"):
        check = guard.validate_pose(pose)
        if not check.ok:
            raise ReorientPlanningError(check.error_code, check.message)
        return MotionWaypoint(stage, pose, current_j6_deg, action=action, check_grip=action == "grasp")

    lifted = [gx, gy, lift_z, rz]
    grasp = [gx, gy, z_grasp, rz]
    mid = [mx, my, mid_z, rz]
    end = [ex, ey, end_z, rz]
    return [
        waypoint("approach_back", lifted.copy()),
        waypoint("descend_back", grasp.copy()),
        waypoint("grasp", grasp, "grasp"),
        waypoint("lift_back", lifted),
        waypoint("mid_upright", mid.copy()),
        waypoint("flip_over", end.copy()),
        waypoint("release_flip", end, "release"),
        waypoint("lift_after_flip", mid),
        waypoint("retreat", [x, y, transit_z, rz], "move_linear"),
    ]
