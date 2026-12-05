from math import acos, cos, degrees, dist, isfinite, radians, sin
from time import monotonic, sleep


class MotionUnreachableError(RuntimeError):
    pass


def _zyz_matrix(rx_deg: float, ry_deg: float, rz_deg: float):
    ca, sa = cos(radians(rx_deg)), sin(radians(rx_deg))
    cb, sb = cos(radians(ry_deg)), sin(radians(ry_deg))
    cc, sc = cos(radians(rz_deg)), sin(radians(rz_deg))
    # Doosan ZYZ 오일러 각 회전행렬: R = Rz(rx) @ Ry(ry) @ Rz(rz)
    return (
        (ca * cb * cc - sa * sc, -ca * cb * sc - sa * cc, ca * sb),
        (sa * cb * cc + ca * sc, -sa * cb * sc + ca * cc, sa * sb),
        (-sb * cc, sb * sc, cb),
    )


def zyz_orientation_error_deg(actual_zyz, target_zyz) -> float:
    r1 = _zyz_matrix(*actual_zyz)
    r2 = _zyz_matrix(*target_zyz)
    trace = sum(r1[i][j] * r2[i][j] for i in range(3) for j in range(3))
    return degrees(acos(max(-1.0, min(1.0, (trace - 1.0) * 0.5))))


def top_down_effective_rz(pose_6d) -> float | None:
    if abs(abs(pose_6d[4]) - 180.0) >= 5.0:
        return None
    return (pose_6d[5] - pose_6d[3] + 180.0) % 360.0 - 180.0


def wait_for_dsr_services(api, timeout_sec: float = 30.0):
    # Doosan DSR_ROBOT2의 get_tool/get_tcp는 wait_for_service 없이 호출되어
    # dsr_controller2 활성화 직전에 호출되면 영구 대기할 수 있으므로 먼저 준비를 기다립니다.
    clients = [
        (name, getattr(api, name))
        for name in ("_ros2_get_current_tool", "_ros2_get_current_tcp", "_ros2_movel")
        if hasattr(api, name) and hasattr(getattr(api, name), "wait_for_service")
    ]
    if not clients:
        return
    deadline = monotonic() + max(0.0, float(timeout_sec))
    for name, client in clients:
        while not client.wait_for_service(timeout_sec=min(1.0, max(0.05, deadline - monotonic()))):
            if monotonic() >= deadline:
                raise RuntimeError(
                    f"Doosan 제어기 서비스({name}) 대기 시간({timeout_sec:.0f}s) 초과 — roboton 활성화 완료를 확인하세요."
                )


def ensure_tool_and_tcp(api, tool_name: str, tcp_name: str):
    wait_for_dsr_services(api)

    def check(result, operation):
        if result != 0:
            raise RuntimeError(f"Doosan {operation} 명령 실패 (반환값 {result})")

    current_tool = api.get_tool() if hasattr(api, "get_tool") else None
    current_tcp = api.get_tcp() if hasattr(api, "get_tcp") else None
    if current_tool != tool_name or current_tcp != tcp_name:
        # 두산 제어기는 MANUAL 모드(0)에서만 set_tool / set_tcp를 허용합니다.
        previous_mode = api.get_robot_mode() if hasattr(api, "get_robot_mode") else None
        switched_manual = False
        try:
            if previous_mode is not None and previous_mode != 0 and hasattr(api, "set_robot_mode"):
                check(api.set_robot_mode(0), "set_robot_mode(0)")
                switched_manual = True
            if current_tool != tool_name:
                check(api.set_tool(tool_name), "set_tool")
            if current_tcp != tcp_name:
                check(api.set_tcp(tcp_name), "set_tcp")
        finally:
            if switched_manual:
                check(api.set_robot_mode(previous_mode), f"set_robot_mode({previous_mode})")

    active_tool = api.get_tool() if hasattr(api, "get_tool") else tool_name
    active_tcp = api.get_tcp() if hasattr(api, "get_tcp") else tcp_name
    if active_tool != tool_name or active_tcp != tcp_name:
        raise RuntimeError(
            f"Doosan Tool/TCP 활성화 확인 실패 (요청: {tool_name}/{tcp_name}, 현재: {active_tool}/{active_tcp})"
        )
    return active_tool, active_tcp


def linear_j6_delta(current, target):
    # 하향 ZYZ 자세에서는 rz - rx가 공구의 유효 회전각입니다.
    # 플립존의 +Y 방향 눕힘은 수직 자세와 같은 ZYZ 평면에서 공구를 기울입니다.
    current_down = abs(abs(current[4]) - 180.0) < 1e-6
    target_down = abs(abs(target[4]) - 180.0) < 1e-6
    if current_down != target_down:
        down, tilted = (current, target) if current_down else (target, current)
        if (
            tilted[3] == 90.0 and 90.0 <= tilted[4] < 180.0
            and abs((down[5] - down[3] - tilted[5] + tilted[3] + 180.0) % 360.0 - 180.0) < 1e-6
        ):
            return 0.0
    current_rz = current[5] - current[3] if abs(abs(current[4]) - 180.0) < 5.0 else current[5]
    target_rz = target[5] - target[3] if abs(abs(target[4]) - 180.0) < 5.0 else target[5]
    return (target_rz - current_rz + 180.0) % 360.0 - 180.0


def load_dsr_api(robot_id, robot_model, dsr_node):
    if dsr_node is None or dsr_node.executor is not None:
        raise ValueError("Doosan API에는 실행기에 등록되지 않은 전용 노드가 필요합니다.")

    import DR_init

    DR_init.__dsr__id = robot_id
    DR_init.__dsr__model = robot_model
    DR_init.__dsr__node = dsr_node

    import DSR_ROBOT2

    if DSR_ROBOT2.g_node is not dsr_node:
        raise RuntimeError("Doosan API가 이미 다른 노드에 연결되어 있습니다.")
    return DSR_ROBOT2


class DoosanRobotInterface:
    def __init__(self, robot_id, robot_model, tool_name, tcp_name, home_cartesian,
                 home_joint_deg, dry_run=False, dsr_node=None,
                 arrival_tolerance_mm: float = 15.0,
                 arrival_angle_tolerance_deg: float = 10.0,
                 collision_sensitivity: int | None = None):
        self._arrival_tolerance_mm = float(arrival_tolerance_mm)
        if not isfinite(self._arrival_tolerance_mm) or self._arrival_tolerance_mm < 0:
            raise ValueError("도달 허용 오차는 유한한 음이 아닌 값이어야 합니다.")
        self._arrival_angle_tolerance_deg = float(arrival_angle_tolerance_deg)
        if not isfinite(self._arrival_angle_tolerance_deg) or self._arrival_angle_tolerance_deg < 0:
            raise ValueError("자세 도달 허용 오차는 유한한 음이 아닌 값이어야 합니다.")
        self._home_cartesian = list(map(float, home_cartesian))
        self._pose = self._home_cartesian.copy()
        self._joints = list(map(float, home_joint_deg))
        self._dry_run = dry_run
        self._soft_place_stop_client = None
        self._collision_sensitivity_applied: bool | None = None
        if not dry_run:
            self._api = load_dsr_api(robot_id, robot_model, dsr_node)

            from DR_common2 import posj, posx

            self._posj, self._posx = posj, posx
            self._ensure_tool_and_tcp(tool_name, tcp_name)
            if collision_sensitivity is not None:
                self._collision_sensitivity_applied = self.set_collision_sensitivity(collision_sensitivity)

    def set_collision_sensitivity(self, sensitivity: int) -> bool:
        """두산 제어기 충돌 감지 민감도(0~100%, 낮을수록 둔감)를 런타임 설정한다."""
        val = max(0, min(100, int(sensitivity)))
        if self._dry_run:
            return True
        fn = getattr(self._api, "change_collision_sensitivity", None)
        if fn is None:
            return False
        try:
            return fn(val) == 0
        except Exception:
            return False

    def _ensure_tool_and_tcp(self, tool_name, tcp_name):
        ensure_tool_and_tcp(self._api, tool_name, tcp_name)

    @staticmethod
    def _check_result(result, operation):
        if result != 0:
            raise RuntimeError(f"Doosan {operation} 명령 실패 (반환값 {result})")

    @staticmethod
    def _six_values(values, operation):
        if values is None or isinstance(values, (int, float)):
            raise RuntimeError(f"Doosan {operation}에서 좌표를 읽지 못했습니다.")
        result = list(map(float, values))
        if len(result) != 6 or not all(map(isfinite, result)):
            raise ValueError(f"{operation}에는 유한한 좌표 6개가 필요합니다.")
        return result

    def get_current_pose_6d(self) -> list[float]:
        if self._dry_run:
            return self._pose.copy()
        response = self._api.get_current_posx(ref=self._api.DR_BASE)
        if not isinstance(response, tuple) or len(response) != 2:
            raise RuntimeError("Doosan get_current_posx에서 좌표를 읽지 못했습니다.")
        return self._six_values(response[0], "get_current_posx")

    def get_current_pose_4d(self) -> list[float]:
        pose = self.get_current_pose_6d()
        return [*pose[:3], pose[5]]

    def get_current_joints(self) -> list[float]:
        if self._dry_run:
            return self._joints.copy()
        return self._six_values(self._api.get_current_posj(), "get_current_posj")

    def predict_linear_j6(self, pose, *, reference_joints=None):
        joints = self.get_current_joints() if reference_joints is None else reference_joints
        return joints[5], self.predict_linear_joints(pose, reference_joints=joints)[5]

    def predict_linear_joints(self, pose, *, reference_joints):
        if self._dry_run:
            predicted = list(reference_joints)
            predicted[5] += linear_j6_delta(self._pose, pose)
            return predicted
        # 직선 이동은 기준 관절의 해 공간에서 목표 관절을 예측합니다.
        solution = self._api.get_solution_space(self._posj(reference_joints))
        if not isinstance(solution, int) or not 0 <= solution <= 7:
            raise RuntimeError("Doosan 관절 해 공간을 읽지 못했습니다.")
        target_joints = self._api.ikin(self._posx(pose), solution, ref=self._api.DR_BASE)
        try:
            return self._six_values(target_joints, "ikin")
        except (RuntimeError, ValueError, TypeError) as exc:
            raise MotionUnreachableError("목표 자세의 역기구학 해를 구하지 못했습니다.") from exc

    def solve_continuous_ik(
        self, pose_6d: list[float], reference_joints: list[float], *,
        max_joint_deltas=(35.0, 90.0, 95.0, 45.0, 185.0, 45.0),
        max_j3_abs: float = 155.0, max_j5_abs: float = 130.0,
        j6_limits: tuple[float, float] | None = None,
        max_j2_abs: float | None = None, preserve_wrist_direction: bool = False,
    ) -> list[float] | None:
        pose = self._six_values(pose_6d, "ikin")
        reference = self._six_values(reference_joints, "ikin 기준 관절")
        if self._dry_run:
            candidate = reference.copy()
            candidate[2] = max(-max_j3_abs, min(max_j3_abs, reference[2]))
            j5 = -reference[4] if pose[4] < 130.0 else reference[4]
            candidate[4] = max(-max_j5_abs, min(max_j5_abs, j5))
            if j6_limits is not None and not (j6_limits[0] <= candidate[5] <= j6_limits[1]):
                return None
            return candidate

        target = self._posx(pose)
        candidates = []
        for solution in range(8):
            try:
                candidate = self._six_values(
                    self._api.ikin(target, solution, ref=self._api.DR_BASE), "ikin",
                )
            except Exception:
                continue
            if not any(candidate) or abs(candidate[2]) > max_j3_abs or abs(candidate[4]) > max_j5_abs:
                continue
            if max_j2_abs is not None and abs(candidate[1]) > max_j2_abs:
                continue
            if preserve_wrist_direction and candidate[4] * reference[4] <= 0.0:
                continue
            if j6_limits is not None:
                lo_j6, hi_j6 = j6_limits
                j6_equiv = [
                    candidate[5] + turn for turn in (-360.0, 0.0, 360.0)
                    if lo_j6 <= candidate[5] + turn <= hi_j6
                ]
                if not j6_equiv:
                    continue
                candidate[5] = min(j6_equiv, key=lambda val: abs(val - reference[5]))
            if abs(reference[2]) > 10.0 and candidate[2] * reference[2] <= 0.0:
                continue
            deltas = [abs(current - previous) for current, previous in zip(candidate, reference)]
            if any(delta > limit for delta, limit in zip(deltas, max_joint_deltas)):
                continue

            if hasattr(self._api, "fkin"):
                try:
                    predicted = self.predict_forward_pose(candidate)
                except Exception:
                    continue
                if (predicted is None
                        or dist(predicted[:3], pose[:3]) > max(5.0, self._arrival_tolerance_mm)
                        or zyz_orientation_error_deg(predicted[3:], pose[3:])
                        > max(5.0, self._arrival_angle_tolerance_deg)):
                    continue
            candidates.append(((deltas[3] + deltas[5], sum(deltas)), candidate))

        if not candidates:
            return None
        return min(candidates, key=lambda item: item[0])[1]

    def predict_forward_pose(self, joints_deg: list[float]) -> list[float] | None:
        joints = self._six_values(joints_deg, "fkin")
        if self._dry_run or not hasattr(self._api, "fkin"):
            return None
        pose = self._api.fkin(self._posj(joints), ref=self._api.DR_BASE)
        try:
            return self._six_values(pose, "fkin")
        except (RuntimeError, ValueError, TypeError) as exc:
            raise MotionUnreachableError("정기구학 좌표를 계산하지 못했습니다.") from exc

    def move_joint(self, joints_deg: list[float], vel: float, acc: float, *,
                   simulated_pose: list[float] | None = None):
        joints = self._six_values(joints_deg, "movej")
        if self._dry_run:
            if simulated_pose is None:
                self._pose[5] += joints[5] - self._joints[5]
            else:
                self.set_simulated_reference_pose(simulated_pose)
            self._joints = joints
            return
        self._check_result(self._api.movej(
            self._posj(joints), vel=vel, acc=acc, mod=self._api.DR_MV_MOD_ABS,
        ), "movej")

    def move_linear_4d(self, pose_4d: list[float], vel: float, acc: float,
                       rx: float | None = None, ry: float | None = None):
        x, y, z, rz = pose_4d
        # ry≈180° ZYZ 짐벌락에서는 (rx=0, ry=180, rz)가 기준 하향 자세로 유일하게 표현됩니다.
        self.move_linear_6d([
            x, y, z,
            0.0 if rx is None else rx,
            180.0 if ry is None else ry,
            rz,
        ], vel, acc)

    def move_linear_6d(self, pose_6d: list[float], vel: float, acc: float):
        pose = self._six_values(pose_6d, "movel")
        if self._dry_run:
            self._joints[5] += linear_j6_delta(self._pose, pose)
            self._pose = pose
            return
        self._check_result(self._api.movel(
            self._posx(pose), vel=vel, acc=acc, ref=self._api.DR_BASE,
            mod=self._api.DR_MV_MOD_ABS,
        ), "movel")
        self.verify_cartesian_arrival(pose)

    def move_linear_4d_override(self, pose_4d: list[float], vel: float, acc: float,
                                rx: float | None = None, ry: float | None = None):
        """원격 조종 중 정지 없이 목표 좌표를 연속 덮어쓰기(amovel + OVERRIDE)합니다."""
        x, y, z, rz = pose_4d
        pose = self._six_values([
            x, y, z,
            0.0 if rx is None else rx,
            180.0 if ry is None else ry,
            rz,
        ], "amovel")
        if self._dry_run:
            self._joints[5] += linear_j6_delta(self._pose, pose)
            self._pose = pose
            return
        self._check_result(self._api.amovel(
            self._posx(pose), vel=vel, acc=acc, ref=self._api.DR_BASE,
            mod=self._api.DR_MV_MOD_ABS, ra=self._api.DR_MV_RA_OVERRIDE,
        ), "amovel")

    def stream_linear_vel_4d(self, vel_3d: list[float], acc: float, duration_sec: float = 0.25):
        """speedl_stream으로 뚝뚝 끊김 없는 부드러운 연속 등속 이동/정지를 수행합니다."""
        vx, vy, vz = (float(v) for v in vel_3d)
        if self._dry_run:
            return
        self._check_result(self._api.speedl(
            [vx, vy, vz, 0.0, 0.0, 0.0], acc=[float(acc), float(acc)], time=float(duration_sec),
        ), "speedl")

    def _soft_place_stop_command(self):
        api = self._api
        # 설치된 DSR_ROBOT2에 래퍼가 없으면 동일한 드라이버 서비스를 사용합니다.
        if hasattr(api, "move_stop"):
            return lambda: self._check_result(api.move_stop(stop_mode=1), "move_stop")

        import rclpy
        from dsr_msgs2.srv import MoveStop

        node = api.g_node
        if self._soft_place_stop_client is None:
            self._soft_place_stop_client = node.create_client(
                MoveStop, f"{api._srv_name_prefix}motion/move_stop",
            )
        client = self._soft_place_stop_client
        if not client.wait_for_service(timeout_sec=1.0):
            raise RuntimeError("Doosan move_stop 서비스를 사용할 수 없습니다.")

        def stop():
            request = MoveStop.Request()
            request.stop_mode = api.DR_QSTOP
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
            response = future.result() if future.done() else None
            if response is None or not response.success:
                raise RuntimeError("Doosan move_stop 서비스에서 정지 성공을 확인하지 못했습니다.")

        return stop

    def soft_place_linear_4d(self, pose_4d, vel=10.0, acc=10.0, *,
                             force_threshold_n=8.0, stiffness_z=300.0, stop_check=None, log_fn=None):
        pose = [*pose_4d[:3], 0.0, 180.0, pose_4d[3]]
        if self._dry_run:
            self.move_linear_6d(pose, vel, acc)
            return

        api = self._api
        stop = self._soft_place_stop_command()

        def read_fz():
            force = self._six_values(api.get_tool_force(ref=api.DR_BASE), "get_tool_force")
            return force[2]

        def read_z():
            try:
                return float(self.get_current_pose_4d()[2])
            except Exception:
                return None

        samples = []
        baseline_fz = None
        hits = 0
        motion_seen = False
        motion_requested = False
        failure = None
        try:
            self._check_result(api.task_compliance_ctrl(
                stx=[3000, 3000, float(stiffness_z), 200, 200, 200],
            ), "task_compliance_ctrl")
            sleep(0.1)
            if stop_check is not None:
                stop_check()
            start_z = read_z()
            motion_requested = True
            self._check_result(api.amovel(
                self._posx(pose), vel=vel, acc=acc, ref=api.DR_BASE,
                mod=api.DR_MV_MOD_ABS,
            ), "amovel")
            started = monotonic()
            while True:
                if stop_check is not None:
                    stop_check()
                elapsed = monotonic() - started
                if elapsed >= 15.0:
                    raise RuntimeError("Doosan 소프트 랜딩 동작 시간이 15초를 초과했습니다.")
                fz = read_fz()
                status = api.check_motion()
                if status not in (0, 1, 2):
                    raise RuntimeError(f"Doosan check_motion 상태 조회 실패 (반환값 {status})")
                if status == 0 and (motion_seen or elapsed >= 1.5):
                    stop_reason = "motion_done"
                    break
                motion_seen |= status != 0
                if elapsed >= 0.35:
                    if baseline_fz is None:
                        samples.append(fz)
                        if len(samples) == 3:
                            baseline_fz = sum(samples) / len(samples)
                    else:
                        hits = hits + 1 if abs(fz - baseline_fz) >= force_threshold_n else 0
                        if hits >= 3:
                            stop()
                            sleep(0.1)
                            stop_reason = "force"
                            break
                sleep(0.02)
        except BaseException as exc:
            failure = exc
            if motion_requested:
                try:
                    stop()
                    sleep(0.1)
                except Exception as stop_error:
                    exc.add_note(str(stop_error))
            raise
        finally:
            try:
                self._check_result(api.release_compliance_ctrl(), "release_compliance_ctrl")
            except Exception as release_error:
                if failure is None:
                    raise
                failure.add_note(str(release_error))

        end_z = read_z()
        dz = end_z - start_z if start_z is not None and end_z is not None else None
        delta_fz = abs(fz - baseline_fz) if baseline_fz is not None else None
        fz_label = "trigger_fz" if stop_reason == "force" else "last_fz"
        log = print if log_fn is None else log_fn
        log(
            f"소프트 랜딩 stop_reason={stop_reason} elapsed={elapsed:.3f}s "
            f"motion_seen={motion_seen} z={start_z} -> {end_z} dz={dz} "
            f"baseline_fz={baseline_fz} {fz_label}={fz} delta_fz={delta_fz}"
        )
        if stop_reason == "motion_done" and not motion_seen and end_z is not None and abs(end_z - float(pose[2])) > 8.0:
            raise RuntimeError(
                f"Doosan 소프트 랜딩이 목표 높이({pose[2]:.1f}mm)로 하강하지 못했습니다 (현재 Z={end_z:.1f}mm)."
            )

    def verify_cartesian_arrival(self, pose: list[float]):
        # 사용자 요청으로 도착 오차 기반 OUT_OF_REACH 예외 비활성화
        return

    def set_simulated_reference_pose(self, pose):
        if self._dry_run:
            self._pose = self._six_values(pose, "가상 기준 자세")
