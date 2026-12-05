from math import atan2, cos, degrees, hypot, isfinite, radians, sin, sqrt
from pathlib import Path
from threading import RLock
from time import monotonic, sleep

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray
from sensor_msgs.msg import JointState
from store_interfaces.action import ExecuteRobotTask
from store_interfaces.msg import NodeHealth
from store_interfaces.srv import ScanWorkspace

from ..core.blackbox_log import BlackboxLogger
from ..core.grasp_planner import GraspPlanner
from ..core.motion_profiles import (
    PickPlan,
    PlacePlan,
    ZONE_CHECKOUT,
    ZONE_DISPLAY_1,
    ZONE_DISPLAY_2,
    ZONE_DISPLAY_3,
    ZONE_DISPOSAL,
    ZONE_FLIP,
    ZONE_INBOUND,
    ZoneProfileRegistry,
    classify_pick_zone,
    classify_place_zone,
)
from ..core.reorient_motion import (
    ReorientPlanningError, plan_back_tilt_vertical_flip, plan_edge_pivot_flip,
    camera_orbit_options, plan_camera_orbit_scan,
    plan_gentle_flip, plan_in_place_yaw_90, plan_long_axis_roll_90,
    plan_reorient, plan_two_stage_flip,
)
from ..core.safety_guard import SafetyGuard, load_settings
from ..hardware.dsr_interface import DoosanRobotInterface, MotionUnreachableError, linear_j6_delta
from ..hardware.rg2_gripper import GripperSafetyLatchError, RG2Gripper
from .mock_robot import ACTION_NAME, REMOTE_OVERRIDE_QOS, TRANSFER_ACTIONS, find_config_dir


class TaskFailure(Exception):
    def __init__(self, code, stopped_for_safety):
        super().__init__(code)
        self.code = code
        self.stopped_for_safety = stopped_for_safety


class ExecutorNode(Node):
    def __init__(self, *, parameter_overrides=None):
        super().__init__("executor_node", parameter_overrides=parameter_overrides)
        self._dsr_node = None
        self._gripper = None
        self._action = None
        try:
            self._configure()
        except Exception:
            self.destroy_node()
            raise

    def _configure(self):
        config_dir = Path(self.declare_parameter("config_dir", str(find_config_dir())).value).resolve()
        self._config_dir = config_dir
        settings = load_settings(config_dir / "control_params.yaml")
        workspace = load_settings(config_dir / "workspace_zones.yaml")
        motion = settings["motion"]
        self._dry_run = self.declare_parameter("dry_run", motion["dry_run"]).value
        self._step_delay = self.declare_parameter(
            "step_delay_sec", float(settings.get("mock_robot", {}).get("step_delay_sec", 0.15)),
        ).value
        if not isfinite(self._step_delay) or self._step_delay < 0:
            raise ValueError("단계 대기 시간은 유한한 0 이상의 값이어야 합니다.")
        self._default_velocity = float(motion["default_velocity"])
        self._default_acceleration = float(motion["default_acceleration"])
        self._velocity = self.declare_parameter("velocity", self._default_velocity).value
        self._acceleration = self.declare_parameter(
            "acceleration", self._default_acceleration,
        ).value
        self._slow_velocity = float(motion.get("slow_velocity", 30.0))
        self._slow_acceleration = float(motion.get("slow_acceleration", 30.0))
        self._free_move_velocity = float(
            self.declare_parameter("free_move_velocity", float(motion.get("free_move_velocity", 85.0))).value
        )
        self._free_move_acceleration = float(
            self.declare_parameter("free_move_acceleration", float(motion.get("free_move_acceleration", 85.0))).value
        )
        self._scan_velocity = float(
            self.declare_parameter("scan_velocity", float(motion.get("scan_velocity", 60.0))).value
        )
        self._scan_acceleration = float(
            self.declare_parameter("scan_acceleration", float(motion.get("scan_acceleration", 60.0))).value
        )
        self._scan_closeup_velocity = float(
            self.declare_parameter("scan_closeup_velocity", float(motion.get("scan_closeup_velocity", 60.0))).value
        )
        self._scan_closeup_acceleration = float(
            self.declare_parameter("scan_closeup_acceleration", float(motion.get("scan_closeup_acceleration", 60.0))).value
        )
        self._scan_settle_sec = float(
            self.declare_parameter("scan_settle_sec", float(motion.get("scan_settle_sec", 0.15))).value
        )
        self._enable_tilted_grasp = bool(
            self.declare_parameter("enable_tilted_grasp", bool(motion.get("enable_tilted_grasp", False))).value
        )
        reorient = settings.get("reorient", {})
        self._camera_orbit = camera_orbit_options(reorient)
        self._camera_orbit_pause_sec = float(reorient.get("camera_orbit_pause_sec", 0.8))
        if not isfinite(self._camera_orbit_pause_sec) or self._camera_orbit_pause_sec < 0.0:
            raise ValueError("카메라 스캔 정지 시간은 유한한 음이 아닌 값이어야 합니다.")
        self._long_axis_roll = {
            "roll_deg": float(reorient.get("long_axis_roll_deg", 75.0)),
            "pre_tilt_deg": float(reorient.get("long_axis_pre_tilt_deg", 40.0)),
            "lift_delta_mm": float(reorient.get("long_axis_lift_delta_mm", 60.0)),
            "release_z_offset_mm": float(reorient.get("long_axis_release_z_offset_mm", 10.0)),
            "retract_mm": float(reorient.get("long_axis_retract_mm", 55.0)),
        }
        self._gentle_tilt_deg = float(reorient.get("gentle_tilt_deg", 40.0))
        self._flip_lift_delta_mm = float(reorient.get("flip_lift_delta_mm", 90.0))
        self._release_clearance_mm = float(reorient.get("release_clearance_mm", 55.0))
        self._edge_offset_mm = float(reorient.get("edge_offset_mm", 35.0))
        self._pivot_lift_mm = float(reorient.get("pivot_lift_mm", 70.0))
        self._pivot_tilt_deg = float(reorient.get("pivot_tilt_deg", 35.0))
        self._drag_forward_mm = float(reorient.get("drag_forward_mm", 55.0))
        self._release_z_offset_mm = float(reorient.get("release_z_offset_mm", 25.0))
        self._vertical_flip_params = {
            "back_tilt_deg": float(reorient.get("back_tilt_deg", 30.0)),
            "mid_tilt_deg": float(reorient.get("vertical_mid_tilt_deg", 0.0)),
            "fwd_tilt_deg": float(reorient.get("vertical_fwd_tilt_deg", 45.0)),
            "edge_offset_mm": float(reorient.get("vertical_edge_offset_mm", 65.0)),
            "mid_y_offset_mm": float(reorient.get("vertical_mid_y_offset_mm", 0.0)),
            "sweep_y_mm": float(reorient.get("vertical_sweep_y_mm", 145.0)),
            "lift_delta_mm": float(reorient.get("vertical_lift_delta_mm", 165.0)),
            "mid_z_delta_mm": float(reorient.get("vertical_mid_z_delta_mm", 145.0)),
            "release_z_delta_mm": float(reorient.get("vertical_release_z_delta_mm", 115.0)),
        }
        speeds = (
            self._velocity, self._acceleration, self._slow_velocity, self._slow_acceleration,
            self._free_move_velocity, self._free_move_acceleration,
            self._scan_velocity, self._scan_acceleration,
            self._scan_closeup_velocity, self._scan_closeup_acceleration,
        )
        if not all(isfinite(value) and value > 0 for value in speeds):
            raise ValueError("속도와 가속도는 유한한 양수여야 합니다.")
        if not isfinite(self._scan_settle_sec) or self._scan_settle_sec < 0.0:
            raise ValueError("스캔 정지 대기 시간은 유한한 0 이상의 값이어야 합니다.")
        self._check_grip = self.declare_parameter("check_grip_detection", True).value
        self._multiview_scan_enabled = bool(
            self.declare_parameter("multiview_scan_enabled", True).value
        )
        self._apply_depth = self.declare_parameter(
            "apply_grasp_depth_offset", bool(motion.get("apply_grasp_depth_offset", True)),
        ).value
        blackbox = settings.get("blackbox", {})
        log_dir = self.declare_parameter(
            "log_dir", str(config_dir.parent / blackbox.get("log_dir", "data/logs")),
        ).value
        self._blackbox = BlackboxLogger(log_dir) if blackbox.get("enabled", True) else None
        self._guard = SafetyGuard(workspace)
        self._flip_zone = workspace.get("zones", {}).get("flip_zone")
        self._inbound_box = workspace.get("zones", {}).get("inbound_box") or {}
        self._grasp = GraspPlanner(config_dir / "products_catalog.yaml")
        self._motion_profiles = ZoneProfileRegistry(config_dir / "zone_motion_profiles.yaml")
        self._enable_standing_drink_live = False
        self._state = RLock()
        self._busy = False
        self._remote_override = False
        self._saw_remote_pub = False
        self._active_goal = None
        self._stop_reason = None
        self._stop_fault = False
        self._live_bound_error = None
        self._stop_futures = []
        self._callback_group = ReentrantCallbackGroup()
        self._stop_group = ReentrantCallbackGroup()
        self._stop_client = None
        self._joint_state_sub = None
        self._scan_client = self.create_client(
            ScanWorkspace, "/store/scan_workspace", callback_group=self._stop_group,
        )
        robot = workspace["robot"]
        if not self._dry_run:
            from dsr_msgs2.srv import MoveStop

            robot_id = robot["robot_id"].strip("/")
            self._stop_request = MoveStop.Request
            self._stop_client = self.create_client(
                MoveStop, f"/{robot_id}/dsr_controller2/motion/move_stop",
                callback_group=self._stop_group,
            )
            self._joint_state_sub = self.create_subscription(
                JointState, f"/{robot_id}/joint_states", self._on_joint_states, 10,
                callback_group=self._stop_group,
            )
            # Doosan API가 이 노드를 직접 스핀하므로 메인 실행기에 등록하지 않습니다.
            self._dsr_node = rclpy.create_node(
                "store_dsr_client", namespace=robot_id, use_global_arguments=False,
            )
        self._gripper = RG2Gripper(
            settings["gripper"]["ip"], settings["gripper"]["port"],
            gripper_type=settings["gripper"]["type"],
            wait_after_move_sec=settings["gripper"]["wait_after_move_sec"],
            dry_run=self._dry_run,
        )
        self._gripper.connect()
        collision_sensitivity = int(
            self.declare_parameter("collision_sensitivity", int(motion.get("collision_sensitivity", 1))).value
        )
        self._collision_sensitivity = max(0, min(100, collision_sensitivity))
        self._robot = DoosanRobotInterface(
            **robot, home_cartesian=self._guard.poses["home_cartesian"],
            home_joint_deg=self._guard.poses["home_joint_deg"],
            dry_run=self._dry_run, dsr_node=self._dsr_node,
            arrival_tolerance_mm=motion.get("arrival_tolerance_mm", 15.0),
            arrival_angle_tolerance_deg=motion.get("arrival_angle_tolerance_deg", 10.0),
            collision_sensitivity=self._collision_sensitivity,
        )
        if not self._dry_run:
            applied = getattr(self._robot, "_collision_sensitivity_applied", None)
            if applied:
                self.get_logger().info(f"[DSR_SAFETY] 두산 충돌 감지 민감도={self._collision_sensitivity}% 적용 완료")
            else:
                self.get_logger().warning(
                    f"[DSR_SAFETY] 두산 충돌 감지 민감도({self._collision_sensitivity}%) 런타임 변경 미적용 — 제어기 Safety 설정 확인 필요"
                )
        x, y, z, _, _, rz = self._guard.poses["home_cartesian"]
        self._final_pose = [x, y, z, rz]
        self._action = ActionServer(
            self, ExecuteRobotTask, ACTION_NAME, execute_callback=self.execute_callback,
            goal_callback=self.goal_callback, handle_accepted_callback=self.handle_accepted_callback,
            cancel_callback=self.cancel_callback, callback_group=self._callback_group,
        )
        self._stop_sub = self.create_subscription(
            Bool, "/store/emergency_stop", self._on_emergency_stop, 10,
            callback_group=self._stop_group,
        )
        self._remote_sub = self.create_subscription(
            Bool, "/store/mode/remote_override", self._on_remote_override, REMOTE_OVERRIDE_QOS,
            callback_group=self._stop_group,
        )
        self._pending_approach_vec = None
        self._approach_sub = self.create_subscription(
            Float64MultiArray, "/store/grasp_approach_vec", self._on_approach_vec, 10,
            callback_group=self._stop_group,
        )
        self._health = self.create_publisher(NodeHealth, "/store/node_health", 10)
        self._timer = self.create_timer(
            settings["health"]["heartbeat_period_sec"], self._publish_health,
            callback_group=self._callback_group,
        )
        self.get_logger().info(
            f"executor_node 준비 완료 (dry_run={self._dry_run}, vel={self._velocity}, "
            f"acc={self._acceleration}, check_grip={self._check_grip}, apply_depth={self._apply_depth})"
        )

    def destroy_node(self):
        try:
            if self._action is not None:
                self._action.destroy()
            if self._gripper is not None:
                self._gripper.close()
        finally:
            if self._dsr_node is not None:
                self._dsr_node.destroy_node()
            super().destroy_node()

    def _publish_health(self):
        with self._state:
            pub_count = self.count_publishers("/store/mode/remote_override")
            if pub_count > 0:
                self._saw_remote_pub = True
            elif self._remote_override and self._saw_remote_pub:
                self._remote_override = False
                self._saw_remote_pub = False
                self.get_logger().warn("원격 모드 발행자가 종료되어 자동 실행 잠금을 해제했습니다.")
            stopped = self._guard.is_emergency_stopped()
            fault = self._stop_fault
            stop_pending = self._stop_pending()
            remote = self._remote_override
            busy = self._busy
        message = (
            f"dry_run={str(self._dry_run).lower()}, "
            f"busy={str(busy).lower()}, "
            f"remote_override={str(remote).lower()}"
        )
        if stopped:
            message += ", 비상 정지 활성"
        if fault:
            message += ", 급정지 오류 래치"
        if stop_pending:
            message += ", 급정지 응답 대기"
        if remote:
            message += ", 원격 모드 활성"
        self._health.publish(NodeHealth(
            node_name="executor_node", alive=True,
            state="ERROR" if (stopped or fault) else ("WARN" if (remote or stop_pending) else "OK"),
            message=message, stamp=self.get_clock().now().to_msg(),
        ))

    def quick_stop(self):
        if self._stop_client is None:
            return
        with self._state:
            try:
                future = self._stop_client.call_async(self._stop_request(stop_mode=1))
                future.add_done_callback(self._on_quick_stop_done)
                self._stop_futures = [pending for pending in self._stop_futures if not pending.done()]
                self._stop_futures.append(future)
            except Exception as exc:
                self._stop_fault = True
                self.get_logger().error(f"Doosan 급정지 요청 실패 ({exc})")

    def _on_quick_stop_done(self, future):
        try:
            if not future.result().success:
                with self._state:
                    self._stop_fault = True
                self.get_logger().error("Doosan 제어기가 급정지 요청을 거부했습니다.")
        except Exception as exc:
            with self._state:
                self._stop_fault = True
            self.get_logger().error(f"Doosan 급정지 응답 실패 ({exc})")

    def _on_emergency_stop(self, message):
        with self._state:
            self._guard.set_emergency_stop(message.data)
            if message.data:
                if self._busy:
                    self._stop_reason = "emergency"
                self.quick_stop()
            elif not self._stop_pending():
                self._stop_fault = False

    def _on_approach_vec(self, message):
        data = list(getattr(message, "data", []) or [])
        with self._state:
            if len(data) >= 3 and all(isfinite(float(v)) for v in data[:3]):
                self._pending_approach_vec = (float(data[0]), float(data[1]), float(data[2]))
            else:
                self._pending_approach_vec = None

    def _stop_pending(self):
        return any(not future.done() for future in self._stop_futures)

    def _on_remote_override(self, message):
        with self._state:
            self._remote_override = message.data
            if self._remote_override and self._busy:
                if self._stop_reason != "emergency":
                    self._stop_reason = "remote"
                self.quick_stop()
        self._publish_health()

    def goal_callback(self, _request):
        with self._state:
            if self._remote_override or self._busy or self._stop_pending() or self._stop_fault:
                return GoalResponse.REJECT
            return GoalResponse.ACCEPT

    def handle_accepted_callback(self, goal_handle):
        with self._state:
            if not self._busy and not self._stop_pending() and not self._stop_fault:
                self._busy = True
                self._active_goal = goal_handle
                self._live_bound_error = None
                self._stop_reason = "emergency" if self._guard.is_emergency_stopped() else None
                if self._stop_reason is None and self._remote_override:
                    self._stop_reason = "remote"
        # 동시에 수락된 목표도 실행 콜백에서 결과를 반환합니다.
        try:
            goal_handle.execute()
        except Exception:
            self._release_goal(goal_handle)
            raise

    def _release_goal(self, goal_handle):
        released = False
        with self._state:
            if self._active_goal is goal_handle:
                self._active_goal = None
                self._busy = False
                released = True
        if released:
            self._publish_health()

    def cancel_callback(self, goal_handle):
        with self._state:
            if self._active_goal is goal_handle and goal_handle.is_active:
                if self._stop_reason is None:
                    self._stop_reason = "cancel"
                self.quick_stop()
        return CancelResponse.ACCEPT

    def _on_joint_states(self, msg: JointState):
        if self._dry_run or len(msg.position) < 6:
            return
        j6_deg = degrees(float(msg.position[5]))
        if not self._guard.check_j6_limit(j6_deg):
            with self._state:
                if (self._active_goal is not None
                        and self._active_goal.request.action_type != "home"
                        and self._live_bound_error is None):
                    self._live_bound_error = "J6_LIMIT_VIOLATION"
                    self.get_logger().warning(f"[LIVE_GUARD] 실시간 J6 경계 진입 정지: j6={j6_deg:.2f}°")
                    self.quick_stop()

    def _check_live_robot_bounds(self):
        if self._dry_run:
            return
        pose = self._robot.get_current_pose_4d()
        joints = self._robot.get_current_joints()
        if not self._guard.check_j6_limit(joints[5]):
            self.quick_stop()
            raise TaskFailure("J6_LIMIT_VIOLATION", True)
        check = self._guard.validate_pose(pose)
        if not check.ok:
            if check.error_code == "OUT_OF_REACH":
                return
            self.quick_stop()
            self.get_logger().warning(
                f"[LIVE_GUARD] 실시간 로봇 경계 진입 정지 ({check.error_code}): pose={[round(v, 1) for v in pose]}"
            )
            raise TaskFailure(check.error_code, True)

    def _check_interruption(self, goal_handle):
        with self._state:
            if self._live_bound_error is not None:
                raise TaskFailure(self._live_bound_error, True)
            if self._stop_reason == "emergency" or self._guard.is_emergency_stopped():
                raise TaskFailure("CANCELED", True)
            if (self._stop_reason in {"cancel", "remote"} or self._remote_override
                    or goal_handle.is_cancel_requested):
                raise TaskFailure("CANCELED", False)

    def _step(self, handle, stage, index, total, command, *args, **kwargs):
        with self._state:
            self._check_interruption(handle)
        self._check_live_robot_bounds()
        handle.publish_feedback(ExecuteRobotTask.Feedback(stage=stage, progress=index / total))
        if self._dry_run and self._step_delay:
            sleep(self._step_delay)
        with self._state:
            self._check_interruption(handle)
        try:
            command(*args, **kwargs)
        except TaskFailure as exc:
            if exc.code == "J6_LIMIT_VIOLATION":
                self.get_logger().warning(f"J6 차단: stage={stage}")
            else:
                self._log_step_failure(stage, index, total, exc)
            raise
        except Exception as exc:
            self._log_step_failure(stage, index, total, exc)
            raise
        if (
            not self._dry_run
            and stage in ("open_gripper", "repick_open")
            and args
            and isinstance(args[0], (int, float))
            and float(args[0]) >= 30.0
            and hasattr(self._gripper, "get_width_mm")
        ):
            target_open = float(args[0])
            try:
                actual_open = float(self._gripper.get_width_mm())
            except Exception as exc:
                self.get_logger().warning(f"[GRIPPER_OPEN] stage={stage} 실측 폭 조회 실패: {exc}")
            else:
                self.get_logger().info(
                    f"[GRIPPER_OPEN] stage={stage} target={target_open:.1f}mm actual={actual_open:.1f}mm"
                )
                if actual_open < target_open - 25.0:
                    self.get_logger().error(
                        f"[GRIPPER_OPEN_FAIL] 그리퍼가 충분히 열리지 않아 하강을 중단합니다 "
                        f"(target={target_open:.1f}mm, actual={actual_open:.1f}mm)"
                    )
                    raise TaskFailure("GRIPPER_NOT_OPEN", True)
        with self._state:
            self._check_interruption(handle)
        self._check_live_robot_bounds()

    def _log_step_failure(self, stage, index, total, exc):
        pose_text = "unknown"
        width_text = "unknown"
        try:
            cur = self._robot.get_current_pose_6d()
            pose_text = str([round(float(v), 1) for v in cur])
        except Exception:
            pass
        if not self._dry_run and hasattr(self._gripper, "get_width_mm"):
            try:
                width_text = f"{float(self._gripper.get_width_mm()):.1f}mm"
            except Exception:
                pass
        self.get_logger().error(
            f"[STEP_FAIL] stage={stage} ({index}/{total}) pose={pose_text} "
            f"rg2_width={width_text} err={exc}"
        )

    def _finite_pose_4d(self, pose):
        try:
            vals = [float(v) for v in pose]
        except (TypeError, ValueError, OverflowError) as exc:
            raise ReorientPlanningError("INVALID_POSE", "유한한 좌표 4개가 필요합니다.") from exc
        if len(vals) != 4 or not all(map(isfinite, vals)):
            raise ReorientPlanningError("INVALID_POSE", "유한한 좌표 4개가 필요합니다.")
        return vals

    def _checked_pose(self, pose, *, strict=False):
        if not strict and not self._dry_run:
            # 실기에서는 사전 거부 대신 형식만 검증하고, 실제 상태가 경계에 진입할 때 정지합니다.
            return self._finite_pose_4d(pose)
        check = self._guard.validate_pose(pose)
        if not check.ok:
            raise ReorientPlanningError(check.error_code, check.message)
        return check.clamped_pose

    def _predict_j6_after_linear(self, target_rz):
        joints = self._robot.get_current_joints()
        current_j6 = joints[5]
        _, _, _, cur_rx, cur_ry, cur_rz = self._robot.get_current_pose_6d()
        if abs(abs(cur_ry) - 180.0) > 5.0:
            # 기울어진 스캔 자세(예: scan_inbound_pose)에서 수직 하향 자세로 접근할 때는
            # 상공 관절 이동(movej)으로 수평 정렬 및 J6 언와인딩을 수행합니다.
            predicted_j6 = (joints[0] + target_rz + 180.0) % 360.0 - 180.0
            return current_j6, predicted_j6
        # ZYZ 오일러에서 |ry|≈180°일 때 실제 Z축 회전은 (rz - rx)로 결정됩니다.
        current_eff_rz = cur_rz - cur_rx
        delta_rz = (target_rz - current_eff_rz + 180.0) % 360.0 - 180.0
        return current_j6, current_j6 + delta_rz

    def _resolve_speed_pair(self, target_vel: float, target_acc: float) -> tuple[float, float]:
        """비접촉/스캔 전용 속도를 구한다(launch·테스트에서 기본보다 낮춘 경우에는 안전 상한 유지)."""
        vel = float(target_vel)
        acc = float(target_acc)
        if self._velocity < self._default_velocity:
            vel = min(vel, float(self._velocity))
        elif self._velocity > self._default_velocity:
            vel = max(vel, float(self._velocity))
        if self._acceleration < self._default_acceleration:
            acc = min(acc, float(self._acceleration))
        elif self._acceleration > self._default_acceleration:
            acc = max(acc, float(self._acceleration))
        return vel, acc

    def _home_speeds(self) -> tuple[float, float]:
        return self._resolve_speed_pair(self._default_velocity, self._default_acceleration)

    def _free_move_speeds(self) -> tuple[float, float]:
        return self._resolve_speed_pair(self._free_move_velocity, self._free_move_acceleration)

    def _scan_speeds(self) -> tuple[float, float]:
        return self._resolve_speed_pair(self._scan_velocity, self._scan_acceleration)

    def _scan_closeup_speeds(self) -> tuple[float, float]:
        return self._resolve_speed_pair(self._scan_closeup_velocity, self._scan_closeup_acceleration)

    def _move_linear(self, pose, vel=None, acc=None):
        if not self._dry_run:
            current_j6, predicted_j6 = self._robot.predict_linear_j6([*pose[:3], 0.0, 180.0, pose[3]])
        else:
            current_j6, predicted_j6 = self._predict_j6_after_linear(pose[3])
        if not (self._guard.check_j6_limit(current_j6) and self._guard.check_j6_limit(predicted_j6)):
            self.get_logger().warning(
                f"J6 직선 이동 거부: current_deg={current_j6:.2f}, predicted_deg={predicted_j6:.2f}, pose={pose}"
            )
            raise TaskFailure("J6_LIMIT_VIOLATION", True)
        self._robot.move_linear_4d(
            pose, self._velocity if vel is None else vel, self._acceleration if acc is None else acc,
        )

    def _raise_for_approach(self, handle, pose, move_6d=None, *, raise_at_same_xy=False, vel=None, acc=None):
        current = self._robot.get_current_pose_6d()
        if current[2] < pose[2] and (raise_at_same_xy or current[:2] != pose[:2]):
            # 현재 XY에서 먼저 상승한 뒤 목표 XY로 이동합니다.
            vertical = self._checked_pose([*current[:2], pose[2], current[5]])
            if not self._dry_run and not raise_at_same_xy and current[2] >= 225.0:
                # 이미 3단 상단(207mm) 위 공중에 떠 있는 외곽 자세(예: 근접 스캔 r≈615mm, Z=244mm)에서
                # 제자리 수직 상승(Z=260mm)이 M0609 상공 돔 한계를 넘으면, 제자리 상승을 생략하고
                # 후속 관절 이동(_transit_to_6d)으로 안쪽을 향해 상승 이동한다.
                vertical_6d = [*vertical[:3], current[3], current[4], vertical[3]]
                try:
                    self._solve_transit_ik(vertical_6d, list(self._robot.get_current_joints()))
                except ReorientPlanningError:
                    self.get_logger().info(
                        f"[RAISE_SKIP] 현재 Z={current[2]:.1f}mm 외곽({current[0]:.1f},{current[1]:.1f})에서 "
                        f"수직 상승(Z={pose[2]:.1f}mm) IK 한계 초과 -> 후속 상공 이동으로 전환"
                    )
                    return True
            self._check_interruption(handle)
            try:
                if move_6d is None:
                    self._robot.move_linear_4d(
                        vertical,
                        self._velocity if vel is None else vel,
                        self._acceleration if acc is None else acc,
                        rx=current[3], ry=current[4],
                    )
                else:
                    move_6d([*vertical[:3], *current[3:]])
            except MotionUnreachableError:
                self._check_interruption(handle)
                if (
                    not self._dry_run and not raise_at_same_xy
                    and self._robot.get_current_pose_6d()[2] >= 225.0
                ):
                    self.get_logger().info(
                        f"[RAISE_SKIP] 현재 Z={current[2]:.1f}mm 외곽에서 직선 수직 상승(Z={pose[2]:.1f}mm) "
                        f"미도달 -> 후속 관절 상공 이동(_transit_to_6d)으로 전환"
                    )
                    return True
                raise
        return False

    def _approach(self, handle, pose):
        free_vel, free_acc = self._free_move_speeds()
        raise_skipped = self._raise_for_approach(handle, pose, vel=free_vel, acc=free_acc)
        self._check_interruption(handle)
        current = self._robot.get_current_pose_6d()
        pose_6d = [*pose[:3], 0.0, 180.0, pose[3]]
        if raise_skipped and not self._dry_run:
            self._transit_to_6d(handle, pose_6d, free_vel, free_acc, True)
            return
        reference = self._robot.get_current_joints()
        try:
            joints = self._approach_joint_target(pose_6d, current, reference)
        except MotionUnreachableError as exc:
            if self._dry_run:
                raise
            self.get_logger().warning(f"[OUT_OF_REACH_BYPASS] _approach IK 불가 -> 직선 접근 ({exc})")
            joints = None
        if joints is None:
            try:
                self._move_linear(pose, free_vel, free_acc)
                return
            except MotionUnreachableError:
                self._check_interruption(handle)
                if not self._dry_run:
                    self._transit_to_6d(handle, pose_6d, free_vel, free_acc, True)
                    return
                raise
        if not self._dry_run:
            try:
                self._check_joint_path_fkin(reference, joints)
            except ReorientPlanningError:
                # 외곽 자세 간 직접 관절 이동이 작업 범위(x_max/z_max) 밖으로 부풀면
                # 작업 공간 중앙 상공 허브(X=450mm, Z>=230mm)를 거쳐 안전하게 재진입한다.
                hub_y = max(-220.0, min(150.0, 0.5 * (current[1] + pose[1])))
                hub_z = min(self._guard.bounds["z_max"] - 20.0, max(230.0, pose[2]))
                hub_6d = [450.0, hub_y, hub_z, 0.0, 180.0, pose[3]]
                hub_joints = self._solve_transit_ik(hub_6d, reference)
                self._check_joint_path_fkin(reference, hub_joints)
                self._move_joint(hub_joints, hub_6d, vel=free_vel, acc=free_acc)
                self._robot.verify_cartesian_arrival(hub_6d)
                self._check_interruption(handle)
                reference = self._robot.get_current_joints()
                joints = self._approach_joint_target(pose_6d, self._robot.get_current_pose_6d(), reference)
                if joints is None:
                    self._move_linear(pose, free_vel, free_acc)
                    return
                self._check_joint_path_fkin(reference, joints)
        self._move_joint(joints, pose_6d, vel=free_vel, acc=free_acc)
        if not self._dry_run:
            self._robot.verify_cartesian_arrival(pose_6d)

    def _approach_joint_target(self, pose, current, reference):
        tilted = abs(abs(current[4]) - 180.0) > 5.0 or abs(abs(pose[4]) - 180.0) > 5.0
        outer_reach = hypot(pose[0], pose[1]) >= 580.0 or hypot(current[0], current[1]) >= 580.0
        inbound_hover = current[1] < -335.0 and current[2] >= 250.0
        if not tilted and not outer_reach and not inbound_hover:
            if self._dry_run:
                return None
            try:
                cur_j6, pred_j6 = self._robot.predict_linear_j6(pose)
            except MotionUnreachableError:
                pass
            else:
                # 90°를 초과하는 큰 회전(특히 ±180° 부근)을 movel로 실행하면 Doosan 제어기가 반대 방향으로
                # J6를 감아 +206°처럼 한계(±170°)를 초과할 수 있으므로 movej(IK 명시 각도)로 안전하게 접근한다.
                if abs(pred_j6 - cur_j6) <= 90.0 and self._guard.check_j6_limit(pred_j6):
                    return None
        if not self._guard.check_j6_limit(reference[5]):
            raise TaskFailure("J6_LIMIT_VIOLATION", True)
        if self._dry_run:
            joints = list(reference)
            joints[5] = (reference[0] + pose[5] + 180.0) % 360.0 - 180.0
            return joints
        joints = self._robot.solve_continuous_ik(
            pose, list(reference),
            max_joint_deltas=(160.0, 120.0, 120.0, 120.0, 140.0, 300.0),
            max_j3_abs=134.0,
            j6_limits=(self._guard.j6_min_deg, self._guard.j6_max_deg),
            max_j2_abs=92.0,
            preserve_wrist_direction=True,
        )
        if joints is None:
            # 폐기통(outer_dest_tilt)·근접 스캔 직후 외곽 선반(tier_3_1 등) 이동 시 손목 방향(J4/J5) 전환 및 완화된 관절폭 허용 폴백(J6 검사 유지)
            joints = self._robot.solve_continuous_ik(
                pose, list(reference),
                max_joint_deltas=(180.0, 145.0, 145.0, 210.0, 175.0, 340.0),
                max_j3_abs=145.0,
                j6_limits=(self._guard.j6_min_deg, self._guard.j6_max_deg),
                max_j2_abs=112.0,
                preserve_wrist_direction=False,
            )
        if joints is None:
            raise MotionUnreachableError("상공 접근 자세의 연속 관절 해가 없습니다.")
        return joints

    def _move_joint(self, joints, simulated_pose=None, *, vel=None, acc=None):
        if not self._guard.check_j6_limit(joints[5]):
            raise TaskFailure("J6_LIMIT_VIOLATION", True)
        vel = self._velocity if vel is None else vel
        acc = self._acceleration if acc is None else acc
        if simulated_pose is None:
            self._robot.move_joint(joints, vel, acc)
        else:
            self._robot.move_joint(
                joints, vel, acc, simulated_pose=simulated_pose,
            )

    def _move_linear_6d(self, handle, pose, vel=None, acc=None):
        current, predicted = self._robot.predict_linear_j6(pose)
        if not all(self._guard.check_j6_limit(j6) for j6 in (current, predicted)):
            raise TaskFailure("J6_LIMIT_VIOLATION", True)
        self._check_interruption(handle)
        self._robot.move_linear_6d(
            pose, self._velocity if vel is None else vel, self._acceleration if acc is None else acc,
        )
        self._check_interruption(handle)
        if not self._guard.check_j6_limit(self._robot.get_current_joints()[5]):
            raise TaskFailure("J6_LIMIT_VIOLATION", True)

    def _solve_transit_ik(self, pose, reference):
        joints = self._robot.solve_continuous_ik(
            pose, reference,
            max_joint_deltas=(160.0, 120.0, 120.0, 160.0, 140.0, 300.0),
            max_j3_abs=134.0,
            j6_limits=(self._guard.j6_min_deg, self._guard.j6_max_deg),
            max_j2_abs=92.0,
            preserve_wrist_direction=True,
        )
        if joints is None:
            joints = self._robot.solve_continuous_ik(
                pose, reference,
                max_joint_deltas=(180.0, 145.0, 145.0, 210.0, 175.0, 340.0),
                max_j3_abs=145.0,
                j6_limits=(self._guard.j6_min_deg, self._guard.j6_max_deg),
                max_j2_abs=112.0,
                preserve_wrist_direction=False,
            )
        if joints is None:
            raise ReorientPlanningError("OUT_OF_REACH", "transit의 연속 관절 해가 없습니다.")
        return joints

    def _transit_to_6d(self, handle, pose, max_vel=25.0, max_acc=25.0, allow_above_default=False):
        if allow_above_default:
            vel, acc = self._resolve_speed_pair(max_vel, max_acc)
        else:
            vel = min(self._velocity, max_vel)
            acc = min(self._acceleration, max_acc)
        reference = list(self._robot.get_current_joints())
        if not self._guard.check_j6_limit(reference[5]):
            raise TaskFailure("J6_LIMIT_VIOLATION", True)
        joints = self._solve_transit_ik(pose, reference)
        self._check_joint_path_fkin(reference, joints)
        self._check_interruption(handle)
        self._move_joint(joints, pose, vel=vel, acc=acc)
        self._check_interruption(handle)
        self._robot.verify_cartesian_arrival(pose)

    def _solve_side_orientation(self, pose, reference):
        joints = self._robot.solve_continuous_ik(
            pose, reference,
            max_joint_deltas=(160.0, 120.0, 120.0, 180.0, 140.0, 300.0),
            max_j3_abs=134.0,
            max_j5_abs=130.0,
            j6_limits=(self._guard.j6_min_deg, self._guard.j6_max_deg),
            max_j2_abs=92.0,
        )
        if joints is None:
            raise ReorientPlanningError("OUT_OF_REACH", "orient_side의 연속 관절 해가 없습니다.")
        return joints

    def _orient_to_6d(self, handle, pose, vel, acc):
        vel = min(vel, 25.0)
        acc = min(acc, 25.0)
        if self._dry_run:
            self._move_linear_6d(handle, pose, vel, acc)
            return

        reference = list(self._robot.get_current_joints())
        if not self._guard.check_j6_limit(reference[5]):
            raise TaskFailure("J6_LIMIT_VIOLATION", True)
        joints = self._solve_side_orientation(pose, reference)
        self._check_joint_path_fkin(reference, joints)
        self._check_interruption(handle)
        self._move_joint(joints, pose, vel=vel, acc=acc)
        self._check_interruption(handle)
        self._robot.verify_cartesian_arrival(pose)
        if not self._guard.check_j6_limit(self._robot.get_current_joints()[5]):
            raise TaskFailure("J6_LIMIT_VIOLATION", True)

    def _verify_grasp(self, handle, grasp, above_target, retreat=None):
        if not self._check_grip:
            return
        gripped = bool(self._gripper.is_grip_detected())
        actual_w = None
        if hasattr(self._gripper, "get_width_mm"):
            try:
                actual_w = float(self._gripper.get_width_mm())
            except Exception:
                actual_w = None
        if not self._dry_run or not gripped:
            tcp_text = "unknown"
            try:
                cur = self._robot.get_current_pose_6d()
                tcp_text = str([round(float(v), 1) for v in cur[:3]])
            except Exception:
                pass
            diag = ""
            if not gripped and actual_w is not None:
                if actual_w <= max(5.0, grasp.grasp_width_mm + 5.0):
                    diag = " hint=허공파지/미끄럼(Z높음 또는 XY이탈)"
                elif actual_w >= grasp.open_width_mm - 15.0:
                    diag = " hint=미닫힘/모서리걸림(각도·XY확인)"
                else:
                    diag = " hint=약한파지/미감지"
            w_str = f"{actual_w:.1f}mm" if actual_w is not None else "n/a"
            self.get_logger().info(
                f"[GRASP_CHECK] cat={grasp.category} open={grasp.open_width_mm:.1f} "
                f"target={grasp.grasp_width_mm:.1f} actual={w_str} gripped={gripped} "
                f"tcp={tcp_text}{diag}"
            )
        if not gripped:
            self._step(handle, "grasp_fail_retreat", 0, 1, retreat or self._move_linear, above_target)
            self._step(handle, "grasp_fail_release", 1, 1, self._gripper.open_mm,
                       grasp.open_width_mm, grasp.grasp_force_n)
            raise TaskFailure("GRASP_FAIL", True)
        return actual_w

    def _execute_oriented_waypoints(self, handle, waypoints, grasp, open_args, move_args):
        def move(pose):
            self._move_linear_6d(handle, pose)

        def approach(pose):
            self._raise_for_approach(handle, pose, move)
            move(pose)

        joint_targets = None

        def plan_joint_moves(start_index):
            reference = self._robot.get_current_joints()
            prev_pose = (
                [*waypoints[start_index - 1].pose[:3], *waypoints[start_index - 1].orientation_zyz]
                if start_index > 0 else None
            )
            targets = []
            for waypoint in waypoints[start_index:]:
                if waypoint.action not in {"move_joint_6d", "move_linear"}:
                    continue
                pose = [*waypoint.pose[:3], *waypoint.orientation_zyz]
                self._check_interruption(handle)
                if waypoint.action == "move_linear" and prev_pose is not None:
                    mid_pose = [
                        (start + end) / 2.0 for start, end in zip(prev_pose[:3], pose[:3])
                    ] + pose[3:]
                    mid_joints = self._robot.solve_continuous_ik(
                        mid_pose, reference,
                        j6_limits=(self._guard.j6_min_deg, self._guard.j6_max_deg),
                        max_joint_deltas=(65.0, 90.0, 95.0, 110.0, 185.0, 185.0),
                        max_j3_abs=134.0,
                    )
                    if mid_joints is None:
                        raise ReorientPlanningError(
                            "OUT_OF_REACH", "길이축 회전 직선 구간의 중간 연속 관절 해가 없습니다.",
                        )
                    self._check_joint_path_fkin(reference, mid_joints)
                    reference = mid_joints
                joints = self._robot.solve_continuous_ik(
                    pose, reference, j6_limits=(self._guard.j6_min_deg, self._guard.j6_max_deg),
                    max_joint_deltas=(65.0, 90.0, 95.0, 110.0, 185.0, 185.0),
                    max_j3_abs=134.0,
                )
                if joints is None:
                    raise ReorientPlanningError("OUT_OF_REACH", "길이축 회전의 연속 관절 해가 없습니다.")
                self._check_joint_path_fkin(reference, joints)
                if waypoint.action == "move_joint_6d":
                    targets.append(joints)
                reference = joints
                prev_pose = pose
            return iter(targets)

        def move_oriented_joint(joints, pose):
            self._check_joint_path_fkin(self._robot.get_current_joints(), joints)
            self._check_interruption(handle)
            self._move_joint(joints, pose)
            self._check_interruption(handle)
            self._robot.verify_cartesian_arrival(pose)

        total = len(waypoints) + 1
        self._step(handle, "open_gripper", 1, total, self._gripper.open_mm, *open_args)
        retreat_pose = None
        for index, waypoint in enumerate(waypoints, 2):
            if waypoint.action == "grasp":
                self._step(handle, waypoint.stage, index, total, self._gripper.move_mm, *move_args)
                if waypoint.check_grip:
                    self._verify_grasp(handle, grasp, retreat_pose, move)
            elif waypoint.action == "release":
                self._step(handle, waypoint.stage, index, total, self._gripper.open_mm, *open_args)
            else:
                pose = [*waypoint.pose[:3], *waypoint.orientation_zyz]
                if waypoint.action == "move_joint_6d":
                    if joint_targets is None:
                        # 접근 상공에서 파지·회전·배치·복귀 경로까지 먼저 확인합니다.
                        joint_targets = plan_joint_moves(index - 2)
                    self._step(handle, waypoint.stage, index, total, move_oriented_joint,
                               next(joint_targets), pose)
                    if waypoint.stage == "tilt_approach":
                        retreat_pose = pose
                    continue
                command = approach if waypoint.stage == "approach" else move
                self._step(handle, waypoint.stage, index, total, command, pose)
                if waypoint.stage in {"approach", "reapproach_stage2"}:
                    retreat_pose = pose

    def _execute_gentle_flip(self, handle, target, grasp, open_args, move_args):
        current_j6, expected_j6 = self._predict_j6_after_linear(target[3])
        if not self._guard.check_j6_limit(current_j6):
            raise TaskFailure("J6_LIMIT_VIOLATION", True)
        tilt = self._gentle_tilt_deg
        waypoints = plan_gentle_flip(
            target, self._robot.get_current_joints()[4], expected_j6,
            self._guard, tilt, self._flip_lift_delta_mm,
            release_clearance_mm=self._release_clearance_mm,
        )
        (
            approach, descend, grip, lift, tilt_point,
            place_flip, release, lift_after, restore, retreat,
        ) = waypoints
        total = len(waypoints) + 1
        self._step(handle, "open_gripper", 1, total, self._gripper.open_mm, *open_args)
        self._step(handle, approach.stage, 2, total, self._approach, handle, approach.pose)
        self._step(handle, descend.stage, 3, total, self._move_linear, descend.pose)
        self._step(handle, grip.stage, 4, total, self._gripper.move_mm, *move_args)
        self._verify_grasp(handle, grasp, approach.pose)
        self._step(handle, lift.stage, 5, total, self._move_linear, lift.pose)

        # 직선 이동 이후의 실제 관절 자세를 기준으로 J5만 변경하고 정기구학으로 TCP 범위를 검증합니다.
        joints = list(self._robot.get_current_joints())
        j5 = joints[4]
        delta_j5 = -tilt if j5 >= 0.0 else tilt
        tilted_j5 = j5 + delta_j5
        if not all(isfinite(angle) and abs(angle) <= 125.0 for angle in (j5, tilted_j5)):
            raise ReorientPlanningError("OUT_OF_REACH", "J5 안전 각도 범위를 초과합니다.")
        if not self._guard.check_j6_limit(joints[5]):
            raise TaskFailure("J6_LIMIT_VIOLATION", True)
        for fraction in (0.5, 1.0):
            sample = joints.copy()
            sample[4] = j5 + delta_j5 * fraction
            predicted_pose = self._robot.predict_forward_pose(sample)
            if predicted_pose is not None:
                check = self._guard.validate_pose([*predicted_pose[:3], predicted_pose[5]])
                if not check.ok:
                    raise ReorientPlanningError(
                        check.error_code, "J5 회전 궤적이 작업 범위를 벗어납니다.",
                    )
        tilted_joints = joints.copy()
        tilted_joints[4] = tilted_j5
        speeds = (
            min(self._velocity, self._slow_velocity),
            min(self._acceleration, self._slow_acceleration),
        )
        self._step(handle, tilt_point.stage, 6, total, self._robot.move_joint, tilted_joints, *speeds)
        tilted_pose = self._robot.get_current_pose_6d()
        place_z = min(tilted_pose[2], place_flip.pose[2])
        place_6d = [*tilted_pose[:2], place_z, *tilted_pose[3:]]
        self._checked_pose([*place_6d[:3], place_6d[5]])
        self._step(handle, place_flip.stage, 7, total, self._move_linear_6d, handle, place_6d, *speeds)
        self._step(handle, release.stage, 8, total, self._gripper.open_mm, *open_args)
        self._step(handle, lift_after.stage, 9, total, self._move_linear_6d, handle, tilted_pose, *speeds)
        if not self._guard.check_j6_limit(self._robot.get_current_joints()[5]):
            raise TaskFailure("J6_LIMIT_VIOLATION", True)
        self._step(handle, restore.stage, 10, total, self._robot.move_joint, joints, *speeds)
        self._step(handle, retreat.stage, 11, total, self._move_linear, retreat.pose)

    def _check_j5_arc_fkin(self, base_joints, delta_j5):
        j5 = base_joints[4]
        for fraction in (0.5, 1.0):
            sample = base_joints.copy()
            sample[4] = j5 + delta_j5 * fraction
            predicted_pose = self._robot.predict_forward_pose(sample)
            if predicted_pose is not None:
                self._checked_pose([*predicted_pose[:3], predicted_pose[5]])
            elif not self._dry_run:
                raise ReorientPlanningError("OUT_OF_REACH", "J5 회전 궤적의 정기구학을 확인할 수 없습니다.")

    def _execute_edge_pivot_flip(self, handle, target, grasp, open_args, move_args):
        joints = self._robot.get_current_joints()
        tilt = self._pivot_tilt_deg
        try:
            waypoints = plan_edge_pivot_flip(
                target, joints[4], joints[5], self._guard,
                edge_offset_mm=self._edge_offset_mm, pivot_lift_mm=self._pivot_lift_mm,
                pivot_tilt_deg=tilt, drag_forward_mm=self._drag_forward_mm,
                release_z_offset_mm=self._release_z_offset_mm,
            )
        except ReorientPlanningError as exc:
            if exc.error_code != "OUT_OF_REACH":
                raise
            self.get_logger().warn(
                f"가장자리 피벗 공간 부족({exc})으로 소각도 gentle_flip으로 대체합니다."
            )
            self._execute_gentle_flip(handle, target, grasp, open_args, move_args)
            return
        approach, descend, grip, lift, tilt_point, drag, release, lift_after, restore, retreat = waypoints
        total = len(waypoints) + 1
        self._step(handle, "open_gripper", 1, total, self._gripper.open_mm, *open_args)
        self._step(handle, approach.stage, 2, total, self._approach, handle, approach.pose)
        self._step(handle, descend.stage, 3, total, self._move_linear, descend.pose)
        self._step(handle, grip.stage, 4, total, self._gripper.move_mm, *move_args)
        self._verify_grasp(handle, grasp, approach.pose)
        self._step(handle, lift.stage, 5, total, self._move_linear, lift.pose)

        # 직선 상승 후 실제 관절 자세로 J5의 특이점 여유(|J5|>=20°)와 TCP 궤적을 다시 확인합니다.
        joints = list(self._robot.get_current_joints())
        j5 = joints[4]
        effective_tilt = min(tilt, abs(j5) - 20.0)
        if effective_tilt < 20.0 or abs(j5) > 125.0:
            raise ReorientPlanningError("OUT_OF_REACH", "J5 특이점 또는 안전 각도 범위를 벗어납니다.")
        delta_j5 = -effective_tilt if j5 >= 0.0 else effective_tilt
        tilted_j5 = j5 + delta_j5
        if not (20.0 <= abs(tilted_j5) <= 125.0 and j5 * tilted_j5 > 0):
            raise ReorientPlanningError("OUT_OF_REACH", "J5 특이점 또는 안전 각도 범위를 벗어납니다.")
        if not self._guard.check_j6_limit(joints[5]):
            raise TaskFailure("J6_LIMIT_VIOLATION", True)
        self._check_j5_arc_fkin(joints, delta_j5)

        speeds = (
            min(self._velocity, self._slow_velocity),
            min(self._acceleration, self._slow_acceleration),
        )
        tilted_joints = joints.copy()
        tilted_joints[4] = tilted_j5
        self._step(handle, tilt_point.stage, 6, total, self._robot.move_joint, tilted_joints, *speeds)

        tilted_pose = self._robot.get_current_pose_6d()
        x, y = target[:2]
        radial = hypot(x, y)
        ux, uy = (x / radial, y / radial) if radial > 1e-6 else (1.0, 0.0)
        drag_6d = [
            tilted_pose[0] + ux * self._drag_forward_mm,
            tilted_pose[1] + uy * self._drag_forward_mm,
            min(tilted_pose[2], drag.pose[2]),
            *tilted_pose[3:],
        ]
        lift_6d = [*drag_6d[:2], tilted_pose[2], *tilted_pose[3:]]
        self._checked_pose([*drag_6d[:3], drag_6d[5]])
        self._checked_pose([*lift_6d[:3], lift_6d[5]])
        self._step(handle, drag.stage, 7, total, self._move_linear_6d, handle, drag_6d, *speeds)
        self._step(handle, release.stage, 8, total, self._gripper.open_mm, *open_args)
        self._step(handle, lift_after.stage, 9, total, self._move_linear_6d, handle, lift_6d, *speeds)

        # 드래그 후 관절에서 J5만 복원하며, 복원 궤적도 정기구학으로 검증합니다.
        post_joints = list(self._robot.get_current_joints())
        post_j5 = post_joints[4]
        restored_joints = post_joints.copy()
        restored_joints[4] -= delta_j5
        if not (20.0 <= abs(post_j5) <= 125.0 and 20.0 <= abs(restored_joints[4]) <= 125.0
                and post_j5 * restored_joints[4] > 0):
            raise ReorientPlanningError("OUT_OF_REACH", "J5 복원 각도가 안전 범위를 벗어납니다.")
        if not self._guard.check_j6_limit(restored_joints[5]):
            raise TaskFailure("J6_LIMIT_VIOLATION", True)
        self._check_j5_arc_fkin(post_joints, -delta_j5)
        self._step(handle, restore.stage, 10, total, self._robot.move_joint, restored_joints, *speeds)
        self._step(handle, retreat.stage, 11, total, self._move_linear, retreat.pose)

    def _check_joint_path_fkin(self, start_joints, end_joints, fractions=(0.25, 0.5, 0.75, 1.0),
                               *, check_clearance=None):
        z_max = self._guard.bounds["z_max"]
        cur_z = self._robot.get_current_pose_6d()[2]
        high_start_z = cur_z if cur_z > z_max else None
        for fraction in fractions:
            joints = [
                start + fraction * (end - start) for start, end in zip(start_joints, end_joints)
            ]
            predicted = self._robot.predict_forward_pose(joints)
            if predicted is not None:
                check_z = predicted[2]
                if fraction < 1.0 and high_start_z is not None and check_z <= high_start_z + 10.0:
                    check_z = min(check_z, z_max)
                self._checked_pose([predicted[0], predicted[1], check_z, predicted[5]], strict=True)
                if check_clearance is not None:
                    check_clearance(predicted)
            elif not self._dry_run:
                raise ReorientPlanningError("OUT_OF_REACH", "관절 이동 경로의 정기구학을 확인할 수 없습니다.")

    def _execute_back_tilt_vertical_flip(
        self, handle, target, grasp, open_args, move_args, *, measured_grasp_point=None,
    ):
        robot = self._robot
        cur_joints = list(robot.get_current_joints())
        params = dict(self._vertical_flip_params)
        if grasp.vertical_edge_offset_mm is not None:
            params["edge_offset_mm"] = grasp.vertical_edge_offset_mm
        if grasp.vertical_back_tilt_deg is not None:
            params["back_tilt_deg"] = grasp.vertical_back_tilt_deg
        if grasp.vertical_fwd_tilt_deg is not None:
            params["fwd_tilt_deg"] = grasp.vertical_fwd_tilt_deg
        if grasp.vertical_sweep_mm is not None:
            params["sweep_y_mm"] = grasp.vertical_sweep_mm
        if grasp.vertical_lift_delta_mm is not None:
            params["lift_delta_mm"] = grasp.vertical_lift_delta_mm
        if grasp.vertical_mid_z_delta_mm is not None:
            params["mid_z_delta_mm"] = grasp.vertical_mid_z_delta_mm
        if grasp.vertical_release_z_delta_mm is not None:
            params["release_z_delta_mm"] = grasp.vertical_release_z_delta_mm
        params["corner_x_offset_mm"] = grasp.vertical_corner_x_offset_mm
        params["entry_axis"] = grasp.vertical_entry_axis
        if (
            measured_grasp_point is not None
            and len(measured_grasp_point) >= 4
            and all(map(isfinite, measured_grasp_point[:4]))
            and float(measured_grasp_point[3]) > 0.5
        ):
            # 카메라 Depth+실루엣 3D 점군에서 직접 측정한 실제 코너/모서리 좌표를 오프셋 대신 직접 사용한다.
            rz_rad = radians(float(target[3]))
            dx_m = float(measured_grasp_point[0]) - float(target[0])
            dy_m = float(measured_grasp_point[1]) - float(target[1])
            m_ox = dx_m * cos(rz_rad) - dy_m * sin(rz_rad)
            m_oy = dx_m * sin(rz_rad) + dy_m * cos(rz_rad)
            if grasp.vertical_entry_axis == "x" and 25.0 <= m_ox <= 95.0 and -128.0 <= m_oy <= -45.0:
                # 180° 반전(reorient)은 공중(Z=290mm) 넘기기 중 끝단 이탈을 막기 위해
                # 수직 픽업용 최외곽 끝점(-9.5mm)과 분리하여 검증된 반전 안정 구간(+59..+72, -96..-106mm)을 유지한다.
                r_ox = max(59.0, min(72.0, m_ox)) if grasp.category == "postick" else m_ox
                r_oy = min(-96.0, max(-106.0, m_oy)) if grasp.category == "postick" else m_oy
                params["corner_x_offset_mm"] = r_ox
                params["edge_offset_mm"] = -r_oy
                self.get_logger().info(
                    f"[REORIENT_PC] cat={grasp.category} measured={[round(float(v), 1) for v in measured_grasp_point[:3]]} "
                    f"-> corner_x={r_ox:.1f}, edge={-r_oy:.1f} (반전 안전 구간 보호)"
                )
            elif grasp.vertical_entry_axis == "y" and -92.0 <= m_oy <= -74.0:
                params["edge_offset_mm"] = -m_oy
                self.get_logger().info(
                    f"[REORIENT_PC] cat={grasp.category} measured={[round(float(v), 1) for v in measured_grasp_point[:3]]} "
                    f"-> edge={-m_oy:.1f} (카탈로그 고정 오프셋 대체)"
                )
        approach, descend, grip, lift, mid, flip, release, reverse, retreat = (
            plan_back_tilt_vertical_flip(target, cur_joints[5], self._guard, **params)
        )

        j6_limits = (self._guard.j6_min_deg, self._guard.j6_max_deg)

        def solve(pose, reference, *, max_joint_deltas=None, stage="ik"):
            kwargs = {"j6_limits": j6_limits}
            if max_joint_deltas is not None:
                kwargs["max_joint_deltas"] = max_joint_deltas
            joints = robot.solve_continuous_ik(pose, reference, **kwargs)
            if joints is None:
                self.get_logger().warning(
                    f"[VERT_FLIP_IK_FAIL] stage={stage} cat={grasp.category} "
                    f"pose={[round(v, 1) for v in pose]} ref={[round(v, 1) for v in reference]} "
                    f"deltas={max_joint_deltas}"
                )
                raise ReorientPlanningError("OUT_OF_REACH", "길이 방향 반전에 필요한 연속 관절 해가 없습니다.")
            return joints

        rz = approach.pose[3]
        entry_axis = grasp.vertical_entry_axis
        sign = grasp.vertical_tilt_sign
        fwd_sign = sign if grasp.vertical_fwd_tilt_sign is None else grasp.vertical_fwd_tilt_sign
        j6_off = grasp.vertical_j6_offset_deg
        # ZYZ [90 - rz, sign * (180 - tilt), 90 + j6_off]은 tilt->0에서 [0, 180, rz + j6_off]와 연속입니다.
        tilt_rx = (90.0 - rz + 180.0) % 360.0 - 180.0
        tilt_gamma = (90.0 + j6_off + 180.0) % 360.0 - 180.0
        mid_rz = (rz + j6_off + 180.0) % 360.0 - 180.0
        if entry_axis == "x":
            x_rx = (grasp.vertical_entry_yaw_deg - rz + 180.0) % 360.0 - 180.0
            if abs(params["back_tilt_deg"]) < 1e-6:
                # 수직(0°) 인형뽑기 진입: J6만 entry_yaw + j6_off 회전시켜 두 손가락이 꼭짓점 양옆 빈 공간으로 하강합니다.
                back_rz = (rz + grasp.vertical_entry_yaw_deg + j6_off + 180.0) % 360.0 - 180.0
                back_orientation = [0.0, 180.0, back_rz]
            else:
                # 45° 대각선 두 손가락 수평 유지(toolX Z=0) + 팔 각도만 back_tilt_deg(예: 30°) 눕혀 진입합니다.
                back_gamma = (-90.0 + j6_off + 180.0) % 360.0 - 180.0
                back_orientation = [x_rx, sign * (180.0 - params["back_tilt_deg"]), back_gamma]
            # 실기에서 rz>0일 때 넘기기(flip_over)가 +X(3단 진열대)로 꺾이며 카메라(+78mm/-216mm)가
            # 진열대/상단 구조물에 부딪히는 것을 막기 위해 넘기기 방향각은 0° 이하로 제한하고 X<=260mm를 유지한다.
            if not self._dry_run and rz > 0.0:
                safe_flip_rx = 90.0
                fwd_orientation = [safe_flip_rx, fwd_sign * (180.0 - params["fwd_tilt_deg"]), tilt_gamma]
            else:
                fwd_orientation = [tilt_rx, fwd_sign * (180.0 - params["fwd_tilt_deg"]), tilt_gamma]
        else:
            back_orientation = [tilt_rx, sign * (180.0 - params["back_tilt_deg"]), tilt_gamma]
            fwd_orientation = [tilt_rx, fwd_sign * (180.0 - params["fwd_tilt_deg"]), tilt_gamma]
        mid_tilt = params["mid_tilt_deg"]
        mid_orientation = (
            [0.0, 180.0, mid_rz] if abs(mid_tilt) < 1e-6 else [tilt_rx, sign * (180.0 - mid_tilt), tilt_gamma]
        )
        app_6d = [*approach.pose[:3], *back_orientation]
        grp_6d = [*descend.pose[:3], *back_orientation]
        mid_6d = [*mid.pose[:3], *mid_orientation]
        flip_xyz = list(flip.pose[:3])
        if entry_axis == "x" and not self._dry_run and flip_xyz[0] > 260.0:
            flip_xyz[0] = 260.0
        end_6d = [*flip_xyz, *fwd_orientation]
        retreat_6d = [*retreat.pose[:3], 0.0, 180.0, rz]

        # entry_axis='x'(포스틱 50° 대각 진입 → 0° 수직 → 60° 넘기기)는 scan_flip_pose 직후 J4/J5 회전 폭이
        # 빼빼로(30°→45°)보다 크므로, 공중 접근·롤링 허용 변화량을 넉넉히 두고 FK 충돌 검사로 안전을 보장한다.
        init_deltas = (
            (180.0, 120.0, 120.0, 200.0, 180.0, 240.0)
            if entry_axis == "x"
            else (180.0, 120.0, 120.0, 120.0, 120.0, 180.0)
        )
        roll_deltas = (
            (110.0, 100.0, 105.0, 125.0, 95.0, 150.0)
            if entry_axis == "x"
            else (95.0, 90.0, 95.0, 85.0, 65.0, 110.0)
        )
        slide_in = grasp.vertical_slide_in_y_mm
        if slide_in > 0.0:
            # 옆에서 봤을 때 ㄷ자 진입: entry_axis='x'면 진입 각도(x_rx) 반대 바깥에서 대각선/정면 슬라이드 진입
            rz_rad = radians(rz)
            if entry_axis == "x":
                slide_rad = radians(x_rx)
                out_x = descend.pose[0] + slide_in * cos(slide_rad)
                out_y = descend.pose[1] + slide_in * sin(slide_rad)
            else:
                out_x = descend.pose[0] - slide_in * sin(rz_rad)
                out_y = descend.pose[1] - slide_in * cos(rz_rad)
            out_app_pose = self._checked_pose([out_x, out_y, approach.pose[2], rz])
            out_pre_pose = self._checked_pose([out_x, out_y, descend.pose[2], rz])
            out_app_6d = [*out_app_pose[:3], *back_orientation]
            out_pre_6d = [*out_pre_pose[:3], *back_orientation]
            j_out_app = solve(out_app_6d, cur_joints, max_joint_deltas=init_deltas, stage="out_app")
            j_out_pre = solve(out_pre_6d, j_out_app, stage="out_pre")
            j_grp = solve(grp_6d, j_out_pre, stage="grp")
            j_lift = solve(app_6d, j_grp, stage="lift")
            j_mid = solve(mid_6d, j_lift, max_joint_deltas=roll_deltas, stage="mid")
            j_end = solve(end_6d, j_mid, max_joint_deltas=roll_deltas, stage="end")
            j_retreat = solve(retreat_6d, j_mid, max_joint_deltas=roll_deltas, stage="retreat")
            joint_set = (j_out_app, j_out_pre, j_grp, j_lift, j_mid, j_end, j_retreat)
        else:
            j_app = solve(app_6d, cur_joints, max_joint_deltas=init_deltas, stage="app")
            j_grp = solve(grp_6d, j_app, stage="grp")
            j_mid = solve(mid_6d, j_app, max_joint_deltas=roll_deltas, stage="mid")
            j_end = solve(end_6d, j_mid, max_joint_deltas=roll_deltas, stage="end")
            j_retreat = solve(retreat_6d, j_mid, max_joint_deltas=roll_deltas, stage="retreat")
            joint_set = (j_app, j_grp, j_mid, j_end, j_retreat)

        j_end_pull = None
        end_pull_6d = None
        j_end_lift = None
        end_lift_6d = None
        if not self._dry_run:
            # 포스틱(entry_axis='x')·빼빼로(entry_axis='y') 공통 ㄷ자 이탈:
            # release_flip에서 그리퍼를 최대(110mm)로 끝까지 연 뒤, 진행방향(-tool_Z = +Y/+Z)으로 45mm 더 빼내고
            # 수직 상승(+Z)해 상품을 전혀 건드리지 않고 복귀한다.
            rx_f, ry_f = radians(fwd_orientation[0]), radians(fwd_orientation[1])
            back_vx = -cos(rx_f) * sin(ry_f)
            back_vy = -sin(rx_f) * sin(ry_f)
            back_vz = -cos(ry_f)
            for pull_d in (45.0, 30.0):
                px_e = end_6d[0] + pull_d * back_vx
                py_e = end_6d[1] + pull_d * back_vy
                pz_e = min(self._guard.bounds["z_max"], end_6d[2] + pull_d * back_vz)
                cand_pull = [px_e, py_e, pz_e, *fwd_orientation]
                if not self._guard.validate_pose(cand_pull[:4]).ok:
                    continue
                cand_jp = robot.solve_continuous_ik(
                    cand_pull, j_end, j6_limits=j6_limits, max_joint_deltas=roll_deltas,
                )
                if cand_jp is not None and self._guard.check_j6_limit(cand_jp[5]):
                    j_end_pull, end_pull_6d = cand_jp, cand_pull
                    break
            lift_ref_6d = end_pull_6d if end_pull_6d is not None else end_6d
            lift_ref_j = j_end_pull if j_end_pull is not None else j_end
            for dz in (140.0, 105.0, 75.0):
                cand_z = min(self._guard.bounds["z_max"], lift_ref_6d[2] + dz)
                cand_6d = [lift_ref_6d[0], lift_ref_6d[1], cand_z, *fwd_orientation]
                cand_j = robot.solve_continuous_ik(
                    cand_6d, lift_ref_j, j6_limits=j6_limits, max_joint_deltas=roll_deltas,
                )
                if cand_j is not None and self._guard.check_j6_limit(cand_j[5]):
                    j_end_lift, end_lift_6d = cand_j, cand_6d
                    break

        if not all(self._guard.check_j6_limit(joints[5]) for joints in joint_set):
            raise TaskFailure("J6_LIMIT_VIOLATION", True)

        if slide_in > 0.0:
            self._check_joint_path_fkin(j_out_app, j_out_pre)
            self._check_joint_path_fkin(j_out_pre, j_grp)
            self._check_joint_path_fkin(j_grp, j_lift)
            self._check_joint_path_fkin(j_lift, j_mid)
        else:
            self._check_joint_path_fkin(j_app, j_grp)
            self._check_joint_path_fkin(j_app, j_mid)
        self._check_joint_path_fkin(j_mid, j_end, fractions=(0.2, 0.4, 0.6, 0.8, 1.0))
        prev_j = j_end
        if j_end_pull is not None:
            self._check_joint_path_fkin(prev_j, j_end_pull)
            prev_j = j_end_pull
        if j_end_lift is not None:
            self._check_joint_path_fkin(prev_j, j_end_lift)
            prev_j = j_end_lift
        if prev_j is not j_end:
            self._check_joint_path_fkin(prev_j, j_mid)
        self._check_joint_path_fkin(j_mid, j_retreat)

        speeds = (
            min(self._velocity, self._slow_velocity),
            min(self._acceleration, self._slow_acceleration),
        )

        def move_joint(joints, sim_pose=None):
            robot.move_joint(joints, *speeds)
            if self._dry_run and sim_pose is not None:
                robot.set_simulated_reference_pose(sim_pose)

        release_open_args = (110.0, open_args[1]) if not self._dry_run else open_args

        if slide_in > 0.0:
            def approach_outside():
                self._raise_for_approach(
                    handle, out_app_pose, lambda pose: self._move_linear_6d(handle, pose, *speeds),
                    raise_at_same_xy=True,
                )
                self._check_interruption(handle)
                self._check_joint_path_fkin(list(robot.get_current_joints()), j_out_app)
                self._check_interruption(handle)
                move_joint(j_out_app, out_app_6d)

            total = 11
            self._step(handle, "open_gripper", 1, total, self._gripper.open_mm, *open_args)
            self._step(handle, approach.stage, 2, total, approach_outside)
            self._step(handle, "descend_outside", 3, total, move_joint, j_out_pre, out_pre_6d)
            self._step(handle, "slide_in_grasp", 4, total, move_joint, j_grp, grp_6d)
            self._step(handle, grip.stage, 5, total, self._gripper.move_mm, *move_args)
            self._verify_grasp(handle, grasp, j_lift, retreat=lambda joints: move_joint(joints, app_6d))
            self._step(handle, lift.stage, 6, total, move_joint, j_lift, app_6d)
            self._step(handle, mid.stage, 7, total, move_joint, j_mid, mid_6d)
            self._step(handle, flip.stage, 8, total, move_joint, j_end, end_6d)
            self._step(handle, release.stage, 9, total, self._gripper.open_mm, *release_open_args)
            self._step(handle, reverse.stage, 10, total, move_joint, j_mid, mid_6d)
            self._step(handle, retreat.stage, 11, total, move_joint, j_retreat, retreat_6d)
            return

        def approach_back():
            self._raise_for_approach(
                handle, approach.pose, lambda pose: self._move_linear_6d(handle, pose, *speeds),
                raise_at_same_xy=True,
            )
            self._check_interruption(handle)
            self._check_joint_path_fkin(list(robot.get_current_joints()), j_app)
            self._check_interruption(handle)
            move_joint(j_app, app_6d)

        escape_steps = []
        if j_end_pull is not None:
            escape_steps.append(("pull_back_flip", j_end_pull, end_pull_6d))
        if j_end_lift is not None:
            escape_steps.append(("lift_clear_flip", j_end_lift, end_lift_6d))
        total = 10 + len(escape_steps)
        self._step(handle, "open_gripper", 1, total, self._gripper.open_mm, *open_args)
        self._step(handle, approach.stage, 2, total, approach_back)
        self._step(handle, descend.stage, 3, total, move_joint, j_grp, grp_6d)
        self._step(handle, grip.stage, 4, total, self._gripper.move_mm, *move_args)
        self._verify_grasp(handle, grasp, j_app, retreat=lambda joints: move_joint(joints, app_6d))
        self._step(handle, lift.stage, 5, total, move_joint, j_app, app_6d)
        self._step(handle, mid.stage, 6, total, move_joint, j_mid, mid_6d)
        self._step(handle, flip.stage, 7, total, move_joint, j_end, end_6d)
        self._step(handle, release.stage, 8, total, self._gripper.open_mm, *release_open_args)
        step_i = 9
        for st_name, st_j, st_6d in escape_steps:
            self._step(handle, st_name, step_i, total, move_joint, st_j, st_6d)
            step_i += 1
        self._step(handle, reverse.stage, step_i, total, move_joint, j_mid, mid_6d)
        self._step(handle, retreat.stage, step_i + 1, total, move_joint, j_retreat, retreat_6d)

    def _execute_camera_orbit_scan(self, handle, target):
        points = plan_camera_orbit_scan(target, self._guard, **self._camera_orbit)
        robot = self._robot
        reference = list(robot.get_current_joints())
        j6_limits = (self._guard.j6_min_deg, self._guard.j6_max_deg)
        # 첫 접근에서만 큰 J6 변화량을 허용합니다. J6 절대 한계와 FK 경로 검사는 그대로 적용합니다.
        init_deltas = (160.0, 120.0, 120.0, 120.0, 140.0, 300.0)
        orbit_deltas = (65.0, 60.0, 65.0, 65.0, 65.0, 90.0)

        def check_path(start, end, clearance_mm, stage):
            def check_clearance(pose):
                x, y, z = pose[:3]
                if z <= 184.0 and hypot(x - target[0], y - target[1]) < clearance_mm:
                    raise ReorientPlanningError("OUT_OF_REACH", "관절 경로가 세워진 병에 너무 가깝습니다.")

            try:
                self._check_joint_path_fkin(
                    start, end, fractions=(0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0),
                    check_clearance=check_clearance,
                )
            except ReorientPlanningError as exc:
                raise ReorientPlanningError(exc.error_code, f"{stage} 경로 검사 실패 ({exc})") from exc

        def solve(pose, reference, limits, stage, clearance_mm=120.0):
            self._check_interruption(handle)
            joints = robot.solve_continuous_ik(
                pose, reference, max_joint_deltas=limits,
                max_j3_abs=134.0, j6_limits=j6_limits,
                max_j2_abs=92.0, preserve_wrist_direction=True,
            )
            if joints is None or abs(joints[1]) > 92.0:
                raise ReorientPlanningError("OUT_OF_REACH", f"{stage}의 연속 관절 해가 없습니다.")
            if not self._dry_run and joints[4] * reference[4] <= 0.0:
                raise ReorientPlanningError("OUT_OF_REACH", f"{stage}에서 손목 방향이 바뀝니다.")
            check_path(reference, joints, clearance_mm, stage)
            return joints

        # 관절 보간 중 TCP가 낮아지므로 낮은 시작점에서는 같은 XY에서 먼저 상승합니다.
        current = robot.get_current_pose_6d()
        lift_z = min(self._guard.bounds["z_max"], max(280.0, points[0].pose[2]))
        lift = None
        if current[2] < lift_z:
            lift_pose = [*current[:2], lift_z, *current[3:]]
            self._checked_pose([*lift_pose[:3], lift_pose[5]])
            # 같은 XY 수직 상승은 병에서 멀어지는 방향이므로, 시작 위치보다 병 쪽으로
            # 10mm 이상 다가가지 않는지만 확인합니다 (예: 직전 작업 후 플립존 바로 위 대기 자세).
            start_dist = hypot(current[0] - target[0], current[1] - target[1])
            lift_clearance = max(0.0, min(120.0, start_dist - 10.0))
            reference = solve(lift_pose, reference, orbit_deltas, "lift_before_orbit",
                              clearance_mm=lift_clearance)
            lift = (reference, lift_pose, lift_clearance)

        moves = []
        for index, point in enumerate(points):
            pose = [*point.pose[:3], *point.orientation_zyz]
            joints = solve(pose, reference, orbit_deltas if index else init_deltas, point.stage)
            moves.append((point.stage, joints, pose))
            reference = joints

        speeds = (min(self._velocity, self._slow_velocity),
                  min(self._acceleration, self._slow_acceleration))
        pause = self._camera_orbit_pause_sec
        if self._dry_run:
            pause = min(pause, self._step_delay)

        def move_checked(stage, joints, pose, clearance_mm=120.0):
            check_path(robot.get_current_joints(), joints, clearance_mm, stage)
            self._check_interruption(handle)
            robot.move_joint(joints, *speeds, simulated_pose=pose)
            robot.verify_cartesian_arrival(pose)

        def move(stage, joints, pose):
            if stage == "approach_orbit" and lift is not None:
                move_checked("lift_before_orbit", *lift)
            move_checked(stage, joints, pose)
            if stage.startswith("orbit_"):
                deadline = monotonic() + pause
                while (remaining := deadline - monotonic()) > 0.0:
                    self._check_interruption(handle)
                    sleep(min(remaining, 0.05))

        for index, (stage, joints, pose) in enumerate(moves, 1):
            self._step(handle, stage, index, len(moves), move, stage, joints, pose)

    @staticmethod
    def _rg2_z_retraction_mm(width_mm: float) -> float:
        """OnRobot RG2 4절 링크(L=75mm)의 벌림 폭에 따른 손가락 끝 수직 단축량(mm)을 계산한다.

        닫힌 상태(0mm) 기준 16점 핸드아이 캘리브레이션 좌표에서,
        폭 w로 벌렸을 때 손끝이 위로 들리는 양만큼 TCP Z를 낮춰 전 구역에서 동일한 깊이를 맞춘다.
        (w=0 -> 0.0mm, w=70 -> 8.7mm, w=80 -> 11.6mm, w=108 -> 23.0mm)
        """
        half = min(max(float(width_mm), 0.0) / 2.0, 55.0)
        return 75.0 - (75.0 * 75.0 - half * half) ** 0.5

    def _inbound_box_margin(self, px: float, py: float, prz_deg: float, open_width_mm: float) -> float:
        """입고상자 4면(특히 +Y 두산 작업대 모서리)과 RG2 외곽 너클/본체 간의 최소 여유 거리(mm)를 계산한다."""
        ib = (getattr(self._guard, "zones", None) or {}).get("inbound_box") or getattr(self, "_inbound_box", None) or {}
        xr = ib.get("x_range", [36.1, 425.7])
        yr = ib.get("y_range", [-631.4, -341.3])
        if len(xr) < 2 or len(yr) < 2:
            return 999.0
        x_lo, x_hi = float(xr[0]), float(xr[1])
        y_lo, y_hi = float(yr[0]), float(yr[1])
        if open_width_mm > 98.0:
            jaw_half = 58.0
        elif open_width_mm > 82.0:
            jaw_half = 50.0
        elif open_width_mm > 72.0:
            jaw_half = 44.0
        else:
            jaw_half = 43.0
        body_half = 18.0
        rad = radians(prz_deg)
        ex = jaw_half * abs(cos(rad)) + body_half * abs(sin(rad))
        ey = jaw_half * abs(sin(rad)) + body_half * abs(cos(rad))
        return min(px - ex - x_lo, x_hi - (px + ex), py - ey - y_lo, y_hi - (py + ey))

    def _profiles(self) -> ZoneProfileRegistry:
        reg = getattr(self, "_motion_profiles", None)
        if reg is None:
            reg = ZoneProfileRegistry()
            self._motion_profiles = reg
        return reg

    @staticmethod
    def _postick_yaw(ox: float, oy: float) -> float:
        return {(True, False): -45.0, (False, True): 135.0,
                (False, False): 45.0, (True, True): -135.0}[ox > 0, oy > 0]

    @classmethod
    def _postick_corners(cls, ox: float, oy: float, yaw_off: float) -> tuple[tuple[float, float, float], ...]:
        return (
            (ox, oy, yaw_off),
            (-ox, -oy, cls._postick_yaw(-ox, -oy)),
            (-ox, oy, cls._postick_yaw(-ox, oy)),
            (ox, -oy, cls._postick_yaw(ox, -oy)),
        )

    @staticmethod
    def _estimate_vertical_j6_deg(x_mm: float, y_mm: float, rz_deg: float) -> float:
        """수직 하향 자세(0, 180, rz)에서 J1 + rz 기반 예상 J6 각도(°)를 [-180, 180)으로 추정한다."""
        if abs(x_mm) < 1e-6 and abs(y_mm) < 1e-6:
            return ((float(rz_deg) + 180.0) % 360.0) - 180.0
        j1_deg = degrees(atan2(float(y_mm), float(x_mm)))
        return ((j1_deg + float(rz_deg) + 180.0) % 360.0) - 180.0

    def _is_vertical_j6_safe(self, x_mm: float, y_mm: float, rz_deg: float, margin_deg: float = 2.0) -> bool:
        est = self._estimate_vertical_j6_deg(x_mm, y_mm, rz_deg)
        return (self._guard.j6_min_deg + margin_deg) <= est <= (self._guard.j6_max_deg - margin_deg)

    def _adjust_postick_rz_for_j6(self, x_mm: float, y_mm: float, rz_deg: float, safe_margin_deg: float = 6.0) -> float:
        """포스틱 코너 파지 각도가 J1+rz 기준 J6 한계(±170° 부근)를 침범하면 최대 ±15° 내에서 안쪽으로 미세 조정한다."""
        est = self._estimate_vertical_j6_deg(x_mm, y_mm, rz_deg)
        lo_trig = self._guard.j6_min_deg + 2.0
        hi_trig = self._guard.j6_max_deg - 2.0
        if lo_trig <= est <= hi_trig:
            return rz_deg
        if est > hi_trig:
            # +J6 상한 초과 -> 목표 J6를 (j6_max - safe_margin_deg)로 내리기 위해 음의 delta를 적용
            delta = (self._guard.j6_max_deg - safe_margin_deg) - est
        else:
            delta = (self._guard.j6_min_deg + safe_margin_deg) - est
        if abs(delta) > 15.0:
            return rz_deg
        return ((float(rz_deg) + delta + 180.0) % 360.0) - 180.0

    @staticmethod
    def _offset_xy_rz(bx: float, by: float, yaw_deg: float, u_ox: float, u_oy: float, u_yaw: float):
        if u_ox == 0.0 and u_oy == 0.0 and u_yaw == 0.0:
            return bx, by, yaw_deg
        rz_rad = radians(yaw_deg)
        return (
            bx + u_ox * cos(rz_rad) + u_oy * sin(rz_rad),
            by - u_ox * sin(rz_rad) + u_oy * cos(rz_rad),
            (yaw_deg + u_yaw + 180.0) % 360.0 - 180.0,
        )

    def _resolve_pick_plan(
        self,
        goal: dict,
        grasp,
        raw_target: list[float],
        source_z: float,
        *,
        is_live_flip_scan: bool,
        from_3d_scan: bool,
        from_tilted_scan: bool,
        has_measured_gp: bool,
        measured_gp,
        rg2_retract: float,
    ) -> PickPlan:
        """구역(Zone)과 상품에 따라 독립적으로 Pick 좌표·깊이·자세 계획을 결정한다."""
        profiles = self._profiles()
        pick_zone = classify_pick_zone(
            raw_target, is_live_flip_scan=is_live_flip_scan, flip_zone=self._flip_zone,
        )
        is_drink = grasp.category in ("drink", "drink_lying", "drink_standing")
        lying_inbound_drink = is_drink and raw_target[1] < -335.0 and source_z < 35.0
        flip_lying_drink_pick = is_live_flip_scan and grasp.category == "drink_lying"
        flip_drink_open_width = 95.0
        tier2_lying_drink = (
            not self._dry_run and self._apply_depth and is_drink
            and raw_target[0] >= 500.0 and -220.0 <= raw_target[1] <= 90.0 and source_z >= 115.0
        )
        tier2_raw_x = float(raw_target[0])
        tier2_pull_pick = tier2_lying_drink and tier2_raw_x > 615.0
        tier2_pull_dx = max(35.0, min(60.0, tier2_raw_x - 605.0)) if tier2_pull_pick else 0.0
        # 세워진 토마토주스 파지·눕히기(lay_down) 실기 비활성화 토글 (코드 보존, 필요 시 True로 복원)
        enable_standing_drink_live = bool(getattr(self, "_enable_standing_drink_live", False))
        standing_drink_pick = (
            (self._dry_run or enable_standing_drink_live)
            and is_drink
            and not tier2_lying_drink
            and not lying_inbound_drink
            and (
                (raw_target[1] < -335.0 and source_z >= 35.0)
                or (
                    grasp.category == "drink_standing"
                    and source_z >= 15.0 and raw_target[1] >= -335.0
                )
                or (
                    grasp.category == "drink"
                    and source_z >= 15.0 and raw_target[1] >= -335.0
                    and not (not self._dry_run and raw_target[0] >= 500.0 and -220.0 <= raw_target[1] <= 90.0 and source_z >= 115.0)
                )
            )
        )
        directed_package = grasp.category in ("postick", "pepero_almond")
        direct_3d_postick = (
            from_3d_scan
            and goal["action_type"] == "move_to_buffer"
            and grasp.category == "postick"
            and raw_target[1] < -335.0
        )
        if lying_inbound_drink or flip_lying_drink_pick:
            prod_key = "drink_lying"
        elif standing_drink_pick:
            prod_key = "drink_standing"
        elif tier2_lying_drink or (is_drink and pick_zone == ZONE_DISPLAY_2):
            prod_key = "drink"
        else:
            prod_key = grasp.category
        zone_cfg = profiles.get(pick_zone, prod_key)
        pick_z_delta = profiles.pick_z_delta(pick_zone, prod_key)

        if direct_3d_postick:
            ox, oy, yaw_off = 0.0, 0.0, 0.0
        else:
            ox, oy, yaw_off = grasp.pick_offset_x_mm, grasp.pick_offset_y_mm, grasp.pick_yaw_offset_deg
        bx, by, bz, brz = raw_target[0], raw_target[1], source_z, raw_target[3]
        chosen_postick_corner = None
        corner_flipped = False

        if self._apply_depth and by < -335.0 and (
            from_tilted_scan or from_3d_scan or grasp.category == "pepero_almond" or direct_3d_postick or not self._dry_run
        ):
            if not standing_drink_pick and not direct_3d_postick:
                if from_3d_scan and grasp.category == "pepero_almond":
                    bz -= 20.0
                elif grasp.category == "postick":
                    corner_drop = float(zone_cfg.get("corner_drop_mm", 25.0))
                    bz -= (rg2_retract + corner_drop)
                else:
                    bz -= rg2_retract
                    layer1_min = float(zone_cfg.get("layer1_min_bz_mm", -116.5))
                    if not self._dry_run and grasp.category == "pepero_almond" and source_z <= -80.0:
                        bz = min(bz, layer1_min)
            if directed_package or lying_inbound_drink or flip_lying_drink_pick:
                brz = 180.0 if abs(abs(brz) - 180.0) < 1e-6 else (-brz)
            else:
                brz = -90.0 if abs(brz - 90.0) < 1e-6 else (-brz)
        elif self._apply_depth and is_live_flip_scan:
            if grasp.category == "postick":
                bz = float(zone_cfg.get("live_pick_base_z_mm", 1.0)) + grasp.grasp_depth_offset_mm
            elif grasp.category == "pepero_almond":
                bz = float(zone_cfg.get("live_pick_base_z_mm", -14.0)) + grasp.grasp_depth_offset_mm
            elif flip_lying_drink_pick:
                bz -= self._rg2_z_retraction_mm(flip_drink_open_width)
            else:
                bz -= rg2_retract
            if directed_package or lying_inbound_drink or flip_lying_drink_pick:
                brz = 180.0 if abs(abs(brz) - 180.0) < 1e-6 else (-brz)
            else:
                brz = -90.0 if abs(brz - 90.0) < 1e-6 else (-brz)
        elif tier2_lying_drink:
            t2_fixed = float(zone_cfg.get("pick_fixed_z_mm", 111.0)) + pick_z_delta
            bz = t2_fixed + float(zone_cfg.get("depth_offset_mm", 45.0))
            brz = 180.0 if abs(abs(brz) - 180.0) < 1e-6 else (-brz)
        elif self._apply_depth and grasp.category == "pepero_almond" and by > 100.0 and source_z >= 120.0:
            if not self._dry_run:
                bz = float(zone_cfg.get("live_pick_base_z_mm", 174.0)) + grasp.grasp_depth_offset_mm
            else:
                bz = max(float(zone_cfg.get("dry_pick_min_z_mm", 168.3)), source_z - rg2_retract - grasp.grasp_depth_offset_mm) + grasp.grasp_depth_offset_mm
            brz = 180.0 if abs(abs(brz) - 180.0) < 1e-6 else (-brz)
        elif self._apply_depth and grasp.category == "postick" and by >= -335.0 and source_z < 100.0:
            corner_xy = zone_cfg.get("live_pick_corner_xy" if not self._dry_run else "dry_pick_corner_xy")
            if isinstance(corner_xy, list) and len(corner_xy) >= 2:
                ox, oy = float(corner_xy[0]), float(corner_xy[1])
            else:
                ox, oy = (56.0, -98.0) if not self._dry_run else (55.0, -85.0)
            base_z = float(zone_cfg.get("live_pick_base_z_mm", 1.0) if not self._dry_run else zone_cfg.get("dry_pick_base_z_mm", 15.0))
            bz = base_z + grasp.grasp_depth_offset_mm
            if not self._dry_run:
                brz = 180.0 if abs(abs(brz) - 180.0) < 1e-6 else (-brz)

        measured_corner_z_val: float | None = None
        if grasp.category == "postick" and has_measured_gp and not direct_3d_postick:
            rz_rad_m = radians(brz)
            dx_m = float(measured_gp[0]) - bx
            dy_m = float(measured_gp[1]) - by
            m_ox = dx_m * cos(rz_rad_m) - dy_m * sin(rz_rad_m)
            m_oy = dx_m * sin(rz_rad_m) + dy_m * cos(rz_rad_m)
            if 25.0 <= abs(m_ox) <= 95.0 and 45.0 <= abs(m_oy) <= 128.0:
                folded_corner = float(measured_gp[3]) >= 1.5
                ox, oy = m_ox, m_oy
                yaw_off = self._postick_yaw(ox, oy)
                chosen_postick_corner = (ox, oy, yaw_off)
                if not self._dry_run:
                    measured_corner_z_val = float(measured_gp[2])
                self.get_logger().info(
                    f"[PICK_PC] cat=postick folded={folded_corner} "
                    f"measured={[round(float(v), 1) for v in measured_gp[:3]]} "
                    f"-> adaptive_off=({ox:+.1f},{oy:+.1f},yaw={yaw_off:+.0f},z={measured_gp[2]:.1f})"
                )

        px, py, prz = self._offset_xy_rz(bx, by, brz, ox, oy, yaw_off)
        inbound_postick = by < -335.0 and grasp.category == "postick" and not direct_3d_postick
        if inbound_postick:
            c1_margin = self._inbound_box_margin(px, py, prz, grasp.open_width_mm)
            margin_limit = 2.0 if chosen_postick_corner is not None else 5.0
            reach_limit = 610.0 if chosen_postick_corner is not None else 550.0
            if c1_margin < margin_limit or hypot(px, py) > reach_limit:
                c2_px, c2_py, c2_prz = self._offset_xy_rz(bx, by, brz, -ox, -oy, self._postick_yaw(-ox, -oy))
                c2_margin = self._inbound_box_margin(c2_px, c2_py, c2_prz, grasp.open_width_mm)
                if (
                    self._dry_run and chosen_postick_corner is None and hypot(px, py) > 550.0
                    and c2_margin >= 5.0 and hypot(c2_px, c2_py) < hypot(px, py)
                ):
                    px, py, prz = c2_px, c2_py, c2_prz
                    corner_flipped = True
                else:
                    corner_specs = self._postick_corners(ox, oy, yaw_off)
                    best_cand = None
                    for idx_c, (c_ox, c_oy, c_yaw) in enumerate(corner_specs):
                        cx_p, cy_p, crz_p = self._offset_xy_rz(bx, by, brz, c_ox, c_oy, c_yaw)
                        cm = self._inbound_box_margin(cx_p, cy_p, crz_p, grasp.open_width_mm)
                        rad_p = hypot(cx_p, cy_p)
                        safe_tier = 2 if cm >= 3.0 else (1 if cm >= 0.0 else 0)
                        reach_tier = 2 if rad_p <= 565.0 else (1 if rad_p <= 615.0 else 0)
                        score = (safe_tier, reach_tier, -round(rad_p, 1), round(cm, 1), -idx_c)
                        if best_cand is None or score > best_cand[0]:
                            best_cand = (score, cx_p, cy_p, crz_p, (c_ox, c_oy, c_yaw), cm)
                    orig_r = hypot(px, py)
                    if best_cand is not None and best_cand[4] != (ox, oy, yaw_off) and (
                        best_cand[5] > c1_margin + 1.0
                        or (orig_r > 550.0 and best_cand[5] >= 0.0 and hypot(best_cand[1], best_cand[2]) < orig_r - 10.0)
                    ):
                        _, px, py, prz, chosen_postick_corner, best_m = best_cand
                        measured_corner_z_val = None
                        self.get_logger().info(
                            f"[PICK_CORNER_AVOID] cat=postick default=({c1_margin:+.1f}mm,r={orig_r:.0f}) -> "
                            f"chosen_off=({chosen_postick_corner[0]:+.1f},{chosen_postick_corner[1]:+.1f},"
                            f"yaw={chosen_postick_corner[2]:+.0f}°) src=({px:.1f},{py:.1f},r={hypot(px, py):.0f}) margin={best_m:+.1f}mm"
                        )
        flip_near_shelf = is_live_flip_scan and px >= 340.0 and py >= 95.0
        table_unsafe = (
            not self._dry_run and by >= -335.0 and source_z < 100.0
            and (not 225.0 <= hypot(px, py) <= 565.0
                 or px >= 490.0 or py <= -298.0
                 or py >= (95.0 if is_live_flip_scan else 60.0))
        )
        if (
            not inbound_postick
            and grasp.category == "postick"
            and (table_unsafe or (by < -335.0 and hypot(px, py) > 550.0))
        ):
            table_corner_specs = self._postick_corners(ox, oy, yaw_off)
            best_tbl = None
            for idx_t, (t_ox, t_oy, t_yaw) in enumerate(table_corner_specs):
                tx_c, ty_c, trz_c = self._offset_xy_rz(bx, by, brz, t_ox, t_oy, t_yaw)
                rad_t = hypot(tx_c, ty_c)
                reach_ok = 225.0 <= rad_t <= 565.0
                shelf_ok = tx_c < 490.0 and (-298.0 < ty_c < 95.0 if is_live_flip_scan else -298.0 <= ty_c < 60.0)
                score_t = (
                    1 if (reach_ok and shelf_ok) else 0,
                    1 if reach_ok else 0,
                    1 if shelf_ok else 0,
                    -abs(rad_t - 340.0),
                    -idx_t,
                )
                if best_tbl is None or score_t > best_tbl[0]:
                    best_tbl = (score_t, tx_c, ty_c, trz_c, (t_ox, t_oy, t_yaw), idx_t)
            if best_tbl is not None and best_tbl[5] != 0:
                _, px, py, prz, chosen_postick_corner, c_idx = best_tbl
                measured_corner_z_val = None
                self.get_logger().info(
                    f"[TABLE_CORNER_AVOID] cat=postick chosen_idx={c_idx} "
                    f"src=({px:.1f},{py:.1f},r={hypot(px, py):.0f}) prz={prz:.1f}°"
                )
        raw_dest_g = goal.get("dest_pose") or ()
        if (
            not self._dry_run
            and grasp.category == "postick"
            and len(raw_dest_g) >= 4
            and float(raw_dest_g[0]) >= 350.0
            and -260.0 <= float(raw_dest_g[1]) <= 90.0
            and float(raw_dest_g[2]) <= 30.0
        ):
            cur_ox, cur_oy, cur_yaw = chosen_postick_corner if chosen_postick_corner is not None else (ox, oy, yaw_off)
            d_px0, d_py0, d_rz0 = self._offset_xy_rz(
                float(raw_dest_g[0]), float(raw_dest_g[1]), float(raw_dest_g[3]),
                cur_ox, cur_oy, cur_yaw,
            )
            cur_j6_safe = self._is_vertical_j6_safe(px, py, prz) and self._is_vertical_j6_safe(d_px0, d_py0, d_rz0)
            if d_px0 >= 490.0 or d_py0 >= 65.0 or d_py0 <= -298.0 or not cur_j6_safe:
                best_up = None
                for idx_u, (u_ox, u_oy, u_yaw) in enumerate(self._postick_corners(ox, oy, yaw_off)):
                    cdx, cdy, cdrz = self._offset_xy_rz(
                        float(raw_dest_g[0]), float(raw_dest_g[1]), float(raw_dest_g[3]),
                        u_ox, u_oy, u_yaw,
                    )
                    if not (cdx < 490.0 and -298.0 < cdy < 65.0):
                        continue
                    sx_u, sy_u, srz_u = self._offset_xy_rz(bx, by, brz, u_ox, u_oy, u_yaw)
                    rad_u = hypot(sx_u, sy_u)
                    j6_ok_u = 1 if (self._is_vertical_j6_safe(sx_u, sy_u, srz_u) and self._is_vertical_j6_safe(cdx, cdy, cdrz)) else 0
                    if inbound_postick:
                        m_u = self._inbound_box_margin(sx_u, sy_u, srz_u, grasp.open_width_mm)
                        src_ok = m_u >= 3.0 and 210.0 <= rad_u <= 610.0
                        score_u = (j6_ok_u, round(m_u, 1), -round(rad_u, 1), -idx_u)
                    else:
                        y_hi_u = 95.0 if is_live_flip_scan else 60.0
                        src_ok = 205.0 <= rad_u <= 565.0 and sx_u < 490.0 and -298.0 < sy_u < y_hi_u
                        score_u = (j6_ok_u, -abs(rad_u - 340.0), -idx_u)
                    if src_ok and (best_up is None or score_u > best_up[0]):
                        best_up = (score_u, sx_u, sy_u, srz_u, (u_ox, u_oy, u_yaw), cdx, cdy)
                if best_up is not None and best_up[4] != (cur_ox, cur_oy, cur_yaw):
                    _, px, py, prz, chosen_postick_corner, cdx, cdy = best_up
                    measured_corner_z_val = None
                    self.get_logger().info(
                        f"[PICK_TIER1_UPRIGHT] cat=postick 정방향 보존 코너 전환 "
                        f"off=({chosen_postick_corner[0]:+.1f},{chosen_postick_corner[1]:+.1f}) "
                        f"src=({px:.1f},{py:.1f}) -> dest=({cdx:.1f},{cdy:.1f})"
                    )
        if not self._dry_run and grasp.category == "postick" and not self._is_vertical_j6_safe(px, py, prz):
            adj_prz = self._adjust_postick_rz_for_j6(px, py, prz)
            if abs(adj_prz - prz) > 1e-3:
                self.get_logger().info(
                    f"[PICK_J6_ADJUST] cat=postick src=({px:.1f},{py:.1f}) prz={prz:.2f}° -> {adj_prz:.2f}° "
                    f"(est_j6={self._estimate_vertical_j6_deg(px, py, prz):.1f}° -> {self._estimate_vertical_j6_deg(px, py, adj_prz):.1f}°)"
                )
                prz = adj_prz
        elif (
            not inbound_postick
            and grasp.category != "postick"
            and (grasp.pick_offset_x_mm != 0.0 or grasp.pick_offset_y_mm != 0.0)
            and ((by < -335.0 and hypot(px, py) > 550.0) or flip_near_shelf)
        ):
            alt_brz = brz - 180.0 if brz >= 0.0 else brz + 180.0
            alt_px, alt_py, alt_prz = self._offset_xy_rz(bx, by, alt_brz, ox, oy, yaw_off)
            if hypot(alt_px, alt_py) >= 225.0 and (
                (flip_near_shelf and alt_py < py - 20.0)
                or (not flip_near_shelf and hypot(alt_px, alt_py) < hypot(px, py))
            ):
                px, py, prz = alt_px, alt_py, alt_prz

        if not self._dry_run and self._apply_depth and tier2_lying_drink:
            if tier2_pull_pick:
                # 2단 외곽 누운 토마토주스는 뚜껑을 앞으로 당긴(tier2_pull_dx) 뒤 둥근 목을 피해 직육면체 아랫부분(+X)을 파지한다.
                p_min = float(zone_cfg.get("pull_min_x_mm", 575.0))
                p_max = float(zone_cfg.get("pull_max_x_mm", 640.0))
                p_off = float(zone_cfg.get("pull_offset_mm", 20.0))
                px = max(p_min, min(p_max, px - tier2_pull_dx + p_off))
            elif hypot(px, py) > 648.0:
                max_x = sqrt(max(0.0, 648.0 ** 2 - py ** 2))
                px = max(px - 25.0, min(px, max_x))

        pz = raw_target[2]
        if self._apply_depth:
            inbound_extra_depth = float(zone_cfg.get("extra_depth_mm", 7.0)) if by < -335.0 else 0.0
            if standing_drink_pick and by < -335.0:
                min_pick_z = float(zone_cfg.get("min_pick_z_mm", 55.0)) + pick_z_delta
                cap_clr = float(zone_cfg.get("cap_clearance_mm", 5.0))
                pz = max(self._guard.z_min_at(px, py), min_pick_z, bz - cap_clr - inbound_extra_depth + pick_z_delta)
            else:
                if lying_inbound_drink or flip_lying_drink_pick or tier2_lying_drink:
                    depth_off = float(zone_cfg.get("depth_offset_mm", 45.0))
                elif grasp.category == "drink_lying":
                    depth_off = 10.0
                elif direct_3d_postick:
                    depth_off = float(zone_cfg.get("direct_3d_depth_offset_mm", 5.0))
                elif (
                    not self._dry_run
                    and by < -335.0
                    and grasp.category in ("pepero_almond", "product_back")
                    and source_z > -75.0
                ):
                    depth_off = float(zone_cfg.get("stacked_depth_offset_mm", 16.5))
                else:
                    depth_off = grasp.grasp_depth_offset_mm
                live_floor = -999.0
                if not self._dry_run:
                    if tier2_lying_drink:
                        live_floor = float(zone_cfg.get("live_floor_z_mm", 111.0)) + pick_z_delta
                    elif flip_lying_drink_pick:
                        live_floor = float(zone_cfg.get("live_floor_z_mm", 4.0)) + pick_z_delta
                    elif lying_inbound_drink:
                        live_floor = float(zone_cfg.get("live_floor_z_mm", -106.0)) + pick_z_delta
                    elif by < -335.0 and grasp.category == "postick":
                        live_floor = float(zone_cfg.get("live_floor_z_mm", -111.0)) + pick_z_delta
                    elif by < -335.0 and grasp.category == "pepero_almond":
                        live_floor = float(zone_cfg.get("live_floor_z_mm", -131.5)) + pick_z_delta
                    elif by >= -335.0 and source_z < 100.0 and grasp.category == "pepero_almond":
                        live_floor = float(zone_cfg.get("live_floor_z_mm", -14.0)) + pick_z_delta
                    elif by >= -335.0 and grasp.category == "postick":
                        live_floor = float(zone_cfg.get("live_floor_z_mm", 1.0)) + pick_z_delta
                        if measured_corner_z_val is None:
                            bz = float(zone_cfg.get("live_pick_base_z_mm", 1.0))
                            depth_off = 0.0
                    elif by >= -335.0 and source_z < 100.0:
                        live_floor = float(zone_cfg.get("live_floor_z_mm", 3.0)) + pick_z_delta
                elif lying_inbound_drink or direct_3d_postick:
                    live_floor = float(zone_cfg.get("dry_floor_z_mm" if lying_inbound_drink else "direct_3d_dry_floor_mm", -103.0)) + pick_z_delta
                postick_bite_z = float(zone_cfg.get("bite_z_mm", 16.0 if by < -335.0 else 4.0))
                z_bias_apply = 0.0 if (tier2_lying_drink and not self._dry_run) else pick_z_delta
                target_pz = (
                    measured_corner_z_val - postick_bite_z
                    if (grasp.category == "postick" and measured_corner_z_val is not None)
                    else (bz - depth_off)
                )
                pz = max(
                    self._guard.z_min_at(px, py),
                    live_floor,
                    target_pz - inbound_extra_depth + z_bias_apply,
                )

        return PickPlan(
            zone=pick_zone,
            pose_4d=self._checked_pose([px, py, pz, prz]),
            raw_source_z=source_z,
            lying_inbound_drink=lying_inbound_drink,
            standing_drink_pick=standing_drink_pick,
            flip_lying_drink_pick=flip_lying_drink_pick,
            tier2_lying_drink=tier2_lying_drink,
            tier2_pull_pick=tier2_pull_pick,
            tier2_pull_dx=tier2_pull_dx,
            tier2_raw_x=tier2_raw_x,
            directed_package=directed_package,
            direct_3d_postick=direct_3d_postick,
            chosen_postick_corner=chosen_postick_corner,
            corner_flipped=corner_flipped,
        )

    def _resolve_place_plan(
        self,
        goal: dict,
        grasp,
        pick_plan: PickPlan,
        *,
        is_live_flip_scan: bool,
    ) -> PlacePlan:
        """목적지 구역(Zone)과 상품에 따라 독립적으로 Place 좌표·높이·전략을 결정한다."""
        profiles = self._profiles()
        dest_pose = self._checked_pose(goal["dest_pose"])
        place_zone = classify_place_zone(dest_pose, flip_zone=self._flip_zone)
        is_drink = grasp.category in ("drink", "drink_lying", "drink_standing")
        is_disposal_drop = place_zone == ZONE_DISPOSAL
        is_checkout_drop = place_zone == ZONE_CHECKOUT
        is_container_drop = is_disposal_drop or is_checkout_drop

        if is_container_drop and (grasp.pick_offset_x_mm != 0.0 or grasp.pick_offset_y_mm != 0.0):
            destination = self._checked_pose([
                dest_pose[0], dest_pose[1], dest_pose[2],
                (dest_pose[3] + grasp.pick_yaw_offset_deg + 180.0) % 360.0 - 180.0,
            ])
        else:
            if pick_plan.corner_flipped:
                dest_pose[3] = dest_pose[3] - 180.0 if dest_pose[3] >= 0.0 else dest_pose[3] + 180.0
            if pick_plan.direct_3d_postick:
                ox, oy, yaw_off = 0.0, 0.0, 0.0
            elif pick_plan.chosen_postick_corner is not None:
                ox, oy, yaw_off = pick_plan.chosen_postick_corner
            else:
                ox, oy, yaw_off = grasp.pick_offset_x_mm, grasp.pick_offset_y_mm, grasp.pick_yaw_offset_deg
            dx, dy, drz = self._offset_xy_rz(dest_pose[0], dest_pose[1], dest_pose[3], ox, oy, yaw_off)
            destination = self._checked_pose([dx, dy, dest_pose[2], drz])
            if (
                grasp.category == "postick"
                and dest_pose[0] >= 350.0
                and -260.0 <= dest_pose[1] <= 90.0
                and dest_pose[2] <= 30.0
                and (destination[0] >= 490.0 or destination[1] >= 65.0 or destination[1] <= -298.0)
            ):
                alt_dest_pose = [
                    dest_pose[0], dest_pose[1], dest_pose[2],
                    dest_pose[3] - 180.0 if dest_pose[3] >= 0.0 else dest_pose[3] + 180.0,
                ]
                adx, ady, adrz = self._offset_xy_rz(alt_dest_pose[0], alt_dest_pose[1], alt_dest_pose[3], ox, oy, yaw_off)
                alt_destination = self._checked_pose([adx, ady, alt_dest_pose[2], adrz])
                if alt_destination[0] < 490.0 and -298.0 < alt_destination[1] < 65.0:
                    dest_pose = alt_dest_pose
                    destination = alt_destination

        dest_base_z = destination[2]
        lay_down = pick_plan.standing_drink_pick and self._flip_zone is not None and hypot(
            destination[0] - self._flip_zone[0], destination[1] - self._flip_zone[1],
        ) <= 55.0
        flip_lying_drink_place = (
            grasp.category == "drink_lying"
            and not pick_plan.standing_drink_pick
            and not is_container_drop
            and dest_base_z <= 25.0
            and self._flip_zone is not None
            and hypot(dest_pose[0] - self._flip_zone[0], dest_pose[1] - self._flip_zone[1]) <= 55.0
        )
        same_plane_flip_postick = (
            not self._dry_run
            and grasp.category == "postick"
            and is_live_flip_scan
            and not is_container_drop
            and dest_base_z <= 25.0
            and self._flip_zone is not None
            and -130.0 <= (dest_pose[0] - float(self._flip_zone[0])) <= 140.0
            and -165.0 <= (dest_pose[1] - float(self._flip_zone[1])) <= 140.0
        )
        tier2_drink_place = (
            is_drink
            and not pick_plan.standing_drink_pick
            and not is_container_drop
            and dest_pose[0] >= 500.0
            and -220.0 <= dest_pose[1] <= 90.0
            and dest_base_z >= 50.0
        )
        flip_low_box_place = (
            not self._dry_run
            and grasp.category in ("pepero_almond", "product_back", "paper_box")
            and not is_container_drop
            and dest_base_z <= 25.0
            and self._flip_zone is not None
            and -130.0 <= (dest_pose[0] - float(self._flip_zone[0])) <= 140.0
            and -165.0 <= (dest_pose[1] - float(self._flip_zone[1])) <= 140.0
        )

        if is_disposal_drop and pick_plan.tier2_lying_drink:
            prod_key = "drink_tier2"
        elif lay_down or (pick_plan.standing_drink_pick and place_zone == ZONE_FLIP):
            prod_key = "drink_standing"
        elif is_drink and place_zone == ZONE_DISPLAY_2:
            prod_key = "drink"
        elif is_drink:
            prod_key = "drink_lying"
        else:
            prod_key = grasp.category
        zone_cfg = profiles.get(place_zone, prod_key)
        place_z_delta = profiles.place_z_delta(place_zone, prod_key)

        effective_place_offset = grasp.place_z_offset_mm
        if flip_lying_drink_place or (not self._dry_run and tier2_drink_place):
            # 작업대 바닥(-1mm) 위 5mm, 2단 선반 바닥(105mm) 위 112mm에서 안착시키되,
            # M0609 외곽 특이점(r≈657mm)에서 movel 하강 시 +X로 훅 쏠리는 현상을 막기 위해 X<=630mm에서 안전 안착 후 align_drink로 밀어넣는다.
            default_pz = float(zone_cfg.get("place_z_mm", 5.0 if flip_lying_drink_place else 112.0))
            place_z = default_pz + place_z_delta
            max_px = zone_cfg.get("place_max_x_mm")
            if flip_lying_drink_place or max_px is None:
                place_x = destination[0]
            else:
                max_rx = sqrt(max(0.0, 632.0 ** 2 - destination[1] ** 2))
                place_x = min(destination[0], float(max_px), max_rx)
            destination = self._checked_pose([place_x, destination[1], place_z, destination[3]])
            dest_base_z = place_z
            effective_place_offset = 0.0
        elif lay_down or (pick_plan.standing_drink_pick and effective_place_offset == 0.0):
            effective_place_offset = float(zone_cfg.get("lay_down_place_offset_mm", 160.0)) + place_z_delta
        elif pick_plan.lying_inbound_drink and dest_base_z >= 50.0:
            effective_place_offset = place_z_delta
        elif is_checkout_drop and is_drink and not pick_plan.standing_drink_pick:
            effective_place_offset = place_z_delta
            if not self._dry_run:
                deep_z = max(
                    self._guard.z_min_at(destination[0], destination[1]) + 15.0,
                    float(zone_cfg.get("deep_place_z_mm", -90.0)) + place_z_delta,
                )
                destination = self._checked_pose([destination[0], destination[1], deep_z, destination[3]])
        elif pick_plan.tier2_lying_drink and is_disposal_drop:
            effective_place_offset = float(zone_cfg.get("drop_offset_mm", 75.0)) + place_z_delta
        elif is_drink and not pick_plan.standing_drink_pick and effective_place_offset == 0.0:
            effective_place_offset = 35.0 + place_z_delta
        elif same_plane_flip_postick:
            effective_place_offset = float(zone_cfg.get("same_plane_place_offset_mm", 5.0)) + place_z_delta
        elif flip_low_box_place:
            effective_place_offset = 0.0
            low_flip_z = max(
                self._guard.z_min_at(destination[0], destination[1]) + 8.0,
                float(zone_cfg.get("low_box_place_min_z_mm", 2.0)) + place_z_delta,
            )
            destination = self._checked_pose([destination[0], destination[1], low_flip_z, destination[3]])
        elif (
            grasp.category == "postick"
            and not is_disposal_drop
            and dest_base_z <= 25.0
            and destination[1] >= -300.0
        ):
            if destination[0] >= 350.0:
                cap_off = float(zone_cfg.get("live_place_max_offset_mm" if not self._dry_run else "dry_place_max_offset_mm", 55.0 if not self._dry_run else 80.0))
                effective_place_offset = min(effective_place_offset, cap_off) + place_z_delta
            else:
                cap_off = float(zone_cfg.get("live_place_max_offset_mm" if not self._dry_run else "dry_place_max_offset_mm", 60.0 if not self._dry_run else 55.0))
                effective_place_offset = min(effective_place_offset, cap_off) + place_z_delta
        else:
            effective_place_offset = effective_place_offset + place_z_delta

        if effective_place_offset != 0.0:
            place_z = dest_base_z + effective_place_offset
            if place_z > self._guard.bounds["z_max"]:
                raise ReorientPlanningError("OUT_OF_REACH", "투하 높이가 작업 범위를 벗어났습니다.")
            destination = self._checked_pose([
                destination[0], destination[1], place_z, destination[3],
            ])

        return PlacePlan(
            zone=place_zone,
            pose_4d=destination,
            dest_base_z=dest_base_z,
            is_disposal_drop=is_disposal_drop,
            is_checkout_drop=is_checkout_drop,
            is_container_drop=is_container_drop,
            lay_down=lay_down,
            flip_lying_drink_place=flip_lying_drink_place,
            same_plane_flip_postick=same_plane_flip_postick,
            flip_low_box_place=flip_low_box_place,
            tier2_drink_place=tier2_drink_place,
            soft_flip_place=flip_low_box_place or (flip_lying_drink_place and not self._dry_run),
            slow_drink_place=((pick_plan.lying_inbound_drink or pick_plan.flip_lying_drink_pick) and dest_base_z >= 50.0) or (
                is_checkout_drop and is_drink and not pick_plan.standing_drink_pick
            ),
            extra_meta={"dest_pose_raw": dest_pose},
        )

    def _resolve_transit_z(
        self,
        grasp,
        pick_plan: PickPlan,
        place_plan: PlacePlan,
        *,
        goal: dict,
        from_3d_scan: bool,
        source_z: float,
    ) -> float:
        """Pick/Place 계획으로 이송 안전 높이(transit_z)를 독립 계산한다."""
        target = pick_plan.pose_4d
        destination = place_plan.pose_4d
        dest_base_z = place_plan.dest_base_z
        dest_pose = place_plan.extra_meta["dest_pose_raw"]
        effective_source_z = (
            target[2]
            if (grasp.category == "pepero_almond" and target[1] > 100.0 and source_z >= 120.0)
            else source_z
        )
        transit_z = self._guard.safe_transit_z(max(effective_source_z, dest_base_z))
        if pick_plan.standing_drink_pick:
            transit_z = min(self._guard.bounds["z_max"], max(transit_z, 240.0))
        elif pick_plan.tier2_lying_drink:
            transit_z = min(transit_z, max(target[2] + 94.0, dest_base_z + 45.0))
        elif (pick_plan.lying_inbound_drink or pick_plan.flip_lying_drink_pick) and dest_base_z >= 50.0:
            transit_z = min(transit_z, min(dest_base_z + 45.0, 185.0))
        elif grasp.category == "pepero_almond" and max(effective_source_z, dest_base_z) >= 120.0:
            max_r_pepero = max(hypot(target[0], target[1]), hypot(destination[0], destination[1]))
            cap_offset = 30.0 if max_r_pepero >= 635.0 else 45.0
            transit_z = min(transit_z, max(effective_source_z, dest_base_z) + cap_offset)
        if grasp.pick_transit_z_mm is not None:
            if place_plan.same_plane_flip_postick:
                eff_transit = 160.0
            elif (
                from_3d_scan
                and grasp.category == "postick"
                and goal["action_type"] == "move_to_buffer"
                and target[1] < -335.0
            ):
                eff_transit = 155.0
            elif (
                not self._dry_run
                and grasp.category == "postick"
                and not place_plan.is_container_drop
                and target[2] <= 55.0
                and dest_base_z <= 30.0
            ):
                eff_transit = 255.0 if (dest_pose[0] >= 350.0 and hypot(target[0], target[1]) <= 585.0) else 205.0
            elif grasp.category == "postick" and (target[1] < -335.0 or place_plan.is_container_drop):
                eff_transit = min(grasp.pick_transit_z_mm, 260.0)
            else:
                eff_transit = grasp.pick_transit_z_mm
            transit_z = min(self._guard.bounds["z_max"], max(transit_z, eff_transit))
        if destination[2] > transit_z:
            if grasp.pick_transit_z_mm is not None:
                raise ReorientPlanningError("OUT_OF_REACH", "투하 높이가 상품 이동 높이를 초과합니다.")
            transit_z = self._guard.safe_transit_z(max(source_z, destination[2]))
        return transit_z

    def _execute_grasp_task(self, handle, action, goal, grasp):
        raw_goal_av = goal.get("approach_vec")
        goal_approach_vec = None
        if (
            raw_goal_av is not None
            and len(raw_goal_av) >= 3
            and all(isfinite(float(v)) for v in raw_goal_av[:3])
        ):
            ax_g, ay_g, az_g = (float(raw_goal_av[0]), float(raw_goal_av[1]), float(raw_goal_av[2]))
            if (ax_g * ax_g + ay_g * ay_g + az_g * az_g) > 0.01 and az_g < 0.0:
                goal_approach_vec = (ax_g, ay_g, az_g)
        with self._state:
            pending_av = self._pending_approach_vec
            self._pending_approach_vec = None
        req_approach_vec = pending_av if pending_av is not None else goal_approach_vec
        if not getattr(self, "_enable_tilted_grasp", False):
            req_approach_vec = None
        if action == "reorient" and grasp.reorient_mode not in {
            "edge_pivot_flip", "gentle_flip", "two_stage_flip", "in_place_yaw_180", "flip_180_in_place",
            "back_tilt_vertical_flip", "in_place_yaw_90", "long_axis_roll_90", "camera_orbit_scan",
        }:
            raise TaskFailure("INVALID_ACTION", False)
        target = self._checked_pose(goal["target_pose"])
        if action == "reorient" and grasp.reorient_mode == "camera_orbit_scan":
            self._execute_camera_orbit_scan(handle, target)
            return
        if not self._dry_run and hasattr(self._gripper, "verify_ready"):
            self._gripper.verify_ready()
        source_z = target[2]
        is_flip_zone_target = (
            self._flip_zone is not None
            and -130.0 <= (target[0] - float(self._flip_zone[0])) <= 140.0
            and -165.0 <= (target[1] - float(self._flip_zone[1])) <= 270.0
            and source_z < 130.0
        )
        is_live_flip_scan = (
            not self._dry_run and self._apply_depth and is_flip_zone_target and source_z > 0.0
        )
        # 16점 핸드아이 캘리브레이션(닫힌 RG2 기준) + RG2 4절 링크 벌림 단축량(공통 물리 공식)
        rg2_retract = (
            self._rg2_z_retraction_mm(grasp.open_width_mm)
            if (not self._dry_run and self._apply_depth)
            else 0.0
        )
        if self._apply_depth:
            z_floor = self._guard.z_min_at(target[0], target[1])
            # reorient(back_tilt_vertical_flip 등)는 관절 보간 FK 미세 오차(0.1mm)로 Z_MIN_VIOLATION이
            # 나지 않도록 z_min보다 2.0mm 여유(-16.0mm)를 둔다.
            if action == "reorient" and not self._dry_run:
                z_floor += 2.0
            z_retract_for_reorient = rg2_retract if is_live_flip_scan else 0.0
            reorient_z = source_z - z_retract_for_reorient - grasp.grasp_depth_offset_mm
            if action == "reorient" and not self._dry_run:
                if grasp.category == "postick":
                    # 포스틱 50° 대각 코너 파지는 실측 바닥(-1mm) 충돌을 막기 위해 +16~+18mm 범위로 고정한다.
                    reorient_z = max(16.0, min(reorient_z, 18.0))
                elif grasp.category in ("pepero_almond", "product_back"):
                    # Flip Zone 바닥(-1mm)+빼빼로 두께(23mm) 고정면에서 D435i ±8mm Depth 편차로 Z가 공중으로 뜨는 현상을 차단한다.
                    # 30° 틸트 실파지(98mm→+16mm / 88mm→+12.4mm) 기준 -13.0mm 고정(바닥 -1mm 위 +0.4~4.0mm 여유, z_floor=-16mm).
                    reorient_z = -13.0 if is_live_flip_scan else max(-13.0, reorient_z)
                elif grasp.category == "drink_lying":
                    # 누운 병 뚜껑 수직 파지 시 실측 바닥(-1mm) 충돌 방지(+8mm 하한).
                    reorient_z = max(8.0, reorient_z)
            target[2] = max(z_floor, reorient_z)
        target = self._checked_pose(target)
        open_args = (grasp.open_width_mm, max(float(grasp.grasp_force_n), 15.0))
        move_args = (grasp.grasp_width_mm, grasp.grasp_force_n)
        if action == "reorient":
            if is_live_flip_scan:
                # scan_flip_pose의 base_rz(Base XY 반시계각)를 Doosan 하향 ZYZ(0,180,rz) 부호(-rz)로 변환한다.
                target[3] = 180.0 if abs(abs(target[3]) - 180.0) < 1e-6 else (-target[3])
            self.get_logger().info(
                f"[REORIENT_EXEC] cat={grasp.category} mode={grasp.reorient_mode} "
                f"raw_z={source_z:.1f} rg2_retract={rg2_retract:.1f} -> "
                f"target={[round(v, 2) for v in target]} "
                f"open={open_args[0]} grasp={move_args[0]} force={move_args[1]}"
            )
            if grasp.reorient_mode == "back_tilt_vertical_flip":
                self._execute_back_tilt_vertical_flip(
                    handle, target, grasp, open_args, move_args,
                    measured_grasp_point=goal.get("grasp_point_base"),
                )
                return
            if grasp.reorient_mode == "edge_pivot_flip":
                self._execute_edge_pivot_flip(handle, target, grasp, open_args, move_args)
                return
            if grasp.reorient_mode == "gentle_flip":
                self._execute_gentle_flip(handle, target, grasp, open_args, move_args)
                return
            if grasp.reorient_mode == "two_stage_flip":
                waypoints = plan_two_stage_flip(target, self._guard)
                self._execute_oriented_waypoints(handle, waypoints, grasp, open_args, move_args)
                return
            if grasp.reorient_mode == "long_axis_roll_90":
                waypoints = plan_long_axis_roll_90(target, self._guard, **self._long_axis_roll)
                self._execute_oriented_waypoints(handle, waypoints, grasp, open_args, move_args)
                return
            yaw_planner = plan_in_place_yaw_90 if grasp.reorient_mode == "in_place_yaw_90" else plan_reorient
            if grasp.reorient_mode == "in_place_yaw_90" and not self._dry_run:
                _, expected_j6 = self._robot.predict_linear_j6([*target[:3], 0.0, 180.0, target[3]])
            else:
                _, expected_j6 = self._predict_j6_after_linear(target[3])
            waypoints = yaw_planner(target, expected_j6, self._guard)
            above_target = waypoints[0].pose
            self._step(handle, "open_gripper", 0, len(waypoints), self._gripper.open_mm, *open_args)
            total = len(waypoints)
            self._step(handle, "approach", 1, total, self._approach, handle, above_target)
            self._step(handle, "descend", 2, total, self._move_linear, waypoints[1].pose)
            self._step(handle, "grasp", 3, total, self._gripper.move_mm, *move_args)
            self._verify_grasp(handle, grasp, above_target)
            self._step(handle, "lift", 4, total, self._move_linear, waypoints[3].pose)
            # 직선 접근 중 J6가 변할 수 있어 회전 직전에 회전 경로를 다시 확인합니다.
            joints = self._robot.get_current_joints()
            if joints[5] != expected_j6:
                waypoints = yaw_planner(target, joints[5], self._guard)
            joints[5] = waypoints[4].j6_deg
            self._step(handle, waypoints[4].stage, 5, total, self._move_joint, joints)
            self._step(handle, "place", 6, total, self._move_linear, waypoints[5].pose)
            self._step(handle, "release", 7, total, self._gripper.open_mm, *open_args)
            self._step(handle, "retreat", 8, total, self._move_linear, waypoints[7].pose)
            return

        if action == "reorient" or target[1] >= -335.0:
            # 3D 렌더링 기반 접근·파지 보정은 입고박스(Y < -335mm) 픽업에만 한정한다.
            req_approach_vec = None
        from_tilted_scan = abs(abs(self._robot.get_current_pose_6d()[4]) - 180.0) > 5.0
        from_3d_scan = req_approach_vec is not None
        measured_gp = goal.get("grasp_point_base")
        has_measured_gp = (
            measured_gp is not None
            and len(measured_gp) >= 4
            and all(map(isfinite, measured_gp[:4]))
            and float(measured_gp[3]) > 0.5
        )

        is_drink = grasp.category in ("drink", "drink_lying", "drink_standing")
        flip_drink_open_width = 95.0
        pick_plan = self._resolve_pick_plan(
            goal, grasp, target, source_z,
            is_live_flip_scan=is_live_flip_scan,
            from_3d_scan=from_3d_scan,
            from_tilted_scan=from_tilted_scan,
            has_measured_gp=has_measured_gp,
            measured_gp=measured_gp,
            rg2_retract=rg2_retract,
        )
        lying_inbound_drink = pick_plan.lying_inbound_drink
        standing_drink_pick = pick_plan.standing_drink_pick
        flip_lying_drink_pick = pick_plan.flip_lying_drink_pick
        tier2_lying_drink = pick_plan.tier2_lying_drink
        tier2_pull_pick = pick_plan.tier2_pull_pick
        tier2_pull_dx = pick_plan.tier2_pull_dx
        tier2_raw_x = pick_plan.tier2_raw_x
        directed_package = pick_plan.directed_package
        target = pick_plan.pose_4d

        place_plan = self._resolve_place_plan(
            goal, grasp, pick_plan, is_live_flip_scan=is_live_flip_scan,
        )
        dest_pose = place_plan.extra_meta["dest_pose_raw"]
        destination = place_plan.pose_4d
        dest_base_z = place_plan.dest_base_z
        is_disposal_drop = place_plan.is_disposal_drop
        is_checkout_drop = place_plan.is_checkout_drop
        is_container_drop = place_plan.is_container_drop
        lay_down = place_plan.lay_down
        flip_lying_drink_place = place_plan.flip_lying_drink_place
        same_plane_flip_postick = place_plan.same_plane_flip_postick
        flip_low_box_place = place_plan.flip_low_box_place

        transit_z = self._resolve_transit_z(
            grasp, pick_plan, place_plan,
            goal=goal, from_3d_scan=from_3d_scan, source_z=source_z,
        )

        def wrap_rz(angle):
            return (angle + 180.0) % 360.0 - 180.0

        # 3단 우측 외곽 빼빼로(r>=660mm, tier_3_1) 픽업 시 수직(ry=180°) 도달 한계를 회피하기 위해
        # 실제 RG2 두 손가락 축(tool_X)을 완벽 수평(tool_X Z=0.00mm)으로 유지한 채 손목만 -Y(로봇 앞 열린 공간)로 25° 기울인다.
        outer_src_tilt = (
            not self._dry_run
            and grasp.category == "pepero_almond"
            and target[0] >= 580.0
            and target[1] >= 100.0
            and target[2] >= 120.0
            and hypot(target[0], target[1]) >= 660.0
        )

        def src_zyz(t_pose):
            if not outer_src_tilt:
                return [0.0, 180.0, t_pose[3]]
            a = wrap_rz(90.0 - t_pose[3])
            c = 90.0
            if sin(radians(a)) < 0.0:
                a = wrap_rz(a + 180.0)
                c = -90.0
            return [a, 155.0, c]

        # 우측 외곽 폐기통 구역(X>=450, Y<=-340, r>=595mm) 또는 외곽 고공 이동(r>=660mm, transit>=200mm) 시 25° 기울임.
        # 단, 3단 진열대(not is_container_drop) 평면 배치 시 기울인 채 하강하면 상자 모서리가 선반을 찍으므로
        # 수직 [0, 180, rz]를 우선 유지하고(위 cap_offset=30으로 transit<200), 설령 기울여 놓더라도 모서리 처짐(+22mm)을 보상한다.
        outer_dest_tilt = (
            destination[0] >= 450.0
            and (destination[1] <= -340.0 or hypot(destination[0], destination[1]) >= 660.0)
            and (destination[2] >= 120.0 or is_disposal_drop)
            and hypot(destination[0], destination[1]) >= 595.0
            and (transit_z >= 200.0 or is_disposal_drop)
        )

        def dest_zyz(d_pose):
            if not outer_dest_tilt:
                return [0.0, 180.0, d_pose[3]]
            ang = degrees(atan2(d_pose[1], d_pose[0]))
            return [ang, 155.0, wrap_rz(d_pose[3] + ang)]

        def lay_waypoints(d_pose, side_sign=1.0):
            x, y = d_pose[:2]
            body_height = 115.0
            pitch_clearance = 2.0
            side_y = y - 135.0
            clear_z = max(transit_z, 250.0)
            # 첫 ZYZ 각은 +Y 접근 방향을 정하고 마지막 각은 손가락 방향을 정합니다.
            side = [90.0, 90.0, side_sign * 90.0]

            def checked(x, y, z, orientation):
                xyz = self._checked_pose([x, y, z, orientation[2]])[:3]
                return [*xyz, *orientation]

            points = [
                ("lift_above_bottle", checked(x, y, clear_z, dest_zyz(d_pose))),
                ("side_clearance", checked(x, side_y, clear_z, dest_zyz(d_pose))),
                ("side_descend", checked(x, side_y, dest_base_z + body_height, dest_zyz(d_pose))),
                ("orient_side", checked(x, side_y, dest_base_z + body_height, side)),
                ("side_grip", checked(x, y, dest_base_z + body_height, side)),
                ("lift_body", checked(x, y, dest_base_z + body_height + pitch_clearance, side)),
            ]
            for tilt in (15, 30, 45, 60, 75, 90):
                angle = radians(tilt)
                # 공구 X를 수평으로 고정하고 공구 Z를 +Y에서 -Z로 회전합니다.
                ori = [side[0], 90.0 + tilt, side[2]]
                if tilt == 90:
                    ori = [0.0, 180.0, 90.0 * (1.0 - side_sign)]
                # 설정한 몸통 파지 높이를 병 바닥까지의 거리로 사용합니다.
                # 모델 여유 2 mm를 포함해 직선 보간 중에도 병 하단을 작업대 위에 유지합니다.
                z = dest_base_z + pitch_clearance + body_height * cos(angle) + 31.5 * sin(angle)
                points.append(("lay_down", checked(x, y + 30.0 * sin(angle), z, ori)))
            _, last = points[-1]
            points.append(("retreat", checked(*last[:2], transit_z, last[3:])))
            return points

        def predict_transfer_j6(t_pose, d_pose, side_sign):
            current = self._robot.get_current_pose_6d()
            reference = self._robot.get_current_joints()
            current_j6 = reference[5]
            abv_t = [*t_pose[:2], transit_z, *src_zyz(t_pose)]
            d_ori = dest_zyz(d_pose)
            abv_d = [*d_pose[:2], transit_z, *d_ori]
            joint_target = self._approach_joint_target(abv_t, current, reference)
            if joint_target is not None:
                approach_j6 = joint_target[5]
                reference = joint_target
            elif self._dry_run:
                _, approach_j6 = self._predict_j6_after_linear(t_pose[3])
            else:
                reference = self._robot.predict_linear_joints(abv_t, reference_joints=reference)
                approach_j6 = reference[5]

            predictions = {"current": current_j6, "above_target": approach_j6}
            points = [
                ("target", [*t_pose[:3], *abv_t[3:]]),
                ("lift", abv_t),
                ("above_destination", abv_d),
                ("destination", [*d_pose[:3], *d_ori]),
            ]
            if lay_down:
                points.extend(lay_waypoints(d_pose, side_sign=side_sign))

            prev_pose, j6 = abv_t, approach_j6
            for index, (stage, pose) in enumerate(points):
                if self._dry_run:
                    j6 += linear_j6_delta(prev_pose, pose)
                    predictions[f"{stage}_{index}_rotation"] = j6
                else:
                    if stage == "above_destination":
                        reference = self._solve_transit_ik(pose, reference)
                    elif stage == "orient_side":
                        reference = self._solve_side_orientation(pose, reference)
                    else:
                        reference = self._robot.predict_linear_joints(pose, reference_joints=reference)
                    predictions[f"{stage}_{index}"] = reference[5]
                prev_pose = pose
            return predictions

        rejected_candidates = []

        def select_transfer_side(t_pose, d_pose):
            for side_sign in (1.0, -1.0) if lay_down else (1.0,):
                try:
                    predictions = predict_transfer_j6(t_pose, d_pose, side_sign)
                except (MotionUnreachableError, ReorientPlanningError) as exc:
                    rejected_candidates.append((t_pose[3], d_pose[3], side_sign, str(exc)))
                    continue
                exceeded = {
                    stage: round(angle, 2)
                    for stage, angle in predictions.items()
                    if not self._guard.check_j6_limit(angle)
                }
                if not exceeded:
                    return side_sign
                rejected_candidates.append((t_pose[3], d_pose[3], side_sign, exceeded))
            return None

        j6_flipped = False
        chosen_side_sign = select_transfer_side(target, destination)
        if chosen_side_sign is None and (
            lying_inbound_drink or standing_drink_pick or target[1] < -335.0
            or is_container_drop or is_live_flip_scan
            or (is_flip_zone_target and grasp.category == "pepero_almond")
            or (grasp.pick_yaw_offset_deg != 0.0 and abs(target[3]) > 90.0)
        ):
            if is_container_drop:
                # 손님 쇼핑백(X폭 180mm x Y폭 285mm)에 긴 빼빼로(162mm)를 넣을 때는 긴 Y축 정렬(0/180°)을 우선해 테두리 걸림을 막는다.
                d_candidates = (
                    (0.0, 180.0)
                    if (is_checkout_drop and grasp.category == "pepero_almond")
                    else (0.0, 180.0, 90.0, -90.0)
                )
                offsets = [
                    (t, d) for t in (0.0, 180.0) for d in d_candidates if t or d
                ]
            elif lying_inbound_drink or flip_lying_drink_pick or directed_package:
                # 파지와 배치를 함께 회전해 상품의 최종 방향을 유지한다.
                offsets = [(180.0, 180.0)]
            else:
                t_offsets = (0.0, -90.0, 90.0, 180.0) if standing_drink_pick else (0.0, 180.0)
                offsets = [(t, d) for t in t_offsets for d in (0.0, 180.0) if t or d]
            for t_offset, d_offset in offsets:
                alt_t = [*target[:3], wrap_rz(target[3] + t_offset)] if t_offset else target
                alt_d = [*destination[:3], wrap_rz(destination[3] + d_offset)] if d_offset else destination
                chosen_side_sign = select_transfer_side(alt_t, alt_d)
                if chosen_side_sign is not None:
                    j6_flipped = bool(t_offset)
                    target, destination = alt_t, alt_d
                    break
        if chosen_side_sign is None:
            if any(isinstance(detail, dict) for _, _, _, detail in rejected_candidates):
                self.get_logger().warning(
                    f"J6 차단: stage=transfer_precheck, limits_deg=({self._guard.j6_min_deg}, {self._guard.j6_max_deg}), "
                    f"target={target}, destination={destination}, transit_z={transit_z}, rejected={rejected_candidates}"
                )
                raise TaskFailure("J6_LIMIT_VIOLATION", True)
            max_r = float(getattr(self._guard, "max_radial_reach_mm", 760.0)) - 5.0
            if hypot(target[0], target[1]) > max_r or hypot(destination[0], destination[1]) > max_r:
                raise TaskFailure("OUT_OF_REACH", True)
            self.get_logger().warning(
                f"[OUT_OF_REACH_BYPASS] transfer_precheck 예외 우회 -> 진행: target={target}, dest={destination}"
            )
            chosen_side_sign = 1.0
        self.get_logger().info(
            f"[PICK_EXEC] cat={grasp.category} raw_target={[round(v, 2) for v in goal['target_pose']]} "
            f"-> final_target={[round(v, 2) for v in target]} "
            f"dest={[round(v, 2) for v in destination]} j6_flipped={j6_flipped}"
        )

        # drink_lying의 50mm/0mm/40N은 플립존 뚜껑 굴리기(reorient) 전용이므로,
        # 일반 이송(pick_place) 시에는 Ø63mm 몸통 파지 규격(85mm / 20mm / 40N)을 사용합니다.
        if tier2_lying_drink:
            # 2단 무거운 토마토주스(500ml, 폭 63mm): 3단 선반 옆면(+Y)과 너클 간섭을 막기 위해 개방폭을 80mm로 줄이고 40N으로 단단히 파지한다.
            transfer_open, transfer_width, transfer_force = 80.0, 35.0, 40.0
        elif flip_lying_drink_pick:
            transfer_open, transfer_width, transfer_force = flip_drink_open_width, 47.0, 23.0
        elif lying_inbound_drink:
            if (
                not self._dry_run
                and target[1] < -335.0
                and self._inbound_box_margin(target[0], target[1], target[3], 95.0) < 3.0
            ):
                # 입고상자 벽 근처 누운 토마토주스(폭 63mm)는 개방폭을 76mm로 줄여 벽 간섭을 피하고,
                # 줄어든 RG2 단축량 차이(+6.5mm)만큼 TCP Z를 보정해 동일한 병 허리 높이를 파지한다.
                retract_diff = self._rg2_z_retraction_mm(95.0) - self._rg2_z_retraction_mm(76.0)
                target = self._checked_pose([target[0], target[1], target[2] + retract_diff, target[3]])
                transfer_open, transfer_width, transfer_force = 76.0, 38.0, 35.0
            else:
                transfer_open, transfer_width, transfer_force = 95.0, 47.0, 23.0
        elif grasp.category == "drink_lying":
            transfer_open = 85.0 if not goal.get("grasp_width_mm") else grasp.open_width_mm
            transfer_width = 20.0 if not goal.get("grasp_width_mm") else grasp.grasp_width_mm
            transfer_force = 40.0 if not goal.get("grasp_force_n") else grasp.grasp_force_n
        elif grasp.category == "pepero_almond" and pick_plan.zone == ZONE_INBOUND:
            inb_cfg = self._profiles().get(ZONE_INBOUND, "pepero_almond")
            transfer_open = float(inb_cfg.get("open_width_mm", grasp.open_width_mm)) if not goal.get("grasp_width_mm") else grasp.open_width_mm
            transfer_width = float(inb_cfg.get("grasp_width_mm", grasp.grasp_width_mm)) if not goal.get("grasp_width_mm") else grasp.grasp_width_mm
            transfer_force = (
                float(inb_cfg.get("pick_grasp_force_n", inb_cfg.get("grasp_force_n", grasp.grasp_force_n)))
                if not goal.get("grasp_force_n") else grasp.grasp_force_n
            )
        else:
            transfer_open = grasp.open_width_mm
            transfer_width = grasp.grasp_width_mm
            transfer_force = (
                grasp.pick_grasp_force_n if grasp.pick_grasp_force_n is not None else grasp.grasp_force_n
            )
        open_args = (transfer_open, max(float(transfer_force), 15.0))
        move_args = (transfer_width, transfer_force)
        has_tilted_normal = False
        if req_approach_vec is not None:
            ax_n, ay_n, az_n = req_approach_vec
            an_n = hypot(hypot(ax_n, ay_n), az_n)
            has_tilted_normal = an_n > 0.1 and az_n < 0.0 and (hypot(ax_n, ay_n) / an_n) > 0.087
        if not self._dry_run and target[1] < -335.0 and target[2] < 15.0:
            if has_tilted_normal:
                self.get_logger().info(
                    f"[WALL_TILT_BYPASS] cat={grasp.category} "
                    f"approach_vec={[round(v, 3) for v in req_approach_vec]} — "
                    f"테이블 비수직 법선(벽 기대어짐)으로 벽 밀착 차단 생략, 법선 방향 6D 접근 진행"
                )
            else:
                wall_margin = self._inbound_box_margin(target[0], target[1], target[3], transfer_open)
                if wall_margin < -8.0:
                    self.get_logger().warning(
                        f"[WALL_COLLISION_BLOCK] cat={grasp.category} "
                        f"target={[round(v, 1) for v in target]} open={transfer_open:.0f}mm "
                        f"margin={wall_margin:+.1f}mm — 입고상자 벽/두산 작업대 심한 충돌 위험으로 하강 차단"
                    )
                    raise TaskFailure("WALL_COLLISION_RISK", False)
                elif wall_margin < 0.0:
                    self.get_logger().info(
                        f"[WALL_COLLISION_WARN] margin={wall_margin:+.1f}mm (완화 허용 구간 -8..0mm 내 진행)"
                    )
        above_target = self._checked_pose([*target[:2], transit_z, target[3]])
        above_destination = self._checked_pose([*destination[:2], transit_z, destination[3]])
        if outer_dest_tilt:
            d_ori = dest_zyz(destination)
            place_z_eff = destination[2]
            if not is_container_drop and grasp.category == "pepero_almond":
                # 25° 기울어진 평면 상자(88mm 폭 -> ~18.6mm 모서리 처짐)가 선반 바닥을 찍지 않도록 안전 여백(+22mm)을 보상한다.
                place_z_eff = min(transit_z, destination[2] + 22.0)
            transit_step = ("transit", self._move_linear_6d, (handle, [*above_destination[:3], *d_ori]))
            place_step = ("place", self._move_linear_6d, (handle, [destination[0], destination[1], place_z_eff, *d_ori]))
            retreat_step = ("retreat", self._move_linear_6d, (handle, [*above_destination[:3], *d_ori]))
        else:
            transit_step = ("transit", self._move_linear, (above_destination,))
            slow_drink_place = ((lying_inbound_drink or flip_lying_drink_pick) and dest_base_z >= 50.0) or (
                is_checkout_drop and is_drink and not standing_drink_pick
            )
            if flip_low_box_place or ((flip_lying_drink_place or place_plan.tier2_drink_place) and not self._dry_run):
                def _soft_flip_place(pose=destination, is_tier2=place_plan.tier2_drink_place):
                    self._robot.soft_place_linear_4d(
                        pose,
                        vel=min(self._velocity, 18.0 if is_tier2 else 22.0),
                        acc=min(self._acceleration, 18.0 if is_tier2 else 22.0),
                        force_threshold_n=5.0 if is_tier2 else 6.0,
                        stiffness_z=280.0 if is_tier2 else 220.0,
                        stop_check=lambda: self._check_interruption(handle),
                        log_fn=self.get_logger().info,
                    )
                place_step = ("place", _soft_flip_place, ())
            else:
                place_args = (
                    (destination, min(self._velocity, 20.0), min(self._acceleration, 20.0))
                    if slow_drink_place else (destination,)
                )
                place_step = ("place", self._move_linear, place_args)
            retreat_step = ("retreat", self._move_linear, (above_destination,))
        if not self._dry_run:
            transit_speed = () if is_drink else (40.0, 40.0)
            transit_step = ("transit", self._transit_to_6d, (handle, [
                *above_destination[:3], *dest_zyz(destination),
            ], *transit_speed))
        place_steps = [place_step, ("release", self._gripper.open_mm, open_args), retreat_step]
        if lay_down:
            wide_open = (95.0, 40.0)
            slow = (min(self._velocity, self._slow_velocity), min(self._acceleration, self._slow_acceleration))
            place_steps = [place_step, ("release_standing", self._gripper.open_mm, wide_open)]
            for stage, pose in lay_waypoints(destination, side_sign=chosen_side_sign):
                if stage == "retreat":
                    place_steps.append(("release", self._gripper.open_mm, wide_open))
                command = self._orient_to_6d if stage == "orient_side" else self._move_linear_6d
                place_steps.append((stage, command, (handle, pose, *slow)))
                if stage == "orient_side":
                    side_retreat_pose = pose
                elif stage == "side_grip":
                    place_steps.append(("grasp_body", self._gripper.move_mm, (60.0, 40.0)))
        use_tilted_6d = False
        above_6d = None
        target_6d = None
        lift_clear_6d = None
        if req_approach_vec is not None and not same_plane_flip_postick and not outer_src_tilt and not tier2_pull_pick:
            try:
                import math as _math
                from store_vision.core.coordinate_math import approach_vec_to_zyz

                ax, ay, az = req_approach_vec
                an = _math.sqrt(ax * ax + ay * ay + az * az)
                if an > 1e-6 and az < 0.0:
                    ax, ay, az = ax / an, ay / an, az / an
                    rx_t, ry_t, rz_t = approach_vec_to_zyz(target[3], (ax, ay, az))
                    if abs(ry_t - 180.0) > 2.0 or abs(rx_t) > 2.0:
                        if (
                            from_3d_scan
                            and grasp.category == "pepero_almond"
                            and goal["action_type"] in ("move_to_buffer", "pick_place", "give_expired_box")
                            and target[1] < -335.0
                        ):
                            raw_pt = [float(v) for v in goal["target_pose"][:3]]
                            # 입고박스(Y<-335) 전용: X -4mm, 법선 진행방향(approach_vec) +47mm
                            tx = raw_pt[0] - 4.0 + ax * 47.0
                            ty = raw_pt[1] + ay * 47.0
                            tz = max(self._guard.z_min_at(tx, ty), -103.0, raw_pt[2] + az * 47.0)
                            target_6d = [tx, ty, tz, rx_t, ry_t, rz_t]
                        elif lying_inbound_drink and target[1] < -335.0:
                            raw_pt = [float(v) for v in goal["target_pose"][:3]]
                            inb_drink_cfg = self._profiles().get(ZONE_INBOUND, "drink_lying")
                            retract_eff = (
                                self._rg2_z_retraction_mm(transfer_open)
                                if (not self._dry_run and self._apply_depth)
                                else 0.0
                            )
                            plunge_mm = retract_eff + float(inb_drink_cfg.get("depth_offset_mm", 45.0))
                            drink_floor = float(
                                inb_drink_cfg.get("dry_floor_z_mm" if self._dry_run else "live_floor_z_mm", -106.0)
                            )
                            tx = raw_pt[0] + ax * plunge_mm
                            ty = raw_pt[1] + ay * plunge_mm
                            tz = max(self._guard.z_min_at(tx, ty), drink_floor, raw_pt[2] + az * plunge_mm)
                            target_6d = [tx, ty, tz, rx_t, ry_t, rz_t]
                        elif (
                            grasp.category == "postick"
                            and target[1] < -335.0
                            and has_measured_gp
                            and not self._dry_run
                            and hypot(target[0] - float(measured_gp[0]), target[1] - float(measured_gp[1])) <= 12.0
                        ):
                            inb_pos_cfg = self._profiles().get(ZONE_INBOUND, "postick")
                            bite_mm = float(inb_pos_cfg.get("bite_z_mm", 16.0))
                            pos_floor = float(inb_pos_cfg.get("live_floor_z_mm", -111.0))
                            tx = target[0] + ax * bite_mm
                            ty = target[1] + ay * bite_mm
                            tz = max(self._guard.z_min_at(tx, ty), pos_floor, float(measured_gp[2]) + az * bite_mm)
                            target_6d = [tx, ty, tz, rx_t, ry_t, rz_t]
                        else:
                            target_6d = [target[0], target[1], target[2], rx_t, ry_t, rz_t]
                        retract_mm = 110.0
                        if target_6d[2] - az * retract_mm > transit_z and (-az) > 1e-3:
                            retract_mm = max(65.0, (transit_z - target_6d[2]) / (-az))
                        above_6d = [
                            target_6d[0] - ax * retract_mm,
                            target_6d[1] - ay * retract_mm,
                            target_6d[2] - az * retract_mm,
                            rx_t, ry_t, rz_t,
                        ]
                        if above_6d[2] < transit_z - 5.0:
                            lift_clear_6d = [
                                above_6d[0], above_6d[1], transit_z, 0.0, 180.0, target[3],
                            ]
                        checks = [("above_6d", above_6d), ("target_6d", target_6d)]
                        if lift_clear_6d is not None:
                            checks.append(("lift_clear_6d", lift_clear_6d))
                        for label_chk, p_chk in checks:
                            chk = self._guard.validate_pose([p_chk[0], p_chk[1], p_chk[2], p_chk[5]])
                            if not chk.ok:
                                raise ReorientPlanningError(chk.error_code, f"{label_chk}: {chk.message}")
                        if self._dry_run:
                            use_tilted_6d = True
                        else:
                            q_ref = list(self._robot.get_current_joints())
                            q_ab = self._solve_transit_ik(above_6d, q_ref)
                            self._check_joint_path_fkin(q_ref, q_ab)
                            mid_6d = [0.5 * (a + b) for a, b in zip(above_6d[:3], target_6d[:3])] + [rx_t, ry_t, rz_t]
                            q_mid = self._robot.predict_linear_joints(mid_6d, reference_joints=q_ab)
                            q_tgt = self._robot.predict_linear_joints(target_6d, reference_joints=q_mid)
                            q_lift = self._robot.predict_linear_joints(above_6d, reference_joints=q_tgt)
                            q_wps = [q_ab, q_mid, q_tgt, q_lift]
                            transit_from_q = q_lift
                            if lift_clear_6d is not None:
                                q_clear = self._solve_transit_ik(lift_clear_6d, q_lift)
                                self._check_joint_path_fkin(q_lift, q_clear)
                                q_wps.append(q_clear)
                                transit_from_q = q_clear
                            abv_d_6d = [*above_destination[:3], *dest_zyz(destination)]
                            d_6d = [*destination[:3], *dest_zyz(destination)]
                            q_ab_d = self._solve_transit_ik(abv_d_6d, transit_from_q)
                            self._check_joint_path_fkin(transit_from_q, q_ab_d)
                            q_dest = self._robot.predict_linear_joints(d_6d, reference_joints=q_ab_d)
                            q_ret = self._robot.predict_linear_joints(abv_d_6d, reference_joints=q_dest)
                            q_wps.extend((q_ab_d, q_dest, q_ret))
                            for q_wp in q_wps:
                                if not self._guard.check_j6_limit(q_wp[5]):
                                    raise ReorientPlanningError("J6_LIMIT_VIOLATION", f"J6={q_wp[5]:.1f} deg")
                                if abs(q_wp[1]) > 112.0 or abs(q_wp[2]) > 148.0 or abs(q_wp[4]) > 140.0:
                                    raise ReorientPlanningError("OUT_OF_REACH", "관절 한계 초과")
                            use_tilted_6d = True
            except Exception as exc:
                self.get_logger().warning(f"[TILT_6D] 법선 틸트 전체 경로 가동범위 이탈/불가 -> 수직 하강 전환 ({exc})")
                use_tilted_6d = False

        if same_plane_flip_postick:
            # 같은 Flip Zone 바닥 평면 이동: 45mm 저고도 슬라이드로 옮겨 20mm에 부드럽게 놓고 100mm 개방 후 160mm 복귀
            slow_slide = (min(self._velocity, 22.0), min(self._acceleration, 22.0))
            low_lift = self._checked_pose([*target[:2], 45.0, target[3]])
            low_dest = self._checked_pose([*destination[:2], 45.0, destination[3]])
            steps = [
                ("open_gripper", self._gripper.open_mm, open_args),
                ("approach", self._approach, (handle, above_target)),
                ("descend", self._move_linear, (target,)),
                ("grasp", self._gripper.move_mm, move_args),
                ("lift", self._move_linear, (low_lift, *slow_slide)),
                ("transit", self._transit_to_6d, (handle, [*low_dest[:3], 0.0, 180.0, low_dest[3]], *slow_slide)),
                ("place", self._move_linear, (destination, *slow_slide)),
                ("release", self._gripper.open_mm, (100.0, transfer_force)),
                ("retreat", self._move_linear, (above_destination,)),
            ]
        elif outer_src_tilt:
            s_ori = src_zyz(target)
            abv_t_6d = [*above_target[:3], *s_ori]
            tgt_6d = [*target[:3], *s_ori]

            def approach_outer_src():
                free_vel, free_acc = self._free_move_speeds()
                self._raise_for_approach(handle, above_target, vel=free_vel, acc=free_acc)
                self._check_interruption(handle)
                self._transit_to_6d(handle, abv_t_6d, free_vel, free_acc, True)

            steps = [
                ("open_gripper", self._gripper.open_mm, open_args),
                ("approach", approach_outer_src, ()),
                ("descend", self._move_linear_6d, (handle, tgt_6d)),
                ("grasp", self._gripper.move_mm, move_args),
                ("lift", self._move_linear_6d, (handle, abv_t_6d)),
                transit_step,
                *place_steps,
            ]
        elif tier2_pull_pick:
            # 2단 외곽 누운 토마토주스 2단계 픽업:
            # 1) 로봇 쪽(-X) 흰 나사산 뚜껑 정중앙(cap_x = raw_x - 72mm, align_drink 끝단 기준 정중앙)을
            #    수평 적도 높이(z=135mm)에서 35N으로 단단히 잡고, 미파지 시 +16mm 뒤로 1회 보정 재파지 후 슬라이드
            # 2) 수직 도달이 여유로운 위치(target, r<=625mm)로 나온 직육면체 몸통을 80mm 개방 / 40N으로 단단히 파지·이송
            cap_x = max(530.0, min(target[0] - 25.0, tier2_raw_x - 72.0))
            pull_x = cap_x - tier2_pull_dx
            cap_z = 135.0
            pull_z = 137.0
            slow_pull = (min(self._velocity, 20.0), min(self._acceleration, 20.0))
            cap_above = self._checked_pose([cap_x, target[1], transit_z, target[3]])
            cap_grip = self._checked_pose([cap_x, target[1], cap_z, target[3]])
            self.get_logger().info(
                f"[TIER2_PULL] raw_x={tier2_raw_x:.1f} pull_dx={tier2_pull_dx:.1f} "
                f"cap_x={cap_x:.1f} -> pull_x={pull_x:.1f} body_x={target[0]:.1f} "
                f"y={target[1]:.1f} z_cap={cap_z:.1f} z_body={target[2]:.1f}"
            )

            def pull_bottle_by_cap():
                cur_cap_x, cur_pull_x = cap_x, pull_x
                self._gripper.open_mm(70.0, 30.0)
                self._check_interruption(handle)
                self._approach(handle, cap_above)
                self._check_interruption(handle)
                self._move_linear(cap_grip)
                self._check_interruption(handle)
                self._gripper.move_mm(15.0, 35.0)
                if not self._dry_run and self._check_grip:
                    actual_w = self._gripper.get_width_mm() if hasattr(self._gripper, "get_width_mm") else 34.0
                    gripped = self._gripper.is_grip_detected()
                    self.get_logger().info(
                        f"[TIER2_CAP_GRIP] attempt=1 cap_x={cur_cap_x:.1f} actual={actual_w:.1f}mm gripped={gripped}"
                    )
                    if not gripped or actual_w < 24.0:
                        retry_cap_x = min(target[0] - 10.0, cur_cap_x + 16.0)
                        retry_pull_x = retry_cap_x - tier2_pull_dx
                        self._gripper.open_mm(70.0, 30.0)
                        self._check_interruption(handle)
                        self._move_linear(self._checked_pose([cur_cap_x, target[1], cap_z + 35.0, target[3]]))
                        self._check_interruption(handle)
                        self._move_linear(self._checked_pose([retry_cap_x, target[1], cap_z + 35.0, target[3]]))
                        self._check_interruption(handle)
                        self._move_linear(self._checked_pose([retry_cap_x, target[1], cap_z, target[3]]))
                        self._check_interruption(handle)
                        self._gripper.move_mm(15.0, 35.0)
                        actual_w = self._gripper.get_width_mm() if hasattr(self._gripper, "get_width_mm") else 34.0
                        gripped = self._gripper.is_grip_detected()
                        self.get_logger().info(
                            f"[TIER2_CAP_GRIP] attempt=2 cap_x={retry_cap_x:.1f} actual={actual_w:.1f}mm gripped={gripped}"
                        )
                        if not gripped or actual_w < 24.0:
                            self._gripper.open_mm(65.0, 30.0)
                            self._move_linear(self._checked_pose([retry_cap_x, target[1], transit_z, target[3]]))
                            raise TaskFailure("GRASP_FAIL", True)
                        cur_cap_x, cur_pull_x = retry_cap_x, retry_pull_x
                self._check_interruption(handle)
                self._move_linear(self._checked_pose([cur_pull_x, target[1], pull_z, target[3]]), *slow_pull)
                self._check_interruption(handle)
                self._gripper.open_mm(65.0, 30.0)
                self._check_interruption(handle)
                self._move_linear(self._checked_pose([cur_pull_x, target[1], transit_z, target[3]]))

            steps = [
                ("pull_bottle", pull_bottle_by_cap, ()),
                ("open_gripper", self._gripper.open_mm, open_args),
                ("approach", self._move_linear, (above_target,)),
                ("descend", self._move_linear, (target,)),
                ("grasp", self._gripper.move_mm, move_args),
                ("lift", self._move_linear, (above_target,)),
                transit_step,
                *place_steps,
            ]
        elif use_tilted_6d and above_6d is not None and target_6d is not None:
            self.get_logger().info(
                f"[TILT_6D] 법선 틸트 접근: target_6d={[round(v, 1) for v in target_6d]}"
            )
            slow_6d = (min(self._velocity, 25.0), min(self._acceleration, 25.0))
            lift_clear_steps = (
                [("lift_clear", self._transit_to_6d, (handle, lift_clear_6d))]
                if lift_clear_6d is not None
                else []
            )
            def _approach_tilted_6d():
                free_vel, free_acc = self._free_move_speeds()
                if not self._dry_run:
                    self._raise_for_approach(
                        handle, [above_6d[0], above_6d[1], max(transit_z, above_6d[2]), target[3]],
                        vel=free_vel, acc=free_acc,
                    )
                    self._check_interruption(handle)
                self._transit_to_6d(handle, above_6d, free_vel, free_acc, True)

            steps = [
                ("open_gripper", self._gripper.open_mm, open_args),
                ("approach", _approach_tilted_6d, ()),
                ("descend", self._move_linear_6d, (handle, target_6d, *slow_6d)),
                ("grasp", self._gripper.move_mm, move_args),
                ("lift", self._move_linear_6d, (handle, above_6d, *slow_6d)),
                *lift_clear_steps,
                transit_step,
                *place_steps,
            ]
        else:
            steps = [
                ("open_gripper", self._gripper.open_mm, open_args),
                ("approach", self._approach, (handle, above_target)),
                ("descend", self._move_linear, (target,)),
                ("grasp", self._gripper.move_mm, move_args),
                ("lift", self._move_linear, (above_target,)),
                transit_step,
                *place_steps,
            ]
        grasp_width_at_pick: float | None = None
        for index, (stage, command, args) in enumerate(steps, 1):
            self._step(handle, stage, index, len(steps), command, *args)
            if stage == "grasp":
                if outer_src_tilt:
                    grasp_width_at_pick = self._verify_grasp(
                        handle, grasp, abv_t_6d,
                        retreat=lambda pose_6d: self._move_linear_6d(handle, pose_6d),
                    )
                elif use_tilted_6d and above_6d is not None:
                    grasp_width_at_pick = self._verify_grasp(
                        handle, grasp, above_6d,
                        retreat=lambda pose_6d: self._move_linear_6d(handle, pose_6d),
                    )
                else:
                    grasp_width_at_pick = self._verify_grasp(handle, grasp, above_target)
            elif stage in ("lift", "transit") and not self._dry_run and self._check_grip:
                lift_w: float | None = None
                if hasattr(self._gripper, "get_width_mm"):
                    try:
                        lift_w = float(self._gripper.get_width_mm())
                    except Exception:
                        lift_w = None
                lift_gripped = bool(self._gripper.is_grip_detected())
                slipped_width = (
                    grasp_width_at_pick is not None
                    and lift_w is not None
                    and (grasp_width_at_pick - lift_w) >= 18.0
                    and lift_w <= (move_args[0] + 12.0)
                )
                still_holding_by_width = (
                    grasp_width_at_pick is not None
                    and lift_w is not None
                    and (grasp_width_at_pick - lift_w) < 12.0
                    and lift_w > (move_args[0] + 6.0)
                )
                if (not lift_gripped and not still_holding_by_width) or slipped_width:
                    self.get_logger().warning(
                        f"[LIFT_SLIP_DETECTED] stage={stage} cat={grasp.category} grasp_w={grasp_width_at_pick} "
                        f"cur_w={lift_w} gripped={lift_gripped} — 이송 중 상품 이탈 감지, 빈 그리퍼 하강 차단"
                    )
                    self._step(handle, "grasp_fail_release", 1, 1, self._gripper.open_mm, *open_args)
                    raise TaskFailure("GRASP_FAIL", True)
            elif stage == "grasp_body" and self._check_grip and not self._gripper.is_grip_detected():
                self._step(handle, "grasp_fail_release", 1, 2, self._gripper.open_mm, *wide_open)
                self._step(handle, "grasp_fail_retreat", 2, 2, self._move_linear_6d, handle, side_retreat_pose, *slow)
                raise TaskFailure("GRASP_FAIL", True)

    def _align_display_product(self, handle, goal):
        pepero = goal["action_type"] == "align_pepero"
        dest_x, dest_y, dest_z, dest_rz = self._checked_pose(goal["dest_pose"])
        pepero_cap = 30.0 if (pepero and hypot(dest_x, dest_y) >= 635.0) else (45.0 if pepero else 60.0)
        transit_z = min(self._guard.safe_transit_z(dest_z), dest_z + pepero_cap)
        slow = (min(self._velocity, 20.0), min(self._acceleration, 20.0))
        open_args = (108.0, 10.0) if pepero else (95.0, 23.0)
        grip_args = (84.0, 10.0) if pepero else (47.0, 23.0)
        grasp_z = dest_z if pepero else (dest_z + (5.0 if not self._dry_run else 10.0))
        outer_dest_tilt = (
            pepero and dest_x >= 450.0 and hypot(dest_x, dest_y) >= 660.0
            and dest_z >= 120.0 and transit_z >= 200.0
        )

        def shelf_pose(x, y, z, rz):
            x, y, z, rz = self._checked_pose([x, y, z, rz])
            if outer_dest_tilt:
                ang = degrees(atan2(y, x))
                return [x, y, z, ang, 155.0, (rz + ang + 180.0) % 360.0 - 180.0]
            return [x, y, z, 0.0, 180.0, rz]

        def linear(stage, pose):
            return (stage, self._move_linear_6d, (handle, pose, *slow))

        obs = goal["target_pose"]
        observed = len(obs) == 4 and all(map(isfinite, obs)) and obs[2] >= (130.0 if pepero else 70.0)
        # 스캔 미매칭 시 파이프라인은 슬롯 자세 자체를 전달한다.
        if pepero and obs == goal["dest_pose"]:
            observed = False
        obs_x, obs_y, obs_z, obs_rz = obs if observed else (dest_x, dest_y, dest_z, dest_rz)
        if pepero and observed and not self._dry_run and self._apply_depth:
            # 16점 캘리브레이션 + RG2 단축량으로 3단 경사 선반에서도 바닥 충돌 없이 정확히 재파지한다.
            grasp_z = max(dest_z, obs_z - self._rg2_z_retraction_mm(open_args[0]) - 15.0)
        # 빼빼로 재정렬은 이미 정방향 배치된 상자의 각도만 펴므로, ±180° 대신 J6 여유가 큰 0° 등가각을 사용한다.
        align_rz = 0.0 if (pepero and abs(abs(dest_rz) - 180.0) < 1e-6) else dest_rz
        # 빼빼로는 하단 30mm 파지 보정으로 dest_y가 앞당겨져 있으므로 실제 상자 중심은 dest_y + 30mm다.
        target_center_y = dest_y + 30.0 if pepero else dest_y
        # 비전 Base 각도(CCW)를 두산 ZYZ rz 부호(-obs_rz)로 변환해 슬롯 각도와 비교한다.
        obs_rz_zyz = (180.0 if abs(abs(obs_rz) - 180.0) < 1e-6 else (-obs_rz)) if observed else align_rz
        dy = obs_y - target_center_y
        # 진열대 영상은 상품의 장축만 제공하므로 슬롯에 가장 가까운 등가 각도를 사용한다.
        axis_err = (obs_rz_zyz - align_rz + 90.0) % 180.0 - 90.0
        pick_y = target_center_y + max(-45.0 if pepero else -35.0, min(45.0 if pepero else 35.0, dy))
        # 실기 2단 누운 토마토주스는 흰 라벨이 나무 선반과 섞여 obs_x가 둥근 병목(-X) 쪽으로 치우쳐도
        # 항상 평평한 직육면체 몸통(dest_x - 25mm 이상)만 재파지하도록 -X 하한을 제한한다.
        drink_min_dx = -65.0 if self._dry_run else -25.0
        pick_x = dest_x + max(-45.0 if pepero else drink_min_dx, min(45.0 if pepero else 10.0, obs_x - dest_x))
        need_repick = observed and (
            pepero
            or self._dry_run
            or abs(axis_err) > 7.0
            or abs(dy) > 15.0
        )
        steps = []
        if need_repick:
            pick_rz = (
                ((align_rz + axis_err + 180.0) % 360.0) - 180.0
                if 5.0 < abs(axis_err) <= 60.0 else align_rz
            )
            # 토마토주스(align_drink)는 살짝 들어 제자리(pick_x, 슬롯 Y)에만 놓아 각도를 먼저 맞춘 뒤,
            # 뒤이은 push_forward 단계에서 앞뒤(X)를 한 번에 밀어 넣는다.
            # 2단 선반 바닥(110mm) + Ø63mm 병 접촉 높이(137.7mm) 충돌을 막기 위해 실기 놓기 높이는 140mm(dest_z+20)를 유지한다.
            place_x = dest_x if pepero else pick_x
            place_z = grasp_z if (pepero or self._dry_run) else max(grasp_z + 10.0, dest_z + 10.0)
            lift_z = (grasp_z + 20.0) if pepero else max(grasp_z + 15.0, place_z + 10.0)
            pick_above = shelf_pose(pick_x, pick_y, transit_z, pick_rz)
            pick = shelf_pose(pick_x, pick_y, grasp_z, pick_rz)
            pick_lift = shelf_pose(pick_x, pick_y, lift_z, pick_rz)
            place_above = shelf_pose(place_x, target_center_y, transit_z, align_rz)
            place_lift = shelf_pose(place_x, target_center_y, lift_z, align_rz)
            place = shelf_pose(place_x, target_center_y, place_z, align_rz)
            steps.extend([
                ("repick_pre", self._transit_to_6d, (handle, pick_above, 15.0, 15.0)),
                ("repick_open", self._gripper.open_mm, open_args),
                linear("repick_down", pick),
                ("repick_grip", self._gripper.move_mm, grip_args),
                linear("repick_lift", pick_lift),
                linear("replace_pre", place_lift),
                linear("replace_down", place),
                ("replace_release", self._gripper.open_mm, open_args),
                linear("replace_retreat", place_above),
            ])
        if not pepero:
            push_y = dest_y if observed else pick_y
            # 제자리 각도 정렬 후 병이 앞쪽(-X)에 놓여 있어도 닫힌 그리퍼(±18mm)가 병뚜껑(-104mm)을
            # 위에서 찍지 않도록 항상 뚜껑 앞 여유 위치(pick_x - 135mm 이하)에서 하강해 한 번에 뒤로 민다.
            push_start_x = (
                max(420.0, min(dest_x - 185.0, obs_x - 145.0, pick_x - 145.0))
                if observed else (dest_x - 185.0)
            )
            start_xy = (push_start_x, push_y)
            end_xy = (dest_x - 85.0, push_y)
            push_z = dest_z + 15.0
            push_open = (95.0, 20.0)
            push_pre = shelf_pose(*start_xy, transit_z, align_rz)
            steps.extend([
                linear("push_pre", push_pre) if need_repick else
                ("push_pre", self._transit_to_6d, (handle, push_pre, 15.0, 15.0)),
                ("push_close", self._gripper.move_mm, (0.0, 20.0)),
                linear("push_down", shelf_pose(*start_xy, push_z, align_rz)),
                linear("push_forward", shelf_pose(*end_xy, push_z, align_rz)),
                linear("push_retreat", shelf_pose(*end_xy, transit_z, align_rz)),
                ("push_open", self._gripper.open_mm, push_open),
            ])
        for index, (stage, command, args) in enumerate(steps, 1):
            self._step(handle, stage, index, len(steps), command, *args)
            if stage == "repick_grip" and self._check_grip and not self._gripper.is_grip_detected():
                self._step(handle, "grasp_fail_retreat", 1, 2, self._move_linear_6d,
                           handle, pick_above, *slow)
                self._step(handle, "grasp_fail_release", 2, 2, self._gripper.open_mm, *open_args)
                raise TaskFailure("GRASP_FAIL", True)

    def _finish_goal(self, handle, code, stopped):
        deadline = monotonic() + 0.5
        while True:
            with self._state:
                if self._active_goal is handle:
                    try:
                        self._check_interruption(handle)
                    except TaskFailure as exc:
                        code, stopped = exc.code, exc.stopped_for_safety
                # rclpy는 취소 콜백이 ACCEPT를 반환한 뒤 취소 상태를 설정합니다.
                if (self._active_goal is handle and self._stop_reason == "cancel"
                        and not handle.is_cancel_requested and monotonic() < deadline):
                    pass
                else:
                    if handle.is_cancel_requested:
                        handle.canceled()
                    elif code == "OK":
                        handle.succeed()
                    else:
                        handle.abort()
                    return code, stopped
            sleep(0.001)

    def execute_callback(self, goal_handle):
        try:
            return self._execute_task(goal_handle)
        finally:
            self._release_goal(goal_handle)

    def _scan_flip_pose(self, handle):
        """Flip Zone 중심(-Y 포스틱 하단~+Y 반전 착지 구역 전체)을 수직 하향 촬영(카메라 높이 약 535mm)한다."""
        fz = self._flip_zone if self._flip_zone is not None else [275.1, 0.1, 15.0, 0.0]
        # +Y 빼빼로 착지 상단(Y≈+266mm)과 -Y 포스틱 하단(Y≈-140mm)을 동시에 여유 있게 담기 위해
        # 시야 중심은 +60mm, 카메라 높이는 580mm(TCP Z=379mm < z_max=400mm)로 설정한다.
        fx, fy, fz_mm = float(fz[0]), float(fz[1]) + 60.0, float(fz[2])
        # 16점 캘리브레이션 실측 T_gripper2camera 병진 오프셋([+31.60, +78.72, -215.91]mm) 역산
        gx, gy, gz = 31.60, 78.72, -215.91
        hover_z = min(self._guard.bounds["z_max"], max(fz_mm + 580.0 + gz, 260.0))
        candidates = []
        for rz in (0.0, 90.0, -90.0):
            rad = radians(rz)
            dx = -gx * cos(rad) + gy * sin(rad)
            dy = gx * sin(rad) + gy * cos(rad)
            try:
                checked = self._checked_pose([fx - dx, fy - dy, hover_z, rz])
            except ReorientPlanningError:
                continue
            candidates.append((checked, [*checked[:3], 0.0, 180.0, rz]))
        if not candidates:
            raise ReorientPlanningError("OUT_OF_REACH", "Flip Zone 스캔 자세가 작업 범위를 벗어났습니다.")

        current = self._robot.get_current_pose_6d()
        chosen = None
        if self._dry_run:
            chosen = candidates[0]
        else:
            ref = list(self._robot.get_current_joints())
            for checked, pose_6d in candidates:
                try:
                    self._solve_transit_ik(pose_6d, ref)
                except ReorientPlanningError:
                    continue
                chosen = (checked, pose_6d)
                break
        if chosen is None:
            raise ReorientPlanningError("OUT_OF_REACH", "Flip Zone 스캔 자세의 연속 관절 해가 없습니다.")

        hover_4d, hover_6d = chosen
        self.get_logger().info(
            f"[SCAN_FLIP_POSE] flip_zone={[round(v, 1) for v in (fx, fy, fz_mm)]} "
            f"-> tcp={[round(v, 1) for v in hover_4d]}"
        )
        close_vel, close_acc = self._scan_closeup_speeds()
        clear_z = min(self._guard.bounds["z_max"], max(hover_4d[2], 260.0))
        if current[2] < clear_z - 5.0 and hypot(current[0] - hover_4d[0], current[1] - hover_4d[1]) > 30.0:
            self._step(
                handle, "scan_flip_lift", 1, 2,
                self._raise_for_approach, handle, [*hover_4d[:2], clear_z, hover_4d[3]],
                vel=close_vel, acc=close_acc,
            )
            step_idx, total_steps = 2, 2
        else:
            step_idx, total_steps = 1, 1

        if self._dry_run:
            self._step(
                handle, "scan_flip_pose", step_idx, total_steps,
                self._move_joint, [0.0, 0.0, 90.0, 0.0, 90.0, hover_4d[3]], hover_6d,
                vel=close_vel, acc=close_acc,
            )
        else:
            self._step(
                handle, "scan_flip_pose", step_idx, total_steps,
                self._transit_to_6d, handle, hover_6d, close_vel, close_acc, True,
            )

    def _closeup_inspect(self, handle, goal):
        """Unreadable 진열 상품 바로 위 약 28~30cm 카메라 거리로 수직 근접 이동한다."""
        tx, ty, tz = (float(goal["target_pose"][i]) for i in range(3))
        # 경사 scan_pose가 3단 높이를 과대 추정(220mm)하는 경우 실측 선반 상면(175mm) 기준으로 보정한다.
        tz_eff = min(tz, 175.0) if (ty > 100.0 and tz >= 160.0) else tz
        # 16점 캘리브레이션 실측 T_gripper2camera 병진 오프셋([+31.60, +78.72, -215.91]mm) 역산
        gx, gy, gz = 31.60, 78.72, -215.91
        base_z = min(self._guard.bounds["z_max"], max(tz_eff + 300.0 + gz, tz_eff + 85.0, 130.0))
        z_candidates = [min(base_z, 255.0)] if tz_eff >= 150.0 else [base_z]
        if tz_eff >= 150.0:
            z_candidates.append(max(tz_eff + 55.0, 225.0))
        candidates = []
        for hover_z in z_candidates:
            for rz in (90.0, 0.0, -90.0, 180.0):
                rad = radians(rz)
                dx = -gx * cos(rad) + gy * sin(rad)
                dy = gx * sin(rad) + gy * cos(rad)
                try:
                    checked = self._checked_pose([tx - dx, ty - dy, hover_z, rz])
                except ReorientPlanningError:
                    continue
                candidates.append((checked, [*checked[:3], 0.0, 180.0, rz]))
        if not candidates:
            raise ReorientPlanningError("OUT_OF_REACH", "근접 스캔 자세가 작업 범위를 벗어났습니다.")

        current = self._robot.get_current_pose_6d()
        chosen = None
        if self._dry_run:
            chosen = candidates[0]
        else:
            ref = list(self._robot.get_current_joints())
            for checked, pose_6d in candidates:
                try:
                    self._solve_transit_ik(pose_6d, ref)
                except ReorientPlanningError:
                    continue
                chosen = (checked, pose_6d)
                break
        if chosen is None:
            raise ReorientPlanningError("OUT_OF_REACH", "근접 스캔 자세의 연속 관절 해가 없습니다.")

        hover_4d, hover_6d = chosen
        self.get_logger().info(
            f"[CLOSEUP_MOVE] product={[round(v, 1) for v in (tx, ty, tz)]} "
            f"-> tcp={[round(v, 1) for v in hover_4d]}"
        )
        close_vel, close_acc = self._scan_closeup_speeds()
        # 낮은 위치에서 수평 이동할 때 선반/상품 충돌을 막기 위해 먼저 안전 높이로 상승한다.
        clear_z = min(self._guard.bounds["z_max"], max(hover_4d[2], 260.0))
        if current[2] < clear_z - 5.0 and hypot(current[0] - hover_4d[0], current[1] - hover_4d[1]) > 30.0:
            self._step(
                handle, "closeup_lift", 1, 2,
                self._raise_for_approach, handle, [*hover_4d[:2], clear_z, hover_4d[3]],
                vel=close_vel, acc=close_acc,
            )
            step_idx, total_steps = 2, 2
        else:
            step_idx, total_steps = 1, 1

        if self._dry_run:
            self._step(handle, "closeup_move", step_idx, total_steps, self._move_linear, hover_4d, close_vel, close_acc)
        else:
            self._step(
                handle, "closeup_move", step_idx, total_steps,
                self._transit_to_6d, handle, hover_6d, close_vel, close_acc, True,
            )

    def _align_postick(self, handle, goal):
        """1단 진열대 포스틱 정밀 각도·위치 정렬: 코너를 저고도(32mm)로 들어 저속(14)으로 슬라이드 후 12mm에서 안착."""
        dest_x, dest_y, dest_z, dest_rz = self._checked_pose(goal["dest_pose"])
        obs = goal["target_pose"]
        if len(obs) != 4 or not all(map(isfinite, obs)):
            return
        obs_x, obs_y, _, obs_rz = (float(obs[i]) for i in range(4))
        obs_rz_zyz = 180.0 if abs(abs(obs_rz) - 180.0) < 1e-6 else (-obs_rz)
        axis_err = (obs_rz_zyz - dest_rz + 90.0) % 180.0 - 90.0
        pos_err = hypot(obs_x - dest_x, obs_y - dest_y)
        if abs(axis_err) <= 5.0 and pos_err <= 25.0:
            return

        ox, oy, yaw_off = 56.0, -102.0, -45.0
        measured_align_z: float | None = None
        measured_signs = None
        measured_gp = goal.get("grasp_point_base")
        if (
            measured_gp is not None
            and len(measured_gp) >= 4
            and all(map(isfinite, measured_gp[:4]))
            and float(measured_gp[3]) > 0.5
        ):
            rz_m = radians(obs_rz_zyz)
            dx_m, dy_m = float(measured_gp[0]) - obs_x, float(measured_gp[1]) - obs_y
            m_ox = dx_m * cos(rz_m) - dy_m * sin(rz_m)
            m_oy = dx_m * sin(rz_m) + dy_m * cos(rz_m)
            if 25.0 <= abs(m_ox) <= 95.0 and 45.0 <= abs(m_oy) <= 128.0:
                ox, oy = abs(m_ox), -abs(m_oy)
                measured_signs = (m_ox > 0.0, m_oy > 0.0)
                if not self._dry_run and isfinite(float(measured_gp[2])):
                    measured_align_z = float(measured_gp[2])

        def corner_pose(cx, cy, yaw_deg, z_mm, c_ox=ox, c_oy=oy, c_yaw=yaw_off):
            r = radians(yaw_deg)
            px = cx + c_ox * cos(r) + c_oy * sin(r)
            py = cy - c_ox * sin(r) + c_oy * cos(r)
            prz = (yaw_deg + c_yaw + 180.0) % 360.0 - 180.0
            return [px, py, z_mm, prz]

        # 각도와 함께 슬롯 중심 XY 편차도 ±80mm 범위 내에서 부드럽게 보정한다.
        goal_cx = obs_x + max(-80.0, min(80.0, dest_x - obs_x))
        goal_cy = obs_y + max(-80.0, min(80.0, dest_y - obs_y))

        # 2단 선반 앞벽(X>=490)·3단 기둥(Y>=65)·입고상자 테두리(Y<=-298)·로봇 본체(r<260)를 피해
        # 4개 납작 실링 코너 중 가장 안전한 로봇 쪽 코너를 선택한다.
        if not self._dry_run:
            grasp_z = 1.0
        else:
            grasp_z = max(dest_z, 15.0)
        low_lift_z = 32.0
        settle_z = 12.0
        transit_z = 160.0
        best = None
        corner_specs = (
            (ox, oy, -45.0),
            (-ox, -oy, 135.0),
            (-ox, oy, 45.0),
            (ox, -oy, -135.0),
        )
        for c_ox, c_oy, c_yaw in corner_specs:
            p_yaw = obs_rz_zyz
            g_yaw = (p_yaw - axis_err + 180.0) % 360.0 - 180.0
            corner_z = grasp_z
            if self._dry_run and measured_align_z is not None and (c_ox > 0.0, c_oy > 0.0) == measured_signs:
                corner_z = max(1.0, min(35.0, measured_align_z - 4.0))
            p_pick = corner_pose(obs_x, obs_y, p_yaw, corner_z, c_ox, c_oy, c_yaw)
            p_goal = corner_pose(goal_cx, goal_cy, g_yaw, low_lift_z, c_ox, c_oy, c_yaw)
            if not (self._guard.validate_pose(p_pick).ok and self._guard.validate_pose(p_goal).ok):
                continue
            j6_wrap = abs(p_goal[3] - p_pick[3]) > 105.0 or max(abs(p_pick[3]), abs(p_goal[3])) > 165.0
            obs_risk = any(
                pt[0] >= 490.0 or pt[1] >= 65.0 or pt[1] <= -298.0 or hypot(pt[0], pt[1]) < 260.0
                for pt in (p_pick, p_goal)
            )
            score = (
                1 if obs_risk else 0,
                1 if j6_wrap else 0,
                max(p_pick[0], p_goal[0]),
                max(hypot(p_pick[0], p_pick[1]), hypot(p_goal[0], p_goal[1])),
            )
            if best is None or score < best[0]:
                best = (score, p_pick, p_goal)
        if best is None:
            raise ReorientPlanningError("OUT_OF_REACH", "1단 포스틱 각도 정렬을 위한 안전 코너 경로가 없습니다.")

        _, p_pick, p_goal = best
        low_lift_z = max(low_lift_z, p_pick[2] + 5.0)
        above_pick = self._checked_pose([p_pick[0], p_pick[1], transit_z, p_pick[3]])
        low_pick = self._checked_pose([p_pick[0], p_pick[1], low_lift_z, p_pick[3]])
        slide_goal = self._checked_pose([p_goal[0], p_goal[1], low_lift_z, p_goal[3]])
        settle_goal = self._checked_pose([p_goal[0], p_goal[1], settle_z, p_goal[3]])
        above_goal = self._checked_pose([p_goal[0], p_goal[1], transit_z, p_goal[3]])
        self.get_logger().info(
            f"[ALIGN_POSTICK] err={axis_err:+.1f}° pos_err={pos_err:.1f}mm pick={[round(v, 1) for v in p_pick]} "
            f"-> goal={[round(v, 1) for v in settle_goal]} (저고도 Z={low_lift_z:.0f}mm 정밀 슬라이드)"
        )
        slow = (min(self._velocity, 14.0), min(self._acceleration, 14.0))
        steps = [
            ("open_gripper", self._gripper.open_mm, (70.0, 18.0)),
            ("approach", self._approach, (handle, above_pick)),
            ("descend", self._move_linear, (p_pick, *slow)),
            ("grasp", self._gripper.move_mm, (0.0, 18.0)),
            ("low_lift", self._move_linear, (low_pick, *slow)),
            ("rotate_slide", self._move_linear, (slide_goal, *slow)),
            ("settle_down", self._move_linear, (settle_goal, *slow)),
            ("release", self._gripper.open_mm, (100.0, 18.0)),
            ("retreat", self._move_linear, (above_goal,)),
        ]
        for idx, (stage, cmd, args) in enumerate(steps, 1):
            self._step(handle, stage, idx, len(steps), cmd, *args)

    def _nudge_from_wall(self, handle, goal):
        """입고상자 벽 또는 진열대 근처에 붙어 작업 공간이 부족한 상품을 상면 마찰 드래그로 여유 공간으로 끌어온다."""
        tx, ty, tz, _ = (float(goal["target_pose"][i]) for i in range(4))
        dx, dy = float(goal["dest_pose"][0]), float(goal["dest_pose"][1])
        cat = str(goal.get("product_category") or "").strip().lower()
        is_drink_nudge = cat in ("drink", "drink_lying", "bottle")
        is_pepero_nudge = cat in ("pepero_almond", "paper_box", "product_back")
        sx, sy = tx, ty
        ex, ey = dx, dy
        if ty < -335.0:
            ib = getattr(self, "_inbound_box", None) or {}
            xr = ib.get("x_range", [36.1, 425.7])
            yr = ib.get("y_range", [-631.4, -341.3])
            if len(xr) >= 2 and len(yr) >= 2:
                # 0mm 밀착 그리퍼(반폭 ~16mm)가 두산 작업대(+Y=-341.3)와 상자 벽에 닿지 않도록 30~35mm 안쪽으로 클램프
                sx = max(float(xr[0]) + 30.0, min(float(xr[1]) - 30.0, sx))
                sy = max(float(yr[0]) + 30.0, min(float(yr[1]) - 35.0, sy))
                ex = max(float(xr[0]) + 55.0, min(float(xr[1]) - 55.0, ex))
                ey = max(float(yr[0]) + 55.0, min(float(yr[1]) - 55.0, ey))
        else:
            if tz >= 95.0 and cat in ("pepero_almond", "product_back", "paper_box"):
                # Flip Zone 위에서 세로로 직립한 상자(~162mm)는 위에서 누르지 않고 상단 옆면(Z≈105mm)을 수평으로 밀어 안전하게 눕힌다.
                vx_t, vy_t = dx - tx, dy - ty
                norm_t = hypot(vx_t, vy_t)
                ux, uy = (vx_t / norm_t, vy_t / norm_t) if norm_t >= 5.0 else (0.0, 1.0)
                sx = max(210.0, min(490.0, tx - 65.0 * ux))
                sy = max(-285.0, min(90.0, ty - 65.0 * uy))
                ex = max(210.0, min(485.0, tx + 35.0 * ux))
                ey = max(-285.0, min(85.0, ty + 35.0 * uy))
                contact_z = max(55.0, min(tz - 50.0, 105.0))
                transit_z = min(self._guard.bounds["z_max"], max(tz + 55.0, 225.0))
                above_start = self._checked_pose([sx, sy, transit_z, 0.0])
                touch_start = self._checked_pose([sx, sy, contact_z, 0.0])
                touch_end = self._checked_pose([ex, ey, contact_z, 0.0])
                above_end = self._checked_pose([ex, ey, transit_z, 0.0])
                self.get_logger().info(
                    f"[STANDING_TIP_FLAT] cat={cat} [{sx:.1f},{sy:.1f}] -> [{ex:.1f},{ey:.1f}] z={contact_z:.1f} (raw_z={tz:.1f})"
                )
                slow_vel, slow_acc = min(self._velocity, 15.0), min(self._acceleration, 15.0)
                steps = [
                    ("close_compact", self._gripper.move_mm, (0.0, 20.0)),
                    ("approach", self._approach, (handle, above_start)),
                    ("descend", self._move_linear, (touch_start, slow_vel, slow_acc)),
                    ("tip_flat", self._move_linear, (touch_end, slow_vel, slow_acc)),
                    ("retreat", self._move_linear, (above_end,)),
                ]
                for idx, (stage, cmd, args) in enumerate(steps, 1):
                    self._step(handle, stage, idx, len(steps), cmd, *args)
                return
            # 작업대·Flip Zone 위 드래그 시에도 2단(X>=500)·3단(Y>=95)·입고상자 경계(Y<=-295) 밖으로 나가지 않게 보호
            sx = max(220.0, min(500.0, sx))
            sy = max(-295.0, min(95.0, sy))
            ex = max(220.0, min(490.0, ex))
            ey = max(-295.0, min(90.0, ey))

        # 품목별 무게·강성에 맞춰 끌어오기 하강 압력과 순응 스프링 강성을 차등 적용한다.
        if is_pepero_nudge:
            # 순응 제어 처짐으로 상면 위 허공에서 멈추지 않도록 토마토주스와 동일하게 힘 센서(3.5N) 정지 + 18mm 하강 여유를 둔다.
            press_mm, touch_force_n, touch_stiffness_z, drag_speed = 18.0, 3.5, 230.0, 10.0
        elif is_drink_nudge:
            # PET 병 곡면/뎁스 오차로 tz가 실제 상단보다 높게 측정돼도 5.5N 힘 센서가 실제 표면에 닿을 때까지
            # 충분히 내려가도록 최대 30mm 하강 여유를 두고, 바닥 충돌 방지를 위해 바닥+20mm(-95mm)로 하한을 제한한다.
            press_mm, touch_force_n, touch_stiffness_z, drag_speed = 30.0, 5.5, 250.0, 12.0
        else:
            press_mm, touch_force_n, touch_stiffness_z, drag_speed = 1.5, 3.5, 160.0, 10.0
        floor_clearance = 20.0 if is_drink_nudge else 3.0
        contact_z = tz - press_mm
        contact_z = max(
            self._guard.z_min_at(sx, sy) + floor_clearance,
            self._guard.z_min_at(ex, ey) + floor_clearance,
            contact_z,
        )
        transit_z = min(self._guard.bounds["z_max"], max(contact_z + 150.0, 140.0))
        pre_touch_z = min(transit_z, (tz + 30.0) if is_drink_nudge else (contact_z + 35.0))

        nudge_open_mm = 0.0
        nudge_rz = 0.0
        if is_drink_nudge and ty < -335.0:
            # 누운 토마토주스는 닫힌 0mm 끝단으로 누르면 둥근 PET 표면에서 미끄러지므로,
            # 벽과 나란한 방향(드래그 수직축)으로 그리퍼를 70mm 펼쳐 두 고무 패드로 넓게 밀어 끌어온다.
            nudge_open_mm = 70.0
            nudge_rz = 0.0 if abs(ey - sy) >= abs(ex - sx) else 90.0
            ib = getattr(self, "_inbound_box", None) or {}
            xr = ib.get("x_range", [36.1, 425.7])
            yr = ib.get("y_range", [-631.4, -341.3])
            if len(xr) >= 2 and len(yr) >= 2:
                if nudge_rz == 0.0:
                    sx = max(float(xr[0]) + 48.0, min(float(xr[1]) - 48.0, sx))
                    ex = max(float(xr[0]) + 55.0, min(float(xr[1]) - 55.0, ex))
                else:
                    sy = max(float(yr[0]) + 48.0, min(float(yr[1]) - 48.0, sy))
                    ey = max(float(yr[0]) + 55.0, min(float(yr[1]) - 55.0, ey))

        above_start = self._checked_pose([sx, sy, transit_z, nudge_rz])
        pre_touch_start = self._checked_pose([sx, sy, pre_touch_z, nudge_rz])
        touch_start = self._checked_pose([sx, sy, contact_z, nudge_rz])
        touch_end = self._checked_pose([ex, ey, contact_z, nudge_rz])
        above_end = self._checked_pose([ex, ey, transit_z, nudge_rz])
        self.get_logger().info(
            f"[WALL_NUDGE] cat={cat} [{sx:.1f},{sy:.1f}] -> [{ex:.1f},{ey:.1f}] "
            f"pre_z={pre_touch_z:.1f} z={contact_z:.1f} open={nudge_open_mm:.0f}mm rz={nudge_rz:.0f}° "
            f"(raw_z={tz:.1f}, force={touch_force_n:.1f}N)"
        )
        slow_vel, slow_acc = min(self._velocity, drag_speed), min(self._acceleration, drag_speed)

        def soft_touch_and_drag():
            if self._dry_run:
                self._move_linear(touch_start, slow_vel, slow_acc)
                self._move_linear(touch_end, slow_vel, slow_acc)
                return
            self._robot.soft_place_linear_4d(
                touch_start,
                vel=8.0 if is_pepero_nudge else 10.0,
                acc=8.0 if is_pepero_nudge else 10.0,
                force_threshold_n=touch_force_n,
                stiffness_z=touch_stiffness_z,
                stop_check=lambda: self._check_interruption(handle),
                log_fn=self.get_logger().info,
            )
            cur_z = float(self._robot.get_current_pose_4d()[2])
            drag_press = 3.0 if is_drink_nudge else 0.0
            drag_z = max(contact_z, min(tz + 2.0, cur_z - drag_press))
            detail = f"[WALL_NUDGE] pre_z={pre_touch_z:.1f} cur_z={cur_z:.1f} drag_z={drag_z:.1f}"
            if cur_z > tz + 15.0:
                self.get_logger().warning(f"{detail} 상품 높이({tz:.1f}mm) 근처까지 하강하지 못해 드래그를 생략합니다.")
                return
            self.get_logger().info(detail)
            drag_end = self._checked_pose([ex, ey, drag_z, nudge_rz])
            self._move_linear(drag_end, slow_vel, slow_acc)

        steps = [
            ("close_compact", self._gripper.move_mm, (nudge_open_mm, 20.0)),
            ("approach", self._approach, (handle, above_start)),
            ("pre_touch", self._move_linear, (pre_touch_start,)),
            ("soft_drag_inward", soft_touch_and_drag, ()),
            ("retreat", self._move_linear, (above_end,)),
        ]
        for idx, (stage, cmd, args) in enumerate(steps, 1):
            self._step(handle, stage, idx, len(steps), cmd, *args)

    def _resolve_inbound_closeup_target(self, goal) -> tuple[float, float, float]:
        """Determine target (x, y, z) mm inside inbound_box from goal or latest_world3d_meta.json."""
        tp = goal.get("target_pose") or []
        if len(tp) >= 3 and any(abs(float(v)) > 1e-3 for v in tp[:3]):
            return float(tp[0]), float(tp[1]), float(tp[2])

        meta_path = self._config_dir.parent / "data/scans/latest_world3d_meta.json"
        if meta_path.is_file():
            try:
                import json
                meta = json.loads(meta_path.read_text(encoding="utf-8"))
                inb_objs = [
                    o for o in meta.get("objects", [])
                    if isinstance(o.get("center"), (list, tuple)) and len(o["center"]) >= 3
                    and 36.0 <= float(o["center"][0]) <= 426.0
                    and -632.0 <= float(o["center"][1]) <= -341.0
                ]
                if inb_objs:
                    best = max(inb_objs, key=lambda o: (int(o.get("depth_layer", 0)), float(o["center"][2])))
                    cx, cy, cz = (float(v) for v in best["center"][:3])
                    return cx, cy, cz
            except Exception:
                pass
        return 231.0, -486.0, -90.0

    def _closeup_inbound_multiview(self, handle, goal):
        """Move around an inbound object at ~360 mm distance (center + 2 tilted views) for dense 3D capture."""
        import numpy as np
        from scipy.spatial.transform import Rotation

        tx, ty, tz = self._resolve_inbound_closeup_target(goal)
        target = np.array([tx, ty, tz], dtype=np.float64)

        t_g2c = np.array([
            [-0.9991, 0.0403, 0.0147, 32.7531],
            [-0.0404, -0.9992, -0.0004, 78.0294],
            [0.0147, -0.0009, 0.9999, -216.2945],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=np.float64)
        calib_path = self._config_dir / "calibration/T_gripper2camera.npy"
        if calib_path.is_file():
            try:
                t_g2c = np.load(str(calib_path)).astype(np.float64)
            except Exception:
                pass
        t_c2g = np.linalg.inv(t_g2c)

        cam_dist = 360.0
        tilt = radians(18.0)
        s_t, c_t = sin(tilt), cos(tilt)
        view_dirs = [
            np.array([0.0, 0.0, 1.0]),
            np.array([s_t, 0.0, c_t]),
            np.array([0.0, s_t, c_t]),
        ]

        planned_views: list[tuple[list[float], list[float]]] = []
        ref = None if self._dry_run else list(self._robot.get_current_joints())
        for offset_dir in view_dirs:
            cam_pos = target + offset_dir * cam_dist
            cam_z = target - cam_pos
            cam_z /= np.linalg.norm(cam_z)
            up_ref = np.array([0.0, 1.0, 0.0]) if abs(cam_z[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
            cam_x = np.cross(up_ref, cam_z)
            cam_x /= np.linalg.norm(cam_x)
            cam_y = np.cross(cam_z, cam_x)
            t_b2c = np.eye(4, dtype=np.float64)
            t_b2c[:3, 0], t_b2c[:3, 1], t_b2c[:3, 2], t_b2c[:3, 3] = cam_x, cam_y, cam_z, cam_pos
            t_b2g = t_b2c @ t_c2g
            tcp_xyz = t_b2g[:3, 3]
            if tcp_xyz[2] < -15.0:
                continue
            rx, ry, rz = (float(v) for v in Rotation.from_matrix(t_b2g[:3, :3]).as_euler("ZYZ", degrees=True))
            try:
                checked = self._checked_pose([float(tcp_xyz[0]), float(tcp_xyz[1]), float(tcp_xyz[2]), rz])
            except ReorientPlanningError:
                continue
            pose_6d = [checked[0], checked[1], checked[2], rx, ry, rz]
            if self._dry_run:
                planned_views.append(([0.0] * 6, pose_6d))
            else:
                try:
                    q_sol = self._solve_transit_ik(pose_6d, ref)
                    self._check_joint_path_fkin(ref, q_sol)
                except ReorientPlanningError:
                    continue
                planned_views.append((q_sol, pose_6d))
                ref = q_sol

        if not planned_views:
            raise ReorientPlanningError("OUT_OF_REACH", "입고박스 근접 3-View 스캔 자세의 가용 관절 해가 없습니다.")

        scan_vel, scan_acc = self._scan_closeup_speeds()

        self.get_logger().info(
            f"[CLOSEUP_INBOUND] target=({tx:.1f}, {ty:.1f}, {tz:.1f}) views={len(planned_views)}/3"
        )
        scan_ready = self._scan_client is not None and self._scan_client.service_is_ready()
        if not self._call_scan_workspace("multiview_begin:inbound") and scan_ready:
            self.get_logger().warning("근접 다각도 스캔 시작(multiview_begin:inbound) 응답이 실패했습니다.")
        for idx, (q_i, p_i) in enumerate(planned_views, start=1):
            self._check_interruption(handle)
            self._check_live_robot_bounds()
            self.get_logger().info(
                f"근접 스캔 뷰 {idx}/{len(planned_views)}: tcp={[round(v, 1) for v in p_i[:3]]}"
            )
            self._move_joint(q_i, p_i, vel=scan_vel, acc=scan_acc)
            if not self._dry_run:
                sleep(0.2)
            self._check_live_robot_bounds()
            if not self._call_scan_workspace("multiview_add:inbound") and scan_ready:
                self.get_logger().warning(f"근접 다각도 스캔 뷰 {idx} 프레임 추가 실패")
        if not self._call_scan_workspace("multiview_finalize:inbound") and scan_ready:
            self.get_logger().warning("근접 다각도 스캔 통합(multiview_finalize:inbound) 실패")

    def _drag_to_center(self, handle, goal):
        """벽면 근접 물체의 윗면에 7N(<10N) 힘 감지로 소프트 안착한 뒤 마찰로 박스 중앙 쪽으로 끌어온다."""
        t = goal["target_pose"]
        d = goal["dest_pose"]
        px, py = float(t[0]) - 9.5, float(t[1]) - 6.0
        dx, dy = float(d[0]) - 9.5, float(d[1]) - 6.0
        z_surf = float(t[2])
        z_floor_lim = max(self._guard.z_min_at(px, py), self._guard.z_min_at(dx, dy), -135.0)
        z_touch_goal = max(z_floor_lim, z_surf - 35.0)
        z_pre_touch = min(self._guard.bounds["z_max"], max(z_touch_goal + 40.0, z_surf + 10.0))
        z_clear = min(self._guard.bounds["z_max"], max(z_pre_touch + 55.0, 120.0))

        start_above = self._checked_pose([px, py, z_clear, 0.0])
        pre_touch = self._checked_pose([px, py, z_pre_touch, 0.0])
        touch_pose = self._checked_pose([px, py, z_touch_goal, 0.0])
        slow_v = min(self._velocity, 20.0)
        slow_a = min(self._acceleration, 20.0)
        self.get_logger().info(
            f"[DRAG_CENTER] ({px:.1f}, {py:.1f}, surf={z_surf:.1f}, pre={z_pre_touch:.1f}, limit={z_touch_goal:.1f}) -> ({dx:.1f}, {dy:.1f})"
        )
        self._step(handle, "close_pad", 1, 6, self._gripper.move_mm, 0.0, 25.0)
        self._step(handle, "approach", 2, 6, self._approach, handle, start_above)
        self._step(handle, "pre_touch", 3, 6, self._move_linear, pre_touch, slow_v, slow_a)
        self._step(
            handle, "touch", 4, 6,
            lambda: self._robot.soft_place_linear_4d(
                touch_pose, vel=15.0, acc=15.0,
                force_threshold_n=7.0, stiffness_z=250.0,
                stop_check=lambda: self._check_interruption(handle),
                log_fn=self.get_logger().info,
            ),
        )
        actual_z = max(z_floor_lim, float(self._robot.get_current_pose_4d()[2]))
        drag_pose = self._checked_pose([dx, dy, actual_z, 0.0])
        retreat_pose = self._checked_pose([dx, dy, z_clear, 0.0])
        self._step(handle, "drag", 5, 6, self._move_linear, drag_pose, slow_v, slow_a)
        self._step(handle, "retreat", 6, 6, self._move_linear, retreat_pose, slow_v, slow_a)

    def _call_scan_workspace(self, zone: str, timeout_sec: float = 3.0) -> bool:
        client = getattr(self, "_scan_client", None)
        if client is None or not client.service_is_ready():
            return False
        try:
            future = client.call_async(ScanWorkspace.Request(zone=zone, run_vlm_inspection=False))
            deadline = monotonic() + timeout_sec
            while not future.done():
                if monotonic() >= deadline:
                    return False
                sleep(0.02)
            result = future.result()
            return bool(result is not None and result.success)
        except Exception as exc:
            self.get_logger().warning(f"3D 스캔 서비스({zone}) 호출 실패: {exc}")
            return False

    def _execute_multiview_scan_pose(self, handle, joints, pose, scan_vel, scan_acc, action="scan_pose"):
        enabled = getattr(self, "_multiview_scan_enabled", True)
        if not enabled:
            self._move_joint(joints, pose, vel=scan_vel, acc=scan_acc)
            return

        if action == "scan_global_pose":
            abs_key, max_views, zone_tag = "scan_global_multiview_joint_deg", 15, "global"
        elif action == "scan_inbound_pose":
            abs_key, max_views, zone_tag = "scan_inbound_multiview_joint_deg", 3, "inbound"
        else:
            abs_key, max_views, zone_tag = "scan_multiview_joint_deg", 3, "display"

        abs_views = self._guard.poses.get(abs_key)
        offsets = self._guard.poses.get("scan_multiview_offsets_joint_deg")

        target_views: list[tuple[list[float], object]] = []
        if isinstance(abs_views, (list, tuple)) and len(abs_views) > 1:
            sliced = [q for q in abs_views[:max_views] if isinstance(q, (list, tuple)) and len(q) == 6]
            for idx_v, q in enumerate(sliced):
                is_last = idx_v == len(sliced) - 1
                target_joints = [float(v) for v in (joints if is_last else q)]
                target_joints[5] = max(self._guard.j6_min_deg, min(self._guard.j6_max_deg, target_joints[5]))
                is_center = is_last or all(abs(a - b) < 1e-3 for a, b in zip(target_joints, joints))
                target_views.append((target_joints, pose if is_center else None))
        elif action == "scan_pose" and isinstance(offsets, (list, tuple)) and len(offsets) > 1:
            raw_offsets = [list(map(float, o)) for o in offsets[:3] if isinstance(o, (list, tuple)) and len(o) == 6]
            non_zero = [o for o in raw_offsets if any(abs(v) >= 1e-6 for v in o)]
            zero_offsets = [o for o in raw_offsets if all(abs(v) < 1e-6 for v in o)]
            for offset in non_zero + zero_offsets:
                target_joints = [float(j) + dj for j, dj in zip(joints, offset)]
                target_joints[5] = max(self._guard.j6_min_deg, min(self._guard.j6_max_deg, target_joints[5]))
                is_center = all(abs(dj) < 1e-6 for dj in offset)
                target_views.append((target_joints, pose if is_center else None))

        if len(target_views) <= 1:
            self._move_joint(joints, pose, vel=scan_vel, acc=scan_acc)
            return

        add_cmd = "multiview_add:inbound" if action == "scan_inbound_pose" else "multiview_add"

        if action == "scan_global_pose":
            home_j = self._guard.poses.get("home_joint_deg")
            home_p = self._guard.poses.get("home_cartesian")
            if isinstance(home_j, (list, tuple)) and len(home_j) == 6 and home_p is not None:
                cur_j = list(self._robot.get_current_joints())
                if any(abs(float(a) - float(b)) > 3.0 for a, b in zip(cur_j, home_j)):
                    home_z = float(home_p[2])
                    cur_pose = self._robot.get_current_pose_6d()
                    if cur_pose[2] < home_z - 5.0:
                        self._raise_for_approach(handle, [*cur_pose[:2], max(home_z, 220.0), cur_pose[5]], vel=scan_vel, acc=scan_acc)
                    self._move_joint([float(v) for v in home_j], home_p, vel=scan_vel, acc=scan_acc)

        self._call_scan_workspace(f"multiview_begin:{zone_tag}")
        for idx, (target_joints, target_pose) in enumerate(target_views, start=1):
            self._check_interruption(handle)
            self.get_logger().info(f"다각도 스캔 뷰 {idx}/{len(target_views)} ({action}) 이동: {[round(v, 1) for v in target_joints]}")
            self._move_joint(target_joints, target_pose, vel=scan_vel, acc=scan_acc)
            if not self._dry_run and self._scan_settle_sec > 0.0:
                sleep(self._scan_settle_sec)
            self._call_scan_workspace(add_cmd)
        self._call_scan_workspace(f"multiview_finalize:{zone_tag}")

    def _execute_task(self, handle):
        started = monotonic()
        request = handle.request
        action = request.action_type
        goal = {
            "action_type": action, "product_category": request.product_category,
            "target_pose": list(request.target_pose), "dest_pose": list(request.dest_pose),
            "grasp_width_mm": request.grasp_width_mm, "grasp_force_n": request.grasp_force_n,
            "grasp_point_base": list(getattr(request, "grasp_point_base", [0.0, 0.0, 0.0, 0.0])),
            "approach_vec": list(getattr(request, "approach_vec", [0.0, 0.0, 0.0])),
        }
        self.get_logger().info(
            f"작업 시작: action={action}, category={request.product_category}, "
            f"target={goal['target_pose']}, dest={goal['dest_pose']}"
        )
        grasp = None
        code, stopped = "OK", False
        with self._state:
            owns_robot = self._active_goal is handle
        try:
            if not owns_robot:
                raise TaskFailure("BUSY", False)
            self._check_interruption(handle)
            if action in {"home", "scan_pose", "scan_front_pose", "scan_inbound_pose", "scan_global_pose"}:
                if (action == "scan_front_pose" and not self._dry_run
                        and not self._guard.poses.get("scan_front_pose_calibrated", False)):
                    self.get_logger().warning(
                        "진열대 정면 스캔 자세(scan_front_pose)가 실측 교시되지 않았습니다. teach_zones 8번으로 저장하세요."
                    )
                    raise TaskFailure("INVALID_ACTION", False)
                pose_key = "scan_pose" if action == "scan_global_pose" else action
                joints = self._guard.poses.get(f"{pose_key}_joint_deg")
                pose = self._guard.poses.get(f"{pose_key}_cartesian")
                if joints is None or pose is None:
                    raise TaskFailure("INVALID_ACTION", False)
                if action in {"scan_pose", "scan_inbound_pose", "scan_global_pose"}:
                    scan_vel, scan_acc = self._scan_speeds()
                    self._step(
                        handle, action, 1, 1,
                        lambda: self._execute_multiview_scan_pose(
                            handle, joints, pose, scan_vel, scan_acc, action=action,
                        ),
                    )
                elif action == "home":
                    home_vel, home_acc = self._home_speeds()
                    with self._state:
                        self._check_interruption(handle)
                    handle.publish_feedback(ExecuteRobotTask.Feedback(stage=action, progress=1.0))
                    if self._dry_run and self._step_delay:
                        sleep(self._step_delay)
                    self._move_joint(joints, pose, vel=home_vel, acc=home_acc)
                    with self._state:
                        self._check_interruption(handle)
                    self._check_live_robot_bounds()
                else:
                    front_vel, front_acc = self._scan_speeds()
                    self._step(handle, action, 1, 1, self._move_joint, joints, pose, vel=front_vel, acc=front_acc)
            elif action == "scan_flip_pose":
                self._scan_flip_pose(handle)
            elif action in ("align_drink", "align_pepero"):
                self._align_display_product(handle, goal)
            elif action == "align_postick":
                self._align_postick(handle, goal)
            elif action == "closeup_inspect":
                self._closeup_inspect(handle, goal)
            elif action == "closeup_inbound_pose":
                self._step(handle, action, 1, 1, lambda: self._closeup_inbound_multiview(handle, goal))
            elif action == "drag_to_center":
                self._drag_to_center(handle, goal)
            elif action == "nudge_from_wall":
                self._nudge_from_wall(handle, goal)
            elif action in TRANSFER_ACTIONS or action == "reorient":
                try:
                    grasp = self._grasp.plan_grasp(
                        request.product_category, request.grasp_width_mm, request.grasp_force_n,
                    )
                except ValueError as exc:
                    raise TaskFailure("INVALID_GRASP", False) from exc
                self._execute_grasp_task(handle, action, goal, grasp)
            else:
                raise TaskFailure("INVALID_ACTION", False)
        except TaskFailure as exc:
            code, stopped = exc.code, exc.stopped_for_safety
        except ReorientPlanningError as exc:
            code, stopped = exc.error_code, True
            self.get_logger().warning(f"로봇 작업 계획 거부 ({code}): {exc}")
        except Exception as exc:
            try:
                self._check_interruption(handle)
            except TaskFailure as interruption:
                code, stopped = interruption.code, interruption.stopped_for_safety
            else:
                self.get_logger().error(f"로봇 작업 실행 실패 ({exc})")
                if isinstance(exc, MotionUnreachableError):
                    code, stopped = "OUT_OF_REACH", True
                elif isinstance(exc, GripperSafetyLatchError):
                    code, stopped = "GRIPPER_SAFETY_LATCH", True
                else:
                    code, stopped = "INTERNAL_ERROR", False

        if owns_robot:
            try:
                self._final_pose = self._robot.get_current_pose_4d()
            except Exception as exc:
                self.get_logger().error(f"최종 자세 읽기 실패 ({exc})")
                if code == "OK":
                    code = "INTERNAL_ERROR"
        final_pose = list(self._final_pose)
        code, stopped = self._finish_goal(handle, code, stopped)
        result = ExecuteRobotTask.Result(
            success=code == "OK", stopped_for_safety=stopped, error_code=code, final_pose=final_pose,
        )
        self.get_logger().info(
            f"작업 종료: action={action}, success={result.success}, error_code={code}, final_pose={final_pose}"
        )
        if self._blackbox is not None:
            try:
                self._blackbox.log(
                    task_id=bytes(handle.goal_id.uuid).hex(), action_type=action,
                    product_category=request.product_category, goal=goal, grasp_plan=grasp,
                    success=result.success, stopped_for_safety=stopped, error_code=code,
                    final_pose=final_pose, duration_ms=(monotonic() - started) * 1000,
                )
            except OSError as exc:
                self.get_logger().error(f"블랙박스 기록 실패 ({exc})")
        return result


def main(args=None):
    rclpy.init(args=args)
    executor = MultiThreadedExecutor(num_threads=4)
    node = None
    try:
        node = ExecutorNode()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
        try:
            executor.shutdown()
        finally:
            if node is not None:
                node.destroy_node()
