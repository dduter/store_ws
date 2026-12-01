from math import atan2, cos, degrees, hypot, isfinite, radians, sin
from pathlib import Path
from threading import RLock
from time import monotonic, sleep

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from store_interfaces.action import ExecuteRobotTask
from store_interfaces.msg import NodeHealth

from ..core.blackbox_log import BlackboxLogger
from ..core.grasp_planner import GraspPlanner
from ..core.reorient_motion import (
    ReorientPlanningError, plan_back_tilt_vertical_flip, plan_edge_pivot_flip,
    camera_orbit_options, plan_camera_orbit_scan,
    plan_gentle_flip, plan_in_place_yaw_90, plan_long_axis_roll_90,
    plan_reorient, plan_two_stage_flip,
)
from ..core.safety_guard import SafetyGuard, load_settings
from ..hardware.dsr_interface import DoosanRobotInterface, MotionUnreachableError, linear_j6_delta
from ..hardware.rg2_gripper import RG2Gripper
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
        settings = load_settings(config_dir / "control_params.yaml")
        workspace = load_settings(config_dir / "workspace_zones.yaml")
        motion = settings["motion"]
        self._dry_run = self.declare_parameter("dry_run", motion["dry_run"]).value
        self._step_delay = self.declare_parameter(
            "step_delay_sec", float(settings.get("mock_robot", {}).get("step_delay_sec", 0.15)),
        ).value
        if not isfinite(self._step_delay) or self._step_delay < 0:
            raise ValueError("단계 대기 시간은 유한한 0 이상의 값이어야 합니다.")
        self._velocity = self.declare_parameter("velocity", float(motion["default_velocity"])).value
        self._acceleration = self.declare_parameter(
            "acceleration", float(motion["default_acceleration"]),
        ).value
        self._slow_velocity = float(motion.get("slow_velocity", 30.0))
        self._slow_acceleration = float(motion.get("slow_acceleration", 30.0))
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
        speeds = (self._velocity, self._acceleration, self._slow_velocity, self._slow_acceleration)
        if not all(isfinite(value) and value > 0 for value in speeds):
            raise ValueError("속도와 가속도는 유한한 양수여야 합니다.")
        self._check_grip = self.declare_parameter("check_grip_detection", True).value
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
        self._grasp = GraspPlanner(config_dir / "products_catalog.yaml")
        self._state = RLock()
        self._busy = False
        self._remote_override = False
        self._saw_remote_pub = False
        self._active_goal = None
        self._stop_reason = None
        self._stop_fault = False
        self._stop_futures = []
        self._callback_group = ReentrantCallbackGroup()
        self._stop_group = ReentrantCallbackGroup()
        self._stop_client = None
        robot = workspace["robot"]
        if not self._dry_run:
            from dsr_msgs2.srv import MoveStop

            robot_id = robot["robot_id"].strip("/")
            self._stop_request = MoveStop.Request
            self._stop_client = self.create_client(
                MoveStop, f"/{robot_id}/dsr_controller2/motion/move_stop",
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
        self._robot = DoosanRobotInterface(
            **robot, home_cartesian=self._guard.poses["home_cartesian"],
            home_joint_deg=self._guard.poses["home_joint_deg"],
            dry_run=self._dry_run, dsr_node=self._dsr_node,
            arrival_tolerance_mm=motion.get("arrival_tolerance_mm", 15.0),
            arrival_angle_tolerance_deg=motion.get("arrival_angle_tolerance_deg", 10.0),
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

    def _check_interruption(self, goal_handle):
        with self._state:
            if self._stop_reason == "emergency" or self._guard.is_emergency_stopped():
                raise TaskFailure("CANCELED", True)
            if (self._stop_reason in {"cancel", "remote"} or self._remote_override
                    or goal_handle.is_cancel_requested):
                raise TaskFailure("CANCELED", False)

    def _step(self, handle, stage, index, total, command, *args):
        with self._state:
            self._check_interruption(handle)
        handle.publish_feedback(ExecuteRobotTask.Feedback(stage=stage, progress=index / total))
        if self._dry_run and self._step_delay:
            sleep(self._step_delay)
        with self._state:
            self._check_interruption(handle)
        try:
            command(*args)
        except TaskFailure as exc:
            if exc.code == "J6_LIMIT_VIOLATION":
                self.get_logger().warning(f"J6 차단: stage={stage}")
            raise
        with self._state:
            self._check_interruption(handle)

    def _checked_pose(self, pose):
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

    def _raise_for_approach(self, handle, pose, move_6d=None, *, raise_at_same_xy=False):
        current = self._robot.get_current_pose_6d()
        if current[2] < pose[2] and (raise_at_same_xy or current[:2] != pose[:2]):
            # 현재 XY에서 먼저 상승한 뒤 목표 XY로 이동합니다.
            vertical = self._checked_pose([*current[:2], pose[2], current[5]])
            self._check_interruption(handle)
            if move_6d is None:
                self._robot.move_linear_4d(
                    vertical, self._velocity, self._acceleration, rx=current[3], ry=current[4],
                )
            else:
                move_6d([*vertical[:3], *current[3:]])

    def _approach(self, handle, pose):
        self._raise_for_approach(handle, pose)
        self._check_interruption(handle)
        current = self._robot.get_current_pose_6d()
        pose_6d = [*pose[:3], 0.0, 180.0, pose[3]]
        reference = self._robot.get_current_joints()
        joints = self._approach_joint_target(pose_6d, current, reference)
        if joints is None:
            self._move_linear(pose)
            return
        if not self._dry_run:
            self._check_joint_path_fkin(reference, joints)
        self._move_joint(joints, pose_6d)
        if not self._dry_run:
            self._robot.verify_cartesian_arrival(pose_6d)

    def _approach_joint_target(self, pose, current, reference):
        tilted = abs(abs(current[4]) - 180.0) > 5.0
        if not tilted:
            if self._dry_run:
                return None
            try:
                cur_j6, pred_j6 = self._robot.predict_linear_j6(pose)
            except MotionUnreachableError:
                pass
            else:
                if abs(pred_j6 - cur_j6) <= 180.0:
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
            raise ReorientPlanningError("OUT_OF_REACH", "transit의 연속 관절 해가 없습니다.")
        return joints

    def _transit_to_6d(self, handle, pose, max_vel=25.0, max_acc=25.0):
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
        if self._check_grip and not self._gripper.is_grip_detected():
            self._step(handle, "grasp_fail_retreat", 0, 1, retreat or self._move_linear, above_target)
            self._step(handle, "grasp_fail_release", 1, 1, self._gripper.open_mm,
                       grasp.open_width_mm, grasp.grasp_force_n)
            raise TaskFailure("GRASP_FAIL", True)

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
                self._checked_pose([predicted[0], predicted[1], check_z, predicted[5]])
                if check_clearance is not None:
                    check_clearance(predicted)
            elif not self._dry_run:
                raise ReorientPlanningError("OUT_OF_REACH", "관절 이동 경로의 정기구학을 확인할 수 없습니다.")

    def _execute_back_tilt_vertical_flip(self, handle, target, grasp, open_args, move_args):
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
            (180.0, 120.0, 120.0, 175.0, 140.0, 220.0)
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
        self._check_joint_path_fkin(j_mid, j_retreat)

        speeds = (
            min(self._velocity, self._slow_velocity),
            min(self._acceleration, self._slow_acceleration),
        )

        def move_joint(joints, sim_pose=None):
            robot.move_joint(joints, *speeds)
            if self._dry_run and sim_pose is not None:
                robot.set_simulated_reference_pose(sim_pose)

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
            self._step(handle, release.stage, 9, total, self._gripper.open_mm, *open_args)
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

        total = 10
        self._step(handle, "open_gripper", 1, total, self._gripper.open_mm, *open_args)
        self._step(handle, approach.stage, 2, total, approach_back)
        self._step(handle, descend.stage, 3, total, move_joint, j_grp, grp_6d)
        self._step(handle, grip.stage, 4, total, self._gripper.move_mm, *move_args)
        self._verify_grasp(handle, grasp, j_app, retreat=lambda joints: move_joint(joints, app_6d))
        self._step(handle, lift.stage, 5, total, move_joint, j_app, app_6d)
        self._step(handle, mid.stage, 6, total, move_joint, j_mid, mid_6d)
        self._step(handle, flip.stage, 7, total, move_joint, j_end, end_6d)
        self._step(handle, release.stage, 8, total, self._gripper.open_mm, *open_args)
        self._step(handle, reverse.stage, 9, total, move_joint, j_mid, mid_6d)
        self._step(handle, retreat.stage, 10, total, move_joint, j_retreat, retreat_6d)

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

    def _execute_grasp_task(self, handle, action, goal, grasp):
        if action == "reorient" and grasp.reorient_mode not in {
            "edge_pivot_flip", "gentle_flip", "two_stage_flip", "in_place_yaw_180", "flip_180_in_place",
            "back_tilt_vertical_flip", "in_place_yaw_90", "long_axis_roll_90", "camera_orbit_scan",
        }:
            raise TaskFailure("INVALID_ACTION", False)
        target = self._checked_pose(goal["target_pose"])
        if action == "reorient" and grasp.reorient_mode == "camera_orbit_scan":
            self._execute_camera_orbit_scan(handle, target)
            return
        source_z = target[2]
        is_flip_zone_target = (
            self._flip_zone is not None
            and abs(target[0] - float(self._flip_zone[0])) <= 120.0
            and -110.0 <= (target[1] - float(self._flip_zone[1])) <= 270.0
        )
        # Flip Zone 수직 카메라(scan_flip_pose)의 실측 +27mm 깊이 편차 보정:
        # 테이블 바닥(-23.8mm) 위 빼빼로 윗면(-0.8mm)이 +26mm로 측정되므로 실기에서 -27mm를 빼
        # 검증된 파지·뒤집기 높이(-15.5 ~ -16.0mm)와 일치시킨다(수동 Z<=0 입력·dry_run은 미적용).
        flip_cam_z_bias = 27.0 if (
            not self._dry_run and self._apply_depth and is_flip_zone_target and source_z > 0.0
        ) else 0.0
        if self._apply_depth:
            z_floor = self._guard.z_min_at(target[0], target[1])
            # reorient(back_tilt_vertical_flip 등)는 관절 보간 FK 미세 오차(0.1mm)로 Z_MIN_VIOLATION이
            # 나지 않도록 z_min보다 2.0mm 여유(-16.0mm)를 둔다.
            if action == "reorient" and not self._dry_run:
                z_floor += 2.0
            target[2] = max(
                z_floor,
                source_z - flip_cam_z_bias - grasp.grasp_depth_offset_mm,
            )
        target = self._checked_pose(target)
        open_args = (grasp.open_width_mm, grasp.grasp_force_n)
        move_args = (grasp.grasp_width_mm, grasp.grasp_force_n)
        if action == "reorient":
            if flip_cam_z_bias > 0.0:
                # scan_flip_pose의 base_rz(Base XY 반시계각)를 Doosan 하향 ZYZ(0,180,rz) 부호(-rz)로 변환한다.
                # (미변환 시 포스틱 136.5mm 코너 오프셋이 2*|rz|만큼 어긋나 19°에서 90mm 빗나감)
                target[3] = 180.0 if abs(abs(target[3]) - 180.0) < 1e-6 else (-target[3])
            self.get_logger().info(
                f"[REORIENT_EXEC] cat={grasp.category} mode={grasp.reorient_mode} "
                f"raw_z={source_z:.1f} bias={flip_cam_z_bias:.1f} -> "
                f"target={[round(v, 2) for v in target]} "
                f"open={open_args[0]} grasp={move_args[0]} force={move_args[1]}"
            )
            if grasp.reorient_mode == "back_tilt_vertical_flip":
                self._execute_back_tilt_vertical_flip(handle, target, grasp, open_args, move_args)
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

        from_tilted_scan = abs(abs(self._robot.get_current_pose_6d()[4]) - 180.0) > 5.0

        def apply_pick_offset(pose, *, apply_depth=False):
            nonlocal corner_flipped
            ox, oy, yaw_off = grasp.pick_offset_x_mm, grasp.pick_offset_y_mm, grasp.pick_yaw_offset_deg
            bx, by, bz, brz = pose[0], pose[1], source_z if apply_depth else pose[2], pose[3]
            if apply_depth and self._apply_depth and by < -335.0 and (
                from_tilted_scan or grasp.category == "pepero_almond"
            ):
                if standing_drink_pick:
                    # 세운 주스의 앞·뒤 빗나감이 관찰된 Y 보정값(0, -27mm)의 중간값을 적용합니다.
                    bx -= 5.0
                    by -= 14.0
                elif lying_inbound_drink:
                    # 누운 토마토주스는 핸드아이 X 편차를 실측 기준(-9.5mm)으로 보정합니다.
                    bx -= 9.5
                    by -= 27.0
                    bz -= 25.0
                elif grasp.category == "pepero_almond":
                    # 12:24(bx=0 -> 왼쪽 모서리) / 12:31(bx=-20 -> 오른쪽 모서리) 정중앙 실측
                    # 누운 토마토주스와 동일한 베이스 핸드아이 X 편차(-9.5mm) + ref_depth 기준 Y/Z 보정
                    bx -= 9.5
                    by -= 6.0
                    bz -= 30.0
                elif grasp.category == "product_back":
                    # 미상 뒷면 상품도 실측 베이스 X 편차(-9.5mm)를 적용해 Flip Zone 이송 파지 정확도를 확보합니다.
                    bx -= 9.5
                    by -= 15.0
                    bz -= 25.0
                else:
                    # 입고상자 바닥 높이 상품은 3D 핸드아이 편차(-27.5, -27.0, -25.0mm)를 보정합니다.
                    bx -= 27.5
                    by -= 27.0
                    bz -= 25.0
                if directed_package or lying_inbound_drink:
                    brz = 180.0 if abs(abs(brz) - 180.0) < 1e-6 else (-brz)
                else:
                    brz = -90.0 if abs(brz - 90.0) < 1e-6 else (-brz)
            elif apply_depth and self._apply_depth and flip_cam_z_bias > 0.0:
                # Flip Zone 수직 스캔(scan_flip_pose) 후 진열대 이송 파지:
                # 포스틱은 봉지 중앙(높이 57mm)이 아니라 바닥(-23.8mm)에 납작 붙은 실링 코너를 수직 집으므로
                # 코너 파지 높이(-10.0mm, 바닥 대비 13.8mm 여유)를 사용한다.
                if grasp.category == "postick":
                    bz = -10.0 + grasp.grasp_depth_offset_mm
                else:
                    bz -= flip_cam_z_bias
                if directed_package or lying_inbound_drink:
                    brz = 180.0 if abs(abs(brz) - 180.0) < 1e-6 else (-brz)
                else:
                    brz = -90.0 if abs(brz - 90.0) < 1e-6 else (-brz)
            elif apply_depth and self._apply_depth and grasp.category == "pepero_almond" and by > 100.0 and source_z >= 120.0:
                # 3단 진열대 빼빼로: fresh_scan 적용 후 X는 실측 오차 0.4mm(497.7 vs 498.1)로 정확하므로
                # bx 오프셋 없이 Y 시차(-30mm)와 선반 높이(Z=168.3mm)만 보정한다.
                # 경사 scan_pose 원근 왜곡으로 정렬된 빼빼로가 ±22° 틀어져 보이는 현상을 막기 위해
                # |brz| <= 30°는 선반 정렬각(0°)으로 스냅한다.
                by -= 30.0
                bz = 168.3 + grasp.grasp_depth_offset_mm
                if abs(brz) <= 30.0:
                    brz = 0.0
                else:
                    brz = 180.0 if abs(abs(brz) - 180.0) < 1e-6 else (-brz)
            elif apply_depth and self._apply_depth and grasp.category == "postick" and by >= -335.0 and source_z < 100.0:
                # 1단 진열대 포스틱: 봉지 모서리 안쪽을 테이블 바닥 높이(Z=15mm)까지 깊게 집어 들기 중 미끄러짐을 방지합니다.
                ox, oy = 55.0, -85.0
                bz = 15.0 + grasp.grasp_depth_offset_mm

            def compute_offset_xy_rz(yaw_deg):
                if ox == 0.0 and oy == 0.0 and yaw_off == 0.0:
                    return bx, by, yaw_deg
                rz_rad = radians(yaw_deg)
                return (
                    bx + ox * cos(rz_rad) + oy * sin(rz_rad),
                    by - ox * sin(rz_rad) + oy * cos(rz_rad),
                    (yaw_deg + yaw_off + 180.0) % 360.0 - 180.0,
                )

            px, py, prz = compute_offset_xy_rz(brz)
            # 포스틱 등 코너 오프셋 파지 시 바깥쪽 코너가 고공 이동 반경(550mm) 또는 상자 벽을 벗어나면
            # 180° 반대쪽(로봇 몸체 쪽) 코너를 자동 선택합니다.
            if (
                apply_depth
                and (grasp.pick_offset_x_mm != 0.0 or grasp.pick_offset_y_mm != 0.0)
                and by < -335.0
                and hypot(px, py) > 550.0
            ):
                alt_brz = brz - 180.0 if brz >= 0.0 else brz + 180.0
                alt_px, alt_py, alt_prz = compute_offset_xy_rz(alt_brz)
                if hypot(alt_px, alt_py) < hypot(px, py):
                    px, py, prz = alt_px, alt_py, alt_prz
                    corner_flipped = grasp.category == "postick"

            pz = pose[2]
            if apply_depth and self._apply_depth:
                if standing_drink_pick and by < -335.0:
                    # 병뚜껑이 RG2 안전 버튼에 닿지 않도록 파지 높이를 올립니다.
                    pz = max(self._guard.z_min_at(px, py), 55.0, bz - 5.0)
                else:
                    # 누운 병 몸통의 중심 깊이를 적용해 상자 바닥과의 간섭을 줄입니다.
                    if lying_inbound_drink:
                        depth_off = 23.0
                    elif grasp.category == "drink_lying":
                        depth_off = 10.0
                    else:
                        depth_off = grasp.grasp_depth_offset_mm
                    pz = max(
                        self._guard.z_min_at(px, py),
                        -103.0 if lying_inbound_drink else -999.0,
                        bz - depth_off,
                    )
            return self._checked_pose([px, py, pz, prz])

        is_drink = grasp.category in ("drink", "drink_lying", "drink_standing")
        lying_inbound_drink = is_drink and target[1] < -335.0 and source_z < -10.0
        standing_drink_pick = (
            is_drink
            and (
                (target[1] < -335.0 and (
                    source_z >= 0.0 or (grasp.category == "drink_standing" and source_z >= -10.0)
                ))
                or (grasp.category != "drink_lying" and source_z >= 15.0 and target[1] >= -335.0)
            )
        )
        directed_package = grasp.category in ("postick", "pepero_almond")
        corner_flipped = False
        target = apply_pick_offset(target, apply_depth=True)
        dest_pose = self._checked_pose(goal["dest_pose"])
        is_disposal_drop = dest_pose[0] >= 450.0 and dest_pose[1] <= -340.0
        if is_disposal_drop and (grasp.pick_offset_x_mm != 0.0 or grasp.pick_offset_y_mm != 0.0):
            # 폐기통 투하 시 코너 오프셋이 외곽 반경(760mm) 밖으로 밀리지 않도록 폐기통 중심에 투하합니다.
            destination = self._checked_pose([
                dest_pose[0], dest_pose[1], dest_pose[2],
                (dest_pose[3] + grasp.pick_yaw_offset_deg + 180.0) % 360.0 - 180.0,
            ])
        else:
            if corner_flipped:
                # 반대 코너를 잡으면 배치 오프셋도 같은 코너를 기준으로 계산한다.
                dest_pose[3] = dest_pose[3] - 180.0 if dest_pose[3] >= 0.0 else dest_pose[3] + 180.0
            destination = apply_pick_offset(dest_pose)
        dest_base_z = destination[2]
        lay_down = standing_drink_pick and self._flip_zone is not None and hypot(
            destination[0] - self._flip_zone[0], destination[1] - self._flip_zone[1],
        ) <= 55.0
        effective_place_offset = grasp.place_z_offset_mm
        if lay_down or (standing_drink_pick and effective_place_offset == 0.0):
            effective_place_offset = 160.0
        elif lying_inbound_drink and dest_base_z >= 50.0:
            effective_place_offset = 7.0
        elif is_drink and not standing_drink_pick and effective_place_offset == 0.0:
            # Ø63 mm 병의 중심을 배치면보다 35 mm 높게 유지합니다.
            effective_place_offset = 35.0
        if effective_place_offset > 0.0:
            place_z = dest_base_z + effective_place_offset
            if place_z > self._guard.bounds["z_max"]:
                raise ReorientPlanningError("OUT_OF_REACH", "투하 높이가 작업 범위를 벗어났습니다.")
            destination = self._checked_pose([
                destination[0], destination[1], place_z, destination[3],
            ])
        effective_source_z = (
            target[2]
            if (grasp.category == "pepero_almond" and target[1] > 100.0 and source_z >= 120.0)
            else source_z
        )
        transit_z = self._guard.safe_transit_z(max(effective_source_z, dest_base_z))
        if standing_drink_pick:
            transit_z = min(self._guard.bounds["z_max"], max(transit_z, 240.0))
        elif lying_inbound_drink and dest_base_z >= 50.0:
            transit_z = min(transit_z, dest_base_z + 60.0)
        elif grasp.category == "pepero_almond" and max(effective_source_z, dest_base_z) >= 120.0:
            cap_offset = 30.0 if hypot(target[0], target[1]) >= 635.0 else 45.0
            transit_z = min(transit_z, max(effective_source_z, dest_base_z) + cap_offset)
        if grasp.pick_transit_z_mm is not None:
            # 포스틱 310mm 고공 이동은 1단→폐기통(2단 선반 넘기) 전용이며,
            # 입고상자(Y<-335) 출발 시에는 260mm로 유지해 M0609 IK 도달 한계를 지킨다.
            eff_transit = (
                min(grasp.pick_transit_z_mm, 260.0)
                if (grasp.category == "postick" and target[1] < -335.0 and not is_disposal_drop)
                else grasp.pick_transit_z_mm
            )
            transit_z = min(self._guard.bounds["z_max"], max(transit_z, eff_transit))
        if destination[2] > transit_z:
            if grasp.pick_transit_z_mm is not None:
                raise ReorientPlanningError("OUT_OF_REACH", "투하 높이가 상품 이동 높이를 초과합니다.")
            transit_z = self._guard.safe_transit_z(max(source_z, destination[2]))

        def wrap_rz(angle):
            return (angle + 180.0) % 360.0 - 180.0

        # 우측 외곽 폐기통 구역(X>=450, Y<=-340, r>=595mm) 또는 외곽 진열대(r>=660mm) 고공 이동(Z>=120mm, transit>=200mm) 시
        # 수직 팔꿈치 특이점·도달 한계 회피를 위해 손목을 바깥으로 25° 기울입니다.
        outer_dest_tilt = (
            destination[0] >= 450.0
            and (destination[1] <= -340.0 or hypot(destination[0], destination[1]) >= 660.0)
            and (destination[2] >= 120.0 or is_disposal_drop)
            and hypot(destination[0], destination[1]) >= 595.0
            and transit_z >= 200.0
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
            abv_t = [*t_pose[:2], transit_z, 0.0, 180.0, t_pose[3]]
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
            or is_disposal_drop
            or (grasp.pick_yaw_offset_deg != 0.0 and abs(target[3]) > 90.0)
        ):
            if is_disposal_drop:
                # 폐기통 투하는 최종 각도 제약이 없으므로 파지/투하 각도 조합을 넓게 탐색합니다.
                offsets = [
                    (t, d) for t in (0.0, 180.0) for d in (0.0, 180.0, 90.0, -90.0) if t or d
                ]
            elif lying_inbound_drink or directed_package:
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
            self.get_logger().warning(
                f"J6 차단: stage=transfer_precheck, "
                f"limits_deg=({self._guard.j6_min_deg}, {self._guard.j6_max_deg}), "
                f"target={target}, destination={destination}, transit_z={transit_z}, "
                f"rejected_candidates(target_rz, destination_rz, side_sign, detail)={rejected_candidates}"
            )
            error_code = "J6_LIMIT_VIOLATION" if any(
                isinstance(detail, dict) for _, _, _, detail in rejected_candidates
            ) else "OUT_OF_REACH"
            raise TaskFailure(error_code, True)
        self.get_logger().info(
            f"[PICK_EXEC] cat={grasp.category} raw_target={[round(v, 2) for v in goal['target_pose']]} "
            f"-> final_target={[round(v, 2) for v in target]} "
            f"dest={[round(v, 2) for v in destination]} j6_flipped={j6_flipped}"
        )

        # drink_lying의 50mm/0mm/40N은 플립존 뚜껑 굴리기(reorient) 전용이므로,
        # 일반 이송(pick_place) 시에는 Ø63mm 몸통 파지 규격(85mm / 20mm / 40N)을 사용합니다.
        if lying_inbound_drink:
            transfer_open, transfer_width, transfer_force = 95.0, 47.0, 28.0
        elif grasp.category == "drink_lying":
            transfer_open = 85.0 if not goal.get("grasp_width_mm") else grasp.open_width_mm
            transfer_width = 20.0 if not goal.get("grasp_width_mm") else grasp.grasp_width_mm
            transfer_force = 40.0 if not goal.get("grasp_force_n") else grasp.grasp_force_n
        else:
            transfer_open = grasp.open_width_mm
            transfer_width = grasp.grasp_width_mm
            transfer_force = (
                grasp.pick_grasp_force_n if grasp.pick_grasp_force_n is not None else grasp.grasp_force_n
            )
        open_args = (transfer_open, transfer_force)
        move_args = (transfer_width, transfer_force)
        above_target = self._checked_pose([*target[:2], transit_z, target[3]])
        above_destination = self._checked_pose([*destination[:2], transit_z, destination[3]])
        if outer_dest_tilt:
            d_ori = dest_zyz(destination)
            transit_step = ("transit", self._move_linear_6d, (handle, [*above_destination[:3], *d_ori]))
            place_step = ("place", self._move_linear_6d, (handle, [*destination[:3], *d_ori]))
            retreat_step = ("retreat", self._move_linear_6d, (handle, [*above_destination[:3], *d_ori]))
        else:
            transit_step = ("transit", self._move_linear, (above_destination,))
            place_args = (
                (destination, min(self._velocity, 20.0), min(self._acceleration, 20.0))
                if (lying_inbound_drink and dest_base_z >= 50.0) else (destination,)
            )
            place_step = ("place", self._move_linear, place_args)
            retreat_step = ("retreat", self._move_linear, (above_destination,))
        if not self._dry_run:
            transit_step = ("transit", self._transit_to_6d, (handle, [
                *above_destination[:3], *dest_zyz(destination),
            ]))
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
        steps = [
            ("open_gripper", self._gripper.open_mm, open_args),
            ("approach", self._approach, (handle, above_target)),
            ("descend", self._move_linear, (target,)),
            ("grasp", self._gripper.move_mm, move_args),
            ("lift", self._move_linear, (above_target,)),
            transit_step,
            *place_steps,
        ]
        for index, (stage, command, args) in enumerate(steps, 1):
            self._step(handle, stage, index, len(steps), command, *args)
            if stage == "grasp":
                self._verify_grasp(handle, grasp, above_target)
            elif stage == "grasp_body" and self._check_grip and not self._gripper.is_grip_detected():
                self._step(handle, "grasp_fail_release", 1, 2, self._gripper.open_mm, *wide_open)
                self._step(handle, "grasp_fail_retreat", 2, 2, self._move_linear_6d, handle, side_retreat_pose, *slow)
                raise TaskFailure("GRASP_FAIL", True)

    def _align_display_product(self, handle, goal):
        pepero = goal["action_type"] == "align_pepero"
        dest_x, dest_y, dest_z, dest_rz = self._checked_pose(goal["dest_pose"])
        transit_z = min(self._guard.safe_transit_z(dest_z), dest_z + (45.0 if pepero else 60.0))
        slow = (min(self._velocity, 20.0), min(self._acceleration, 20.0))
        open_args = (108.0, 10.0) if pepero else (95.0, 28.0)
        grip_args = (84.0, 10.0) if pepero else (47.0, 28.0)
        grasp_z = dest_z if pepero else (dest_z + 7.0)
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
        obs_x, obs_y, _, obs_rz = obs if observed else (dest_x, dest_y, dest_z, dest_rz)
        # 빼빼로 재정렬은 이미 정방향 배치된 상자의 각도만 펴므로, ±180° 대신 J6 여유가 큰 0° 등가각을 사용한다.
        align_rz = 0.0 if (pepero and abs(abs(dest_rz) - 180.0) < 1e-6) else dest_rz
        # 빼빼로는 하단 30mm 파지 보정으로 dest_y가 앞당겨져 있으므로 실제 상자 중심은 dest_y + 30mm다.
        target_center_y = dest_y + 30.0 if pepero else dest_y
        # 비전 Base 각도(CCW)를 두산 ZYZ rz 부호(-obs_rz)로 변환해 슬롯 각도와 비교한다.
        obs_rz_zyz = (180.0 if abs(abs(obs_rz) - 180.0) < 1e-6 else (-obs_rz)) if observed else align_rz
        dy = obs_y - target_center_y
        # 진열대 영상은 상품의 장축만 제공하므로 슬롯에 가장 가까운 등가 각도를 사용한다.
        axis_err = (obs_rz_zyz - align_rz + 90.0) % 180.0 - 90.0
        pick_y = target_center_y + max(-35.0, min(35.0, dy))
        pick_x = dest_x + max(-35.0, min(35.0 if pepero else 10.0, obs_x - dest_x))
        steps = []
        if observed:
            # 35° 초과 비전 이상치(선반 끝 배경 오인)는 무시해 상자 한가운데를 가로로 누르지 않게 보호한다.
            if pepero:
                pick_rz = (
                    ((align_rz + axis_err + 180.0) % 360.0) - 180.0
                    if 15.0 < abs(axis_err) <= 35.0 else align_rz
                )
            else:
                pick_rz = (
                    ((align_rz + axis_err + 180.0) % 360.0) - 180.0
                    if abs(axis_err) > 25.0 else align_rz
                )
            lift_z = grasp_z + 20.0
            pick_above = shelf_pose(pick_x, pick_y, transit_z, pick_rz)
            pick = shelf_pose(pick_x, pick_y, grasp_z, pick_rz)
            pick_lift = shelf_pose(pick_x, pick_y, lift_z, pick_rz)
            place_above = shelf_pose(dest_x, target_center_y, transit_z, align_rz)
            place_lift = shelf_pose(dest_x, target_center_y, lift_z, align_rz)
            place = shelf_pose(dest_x, target_center_y, grasp_z, align_rz)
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
        if pepero:
            push_x = dest_x if observed else pick_x
            start_xy = (push_x, target_center_y - 125.0)
            end_xy = (push_x, target_center_y - 75.0)
            push_z = dest_z + 24.0  # 닫힘(0mm) 손가락 신장 보정 및 이전 밀기 높이(192.3mm) 유지
            push_open = open_args
        else:
            push_y = dest_y if observed else pick_y
            start_xy = (dest_x - 165.0, push_y)
            end_xy = (dest_x - 85.0, push_y)
            push_z = dest_z + 25.0
            push_open = (95.0, 20.0)
        push_pre = shelf_pose(*start_xy, transit_z, align_rz)
        steps.extend([
            linear("push_pre", push_pre) if observed else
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
        fx, fy, fz_mm = float(fz[0]), float(fz[1]) + 20.0, float(fz[2])
        # T_gripper2camera 실측 병진 오프셋([+32.75, +78.03, -216.29]mm) 역산으로
        # 카메라 렌즈를 [fx, fy+20, fz+535mm]에 수직 배치해 Y∈[-207,+247mm] 전체를 잘림 없이 촬영한다.
        gx, gy, gz = 32.75, 78.03, -216.29
        hover_z = min(self._guard.bounds["z_max"], max(fz_mm + 535.0 + gz, 260.0))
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
        clear_z = min(self._guard.bounds["z_max"], max(hover_4d[2], 260.0))
        if current[2] < clear_z - 5.0 and hypot(current[0] - hover_4d[0], current[1] - hover_4d[1]) > 30.0:
            self._step(
                handle, "scan_flip_lift", 1, 2,
                self._raise_for_approach, handle, [*hover_4d[:2], clear_z, hover_4d[3]],
            )
            step_idx, total_steps = 2, 2
        else:
            step_idx, total_steps = 1, 1

        if self._dry_run:
            self._step(handle, "scan_flip_pose", step_idx, total_steps, self._move_linear, hover_4d)
        else:
            self._step(
                handle, "scan_flip_pose", step_idx, total_steps,
                self._transit_to_6d, handle, hover_6d, 30.0, 30.0,
            )

    def _closeup_inspect(self, handle, goal):
        """Unreadable 진열 상품 바로 위 약 28~30cm 카메라 거리로 수직 근접 이동한다."""
        tx, ty, tz = (float(goal["target_pose"][i]) for i in range(3))
        # 경사 scan_pose가 3단 높이를 과대 추정(220mm)하는 경우 실측 선반 상면(175mm) 기준으로 보정한다.
        tz_eff = min(tz, 175.0) if (ty > 100.0 and tz >= 160.0) else tz
        # T_gripper2camera 실측 병진 오프셋([+32.75, +78.03, -216.29]mm) 역산
        gx, gy, gz = 32.75, 78.03, -216.29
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
        # 낮은 위치에서 수평 이동할 때 선반/상품 충돌을 막기 위해 먼저 안전 높이로 상승한다.
        clear_z = min(self._guard.bounds["z_max"], max(hover_4d[2], 260.0))
        if current[2] < clear_z - 5.0 and hypot(current[0] - hover_4d[0], current[1] - hover_4d[1]) > 30.0:
            self._step(
                handle, "closeup_lift", 1, 2,
                self._raise_for_approach, handle, [*hover_4d[:2], clear_z, hover_4d[3]],
            )
            step_idx, total_steps = 2, 2
        else:
            step_idx, total_steps = 1, 1

        if self._dry_run:
            self._step(handle, "closeup_move", step_idx, total_steps, self._move_linear, hover_4d)
        else:
            self._step(
                handle, "closeup_move", step_idx, total_steps,
                self._transit_to_6d, handle, hover_6d, 25.0, 25.0,
            )

    def _nudge_from_wall(self, handle, goal):
        """입고상자 벽 또는 진열대 근처에 붙어 작업 공간이 부족한 상품을 상면 마찰 드래그로 여유 공간으로 끌어온다."""
        tx, ty, tz, _ = (float(goal["target_pose"][i]) for i in range(4))
        dx, dy = float(goal["dest_pose"][0]), float(goal["dest_pose"][1])
        cat = str(goal.get("product_category") or "").strip().lower()
        if ty < -335.0:
            if cat == "pepero_almond":
                sx, sy = tx - 9.5, ty - 6.0
                contact_z = max(-135.0, tz - 35.0)
            elif cat in ("drink", "drink_lying", "drink_standing"):
                sx, sy = tx - 9.5, ty - 27.0
                contact_z = max(-95.0, tz - 33.0)
            else:
                sx, sy = tx - 9.5, ty - 15.0
                contact_z = max(-125.0, tz - 35.0)
            ex = dx - 9.5
            ey = dy - (6.0 if cat == "pepero_almond" else (27.0 if cat.startswith("drink") else 15.0))
        else:
            # 두산 작업대(Flip Zone) 위에서 진열대(tier_2/tier_3) 근처 상품을 바깥쪽 여유 공간으로 끌어오기
            sx, sy = tx, ty
            ex, ey = dx, dy
            cam_bias = 27.0 if (not self._dry_run and tz > 0.0) else 0.0
            contact_z = max(self._guard.z_min_at(sx, sy) + 3.0, tz - cam_bias - 8.0)
        contact_z = max(self._guard.z_min_at(sx, sy), self._guard.z_min_at(ex, ey), contact_z)
        transit_z = min(self._guard.bounds["z_max"], max(contact_z + 150.0, 140.0))

        above_start = self._checked_pose([sx, sy, transit_z, 0.0])
        touch_start = self._checked_pose([sx, sy, contact_z, 0.0])
        touch_end = self._checked_pose([ex, ey, contact_z, 0.0])
        above_end = self._checked_pose([ex, ey, transit_z, 0.0])
        self.get_logger().info(
            f"[WALL_NUDGE] cat={cat} [{sx:.1f},{sy:.1f}] -> [{ex:.1f},{ey:.1f}] z={contact_z:.1f}"
        )
        slow_vel, slow_acc = min(self._velocity, 15.0), min(self._acceleration, 15.0)
        steps = [
            ("close_compact", self._gripper.open_mm, (25.0, 20.0)),
            ("approach", self._approach, (handle, above_start)),
            ("descend", self._move_linear, (touch_start, slow_vel, slow_acc)),
            ("drag_inward", self._move_linear, (touch_end, slow_vel, slow_acc)),
            ("retreat", self._move_linear, (above_end,)),
        ]
        for idx, (stage, cmd, args) in enumerate(steps, 1):
            self._step(handle, stage, idx, len(steps), cmd, *args)

    def _execute_task(self, handle):
        started = monotonic()
        request = handle.request
        action = request.action_type
        goal = {
            "action_type": action, "product_category": request.product_category,
            "target_pose": list(request.target_pose), "dest_pose": list(request.dest_pose),
            "grasp_width_mm": request.grasp_width_mm, "grasp_force_n": request.grasp_force_n,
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
            if action in {"home", "scan_pose", "scan_front_pose", "scan_inbound_pose"}:
                if (action == "scan_front_pose" and not self._dry_run
                        and not self._guard.poses.get("scan_front_pose_calibrated", False)):
                    self.get_logger().warning(
                        "진열대 정면 스캔 자세(scan_front_pose)가 실측 교시되지 않았습니다. teach_zones 8번으로 저장하세요."
                    )
                    raise TaskFailure("INVALID_ACTION", False)
                joints = self._guard.poses.get(f"{action}_joint_deg")
                pose = self._guard.poses.get(f"{action}_cartesian")
                if joints is None or pose is None:
                    raise TaskFailure("INVALID_ACTION", False)
                if action == "scan_pose":
                    scan_vel = min(self._velocity, 20.0)
                    scan_acc = min(self._acceleration, 20.0)
                    self._step(
                        handle, action, 1, 1,
                        lambda: self._move_joint(joints, pose, vel=scan_vel, acc=scan_acc),
                    )
                else:
                    self._step(handle, action, 1, 1, self._move_joint, joints, pose)
            elif action == "scan_flip_pose":
                self._scan_flip_pose(handle)
            elif action in ("align_drink", "align_pepero"):
                self._align_display_product(handle, goal)
            elif action == "closeup_inspect":
                self._closeup_inspect(handle, goal)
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
