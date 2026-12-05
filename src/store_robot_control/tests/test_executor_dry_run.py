import json
import sys
from math import cos, hypot, radians, sin
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest
import rclpy
from rclpy.action import CancelResponse, GoalResponse
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from store_interfaces.action import ExecuteRobotTask

from store_robot_control.core.safety_guard import SafetyGuard
from store_robot_control.hardware.dsr_interface import DoosanRobotInterface, MotionUnreachableError
from store_robot_control.nodes.executor_node import ExecutorNode, TaskFailure
from conftest import make_test_config_dir


TARGET = [350.0, 20.0, 40.0, 0.0]
DESTINATION = [420.0, -200.0, 40.0, 0.0]


class GoalHandle:
    def __init__(self, action, target=TARGET, destination=DESTINATION, category="paper_box", approach_vec=None):
        req_kwargs = dict(
            action_type=action, product_category=category,
            target_pose=target, dest_pose=destination,
        )
        if approach_vec is not None:
            req_kwargs["approach_vec"] = list(approach_vec)
        self.request = ExecuteRobotTask.Goal(**req_kwargs)
        self.goal_id = SimpleNamespace(uuid=bytes(range(16)))
        self.is_cancel_requested = False
        self.is_active = True
        self.status = None
        self.feedback = []

    def execute(self):
        pass

    def publish_feedback(self, feedback):
        self.feedback.append(feedback.stage)

    def succeed(self):
        self.status = "succeeded"
        self.is_active = False

    def abort(self):
        self.status = "aborted"
        self.is_active = False

    def canceled(self):
        assert self.is_cancel_requested
        self.status = "canceled"
        self.is_active = False


@pytest.fixture
def node(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path))
    rclpy.init()
    executor = None
    try:
        cfg_dir = make_test_config_dir(tmp_path)
        executor = ExecutorNode(parameter_overrides=[
            Parameter("config_dir", value=str(cfg_dir)),
            Parameter("dry_run", value=True),
            Parameter("step_delay_sec", value=0.0),
            Parameter("log_dir", value=str(tmp_path)),
        ])
        assert executor._dsr_node is None
        assert executor._stop_client is None
        yield executor
    finally:
        if executor is not None:
            executor.destroy_node()
        rclpy.try_shutdown()


def run_goal(node, handle):
    assert node.goal_callback(handle.request) == GoalResponse.ACCEPT
    node.handle_accepted_callback(handle)
    result = node.execute_callback(handle)
    assert not node._busy
    return result


def test_doosan_simulated_pose_and_joints():
    robot = DoosanRobotInterface(
        "dsr01", "m0609", "tool", "tcp", [380, 0, 380, 0, 180, 0],
        [0, 0, 90, 0, 90, 0], dry_run=True,
    )
    robot.move_linear_4d([350, 20, 250, -90], 60, 60)
    assert robot.get_current_pose_6d() == [350, 20, 250, 0, 180, -90]
    assert robot.get_current_joints()[5] == -90
    robot.move_joint([1, 2, 3, 4, 5, 90], 60, 60)
    assert robot.get_current_joints() == [1, 2, 3, 4, 5, 90]
    assert robot.get_current_pose_4d() == [350, 20, 250, 90]


@pytest.mark.parametrize("action", [
    "home", "scan_pose", "scan_front_pose", "pick_place", "move_to_buffer", "restore_from_buffer", "reorient",
])
def test_all_actions(node, action, tmp_path):
    poses = node._guard.poses
    handle = GoalHandle(action, destination=DESTINATION)
    result = run_goal(node, handle)
    assert result.success
    assert result.error_code == "OK"
    assert not result.stopped_for_safety
    assert handle.status == "succeeded"
    if action in {"home", "scan_pose", "scan_front_pose"}:
        pose = poses[f"{action}_cartesian"]
        assert list(result.final_pose) == [*pose[:3], pose[5]]
        assert node._robot.get_current_pose_6d() == pose
        assert node._robot.get_current_joints() == poses[f"{action}_joint_deg"]
        assert handle.feedback == [action]
    elif action == "reorient":
        assert handle.feedback == [
            "open_gripper", "approach", "descend", "grasp", "pivot_lift", "pivot_tilt_j5",
            "drag_over", "release_flip", "lift_after_flip", "restore_j5", "retreat",
        ]
        assert list(result.final_pose) == [350, 20, 260, 0]
        assert -150 < node._robot.get_current_joints()[5] < 150
    else:
        assert handle.feedback == [
            "open_gripper", "approach", "descend", "grasp", "lift",
            "transit", "place", "release", "retreat",
        ]
        assert list(result.final_pose) == [*DESTINATION[:2], node._guard.safe_transit_z(DESTINATION[2]), DESTINATION[3]]
    entry = json.loads((tmp_path / "robot_blackbox.jsonl").read_text())
    assert entry["action_type"] == action
    assert entry["error_code"] == "OK"


@pytest.mark.parametrize(("action", "target", "code", "safety"), [
    ("pick_place", [350.0, 20.0, 10.0, 0.0], "Z_MIN_VIOLATION", True),
    ("give_expired_box", TARGET, "INVALID_ACTION", False),
    ("unknown", TARGET, "INVALID_ACTION", False),
])
def test_invalid_tasks(node, action, target, code, safety):
    handle = GoalHandle(action, target)
    result = run_goal(node, handle)
    assert not result.success
    assert result.error_code == code
    assert result.stopped_for_safety == safety
    assert handle.status == "aborted"
    assert handle.feedback == []


@pytest.mark.parametrize("action", ["pick_place", "reorient"])
def test_grasp_failure_retreats_before_opening(node, action):
    node._gripper.simulate_grip_fail = True
    rz = -90.0 if action == "reorient" else 0.0
    handle = GoalHandle(action, target=[*TARGET[:3], rz])
    result = run_goal(node, handle)
    assert not result.success
    assert result.stopped_for_safety
    assert result.error_code == "GRASP_FAIL"
    x, y = TARGET[:2]
    edge_ratio = 1 - 35.0 / hypot(x, y) if action == "reorient" else 1.0
    assert list(result.final_pose) == pytest.approx([x * edge_ratio, y * edge_ratio, 260, rz])
    assert node._gripper.get_width_mm() == 95
    assert handle.feedback[-2:] == ["grasp_fail_retreat", "grasp_fail_release"]


@pytest.mark.parametrize("stop", ["emergency", "cancel", "remote", "emergency_then_remote"])
@pytest.mark.parametrize(("action", "method", "missed_arrival"), [
    ("pick_place", "move_linear_4d", False),
    ("pick_place", "move_linear_4d", True),
    ("reorient", "move_linear_6d", True),
])
def test_stop_during_blocking_motion(node, monkeypatch, stop, action, method, missed_arrival):
    emergency = stop.startswith("emergency")
    in_motion, release_motion, quick_stop_sent = Event(), Event(), Event()
    move = getattr(node._robot, method)

    def blocking_move(*args, **kwargs):
        in_motion.set()
        assert release_motion.wait(3)
        if missed_arrival:
            raise MotionUnreachableError("목표 좌표 미도달")
        return move(*args, **kwargs)

    stops = []

    def call_async(request):
        from concurrent.futures import Future

        stops.append(request.stop_mode)
        quick_stop_sent.set()
        future = Future()
        future.set_result(SimpleNamespace(success=True))
        return future

    monkeypatch.setattr(node._robot, method, blocking_move)
    node._stop_client = SimpleNamespace(call_async=call_async)
    node._stop_request = SimpleNamespace
    handle = GoalHandle(action)
    node.handle_accepted_callback(handle)
    with ThreadPoolExecutor() as pool:
        result_future = pool.submit(node.execute_callback, handle)
        try:
            assert in_motion.wait(3)
            assert node.goal_callback(handle.request) == GoalResponse.REJECT
            if emergency:
                node._on_emergency_stop(Bool(data=True))
                assert node._guard.is_emergency_stopped()
                node._on_emergency_stop(Bool(data=False))
            elif stop == "cancel":
                assert node.cancel_callback(handle) == CancelResponse.ACCEPT
                handle.is_cancel_requested = True
            if stop in {"remote", "emergency_then_remote"}:
                node._on_remote_override(Bool(data=True))
                node._on_remote_override(Bool(data=False))
            assert quick_stop_sent.is_set()
            assert stops == ([1, 1] if stop == "emergency_then_remote" else [1])
            assert not result_future.done()
        finally:
            release_motion.set()
        result = result_future.result(timeout=3)
    assert not result.success
    assert result.stopped_for_safety == emergency
    assert result.error_code == "CANCELED"
    assert handle.feedback == ["open_gripper", "approach"]
    assert handle.status == ("canceled" if stop == "cancel" else "aborted")
    assert not node._busy


def test_depth_offset_clamps_to_safety_floor(node, monkeypatch):
    assert node._apply_depth is True
    heights = []
    move = node._robot.move_linear_4d

    def record_height(pose, *args, **kwargs):
        heights.append(pose[2])
        return move(pose, *args, **kwargs)

    monkeypatch.setattr(node._robot, "move_linear_4d", record_height)
    result = run_goal(node, GoalHandle("pick_place", target=[350.0, 20.0, 20.0, 0.0]))
    assert result.success
    assert min(heights) == node._guard.z_min_mm


def test_lower_box_pick_depth_and_desk_limit(node, zoned_workspace, tmp_path, monkeypatch):
    from store_robot_control.nodes import mock_robot

    guard = SafetyGuard(zoned_workspace)
    monkeypatch.setattr(node, "_guard", guard)
    monkeypatch.setattr(mock_robot, "find_config_dir", lambda: tmp_path / "config")
    mock = mock_robot.MockRobot()
    try:
        mock._guard = guard
        mock._delay = 0.0
        executor_heights, mock_heights = [], []
        move = node._robot.move_linear_4d
        waypoints = mock._waypoints

        def record_move(pose, *args, **kwargs):
            executor_heights.append(pose[2])
            return move(pose, *args, **kwargs)

        def record_waypoints(*args):
            plan = waypoints(*args)
            mock_heights.extend(waypoint.pose[2] for waypoint in plan)
            return plan

        monkeypatch.setattr(node._robot, "move_linear_4d", record_move)
        monkeypatch.setattr(mock, "_waypoints", record_waypoints)
        for robot, heights, pairs in (
            (node, executor_heights, ((-75.0, -97.0), (-110.0, -115.0))),
            (mock, mock_heights, ((-75.0, -90.0), (-110.0, -115.0))),
        ):
            for source_z, expected_z in pairs:
                heights.clear()
                result = run_goal(robot, GoalHandle(
                    "pick_place", target=[230.9, -486.3, source_z, 0.0], category="snack_bag",
                ))
                assert result.success
                assert min(heights) == pytest.approx(expected_z)

            result = run_goal(robot, GoalHandle("pick_place", target=[350.0, 20.0, -18.1, 0.0]))
            assert not result.success
            assert result.error_code == "Z_MIN_VIOLATION"

            # [P2] 보정된 파지 XY가 데스크 구역(Y > -320)으로 이동하면 데스크 z_min(-18)으로 깊이를 제한합니다.
            heights.clear()
            result = run_goal(robot, GoalHandle(
                "pick_place", target=[300.0, -400.0, -10.0, 180.0],
                destination=[350.0, 0.0, 15.0, 180.0], category="postick_front",
            ))
            assert result.success
            assert min(heights) == pytest.approx(-18.0)
    finally:
        mock.destroy_node()


def test_depth_offset_applied_only_to_target_not_dest(node, monkeypatch):
    heights = []
    move = node._robot.move_linear_4d

    def record_height(pose, *args, **kwargs):
        heights.append(pose[2])
        return move(pose, *args, **kwargs)

    monkeypatch.setattr(node._robot, "move_linear_4d", record_height)
    # paper_box grasp_depth_offset_mm = 18.0 -> target 50.0 -> 32.0, dest 60.0 -> unchanged 60.0
    result = run_goal(
        node,
        GoalHandle("pick_place", target=[350.0, 20.0, 50.0, 0.0], destination=[420.0, -100.0, 60.0, 0.0]),
    )
    assert result.success
    assert 32.0 in heights
    assert 60.0 in heights


def test_postick_front_pick_place_offsets(node, tmp_path, monkeypatch):
    from store_robot_control.nodes import mock_robot

    poses = []
    move = node._robot.move_linear_4d

    def record_pose(pose, *args, **kwargs):
        poses.append(list(pose))
        return move(pose, *args, **kwargs)

    monkeypatch.setattr(node._robot, "move_linear_4d", record_pose)
    # 기본 이동 높이를 낮춰 상품별 높이 보정이 실제로 적용되는지 확인합니다.
    monkeypatch.setattr(node._guard, "safe_transit_z_mm", 220.0)
    goal = GoalHandle("pick_place", category="postick_front")
    assert run_goal(node, goal).success
    above_target = [405.0, -65.0, 310.0, -45.0]
    above_destination = [480.0, -302.0, 310.0, -45.0]
    assert poses == [
        above_target,
        [405.0, -65.0, 15.0, -45.0],
        above_target,
        above_destination,
        [480.0, -302.0, 135.0, -45.0],
        above_destination,
    ]

    monkeypatch.setattr(mock_robot, "find_config_dir", lambda: tmp_path / "config")
    mock = mock_robot.MockRobot()
    try:
        monkeypatch.setattr(mock, "_delay", 0.0)
        monkeypatch.setattr(mock._guard, "safe_transit_z_mm", 220.0)
        result = run_goal(mock, GoalHandle("pick_place", category="postick_front"))
        assert result.success
        assert list(result.final_pose) == above_destination

        destination = [700.0, 0.0, 40.0, 0.0]
        assert mock._guard.validate_pose(destination).ok
        result = run_goal(mock, GoalHandle(
            "pick_place", destination=destination, category="postick_front",
        ))
        assert not result.success
        assert result.error_code == "OUT_OF_REACH"
        assert result.stopped_for_safety

        # 투하 높이(220 + 95 = 315)가 상품 이동 높이(310)를 초과하면 파지 전에 거부합니다.
        result = run_goal(mock, GoalHandle(
            "pick_place", destination=[420.0, -200.0, 220.0, 0.0], category="postick_front",
        ))
        assert not result.success
        assert result.error_code == "OUT_OF_REACH"
    finally:
        mock.destroy_node()


def test_postick_front_rejects_dest_j6_and_preserves_transit_z_before_grasp(node, monkeypatch):
    # [P1] 목적지 보정 후 J6 한계(-155°) 초과 시 그리퍼를 닫기 전에 즉시 거부합니다.
    gripped = []
    orig_grip = node._gripper.move_mm
    monkeypatch.setattr(node._gripper, "move_mm", lambda *args: (gripped.append(args), orig_grip(*args))[1])
    bad_dest = run_goal(node, GoalHandle(
        "pick_place", target=[350.0, 20.0, 40.0, 0.0],
        destination=[420.0, -200.0, 40.0, -110.0], category="postick_front",
    ))
    assert not bad_dest.success
    assert bad_dest.error_code == "J6_LIMIT_VIOLATION"
    assert bad_dest.stopped_for_safety
    assert not gripped

    # [P2] dest_base_z=115 + place_z_offset=95=210이어도 이동 높이는 260을 유지합니다.
    poses = []
    move = node._robot.move_linear_4d
    monkeypatch.setattr(node._robot, "move_linear_4d", lambda p, *a, **k: (poses.append(list(p)), move(p, *a, **k))[1])
    ok_mid = run_goal(node, GoalHandle(
        "pick_place", target=[350.0, 20.0, 40.0, 0.0],
        destination=[420.0, -200.0, 115.0, 0.0], category="postick_front",
    ))
    assert ok_mid.success
    assert poses[3][2] == 310.0
    assert poses[4][2] == 210.0

    # [P2] 투하 높이(220 + 95 = 315)가 상품 이동 높이(310)를 초과하면 파지 전에 거부합니다.
    gripped.clear()
    too_high = run_goal(node, GoalHandle(
        "pick_place", target=[350.0, 20.0, 40.0, 0.0],
        destination=[420.0, -200.0, 220.0, 0.0], category="postick_front",
    ))
    assert not too_high.success
    assert too_high.error_code == "OUT_OF_REACH"
    assert not gripped


def test_pepero_uses_separate_pick_force_for_transfer_and_reorient(node, monkeypatch):
    forces = []
    orig_grip = node._gripper.move_mm
    monkeypatch.setattr(
        node._gripper, "move_mm", lambda w, f: (forces.append(f), orig_grip(w, f))[1],
    )
    assert run_goal(node, GoalHandle("pick_place", category="pepero_almond_front")).success
    assert run_goal(node, GoalHandle("reorient", category="pepero_almond_front")).success
    assert run_goal(node, GoalHandle("pick_place", category="postick_front")).success
    assert run_goal(node, GoalHandle("reorient", category="postick_front")).success
    assert forces == [10.0, 3.0, 18.0, 18.0]


def test_postick_symmetric_180_yaw_fallback_avoids_j6_limit(node, monkeypatch):
    # 실기에서 J1 회전으로 +135° 목적지가 J6 +163°를 초과하면 -45° 등가 각도로 자동 전환하고,
    # 접근·관절 이송(260 mm)·투하(135 mm)에서 대체 각도가 적용되는지 검증합니다.
    monkeypatch.setattr(node, "_dry_run", False)
    checked_z = []

    def fake_predict(pose, *, reference_joints=None):
        checked_z.append(pose[2])
        return (0.0, 163.4 if pose[5] > 90.0 else -16.6)

    def predict_joints(pose, *, reference_joints):
        return [*reference_joints[:5], fake_predict(pose)[1]]

    def solve_transit(pose, reference, **_constraints):
        joints = predict_joints(pose, reference_joints=reference)
        return joints if node._guard.check_j6_limit(joints[5]) else None

    monkeypatch.setattr(node._robot, "predict_linear_j6", fake_predict)
    monkeypatch.setattr(node._robot, "predict_linear_joints", predict_joints)
    monkeypatch.setattr(node._robot, "solve_continuous_ik", solve_transit)
    monkeypatch.setattr(node, "_check_joint_path_fkin", Mock())
    poses = []
    orig_move = node._robot.move_linear_4d
    monkeypatch.setattr(
        node._robot, "move_linear_4d", lambda p, *a, **k: (poses.append(list(p)), orig_move(p, *a, **k))[1],
    )
    result = run_goal(node, GoalHandle(
        "pick_place", target=[350.0, -60.0, 40.0, 180.0],
        destination=[420.0, 20.0, 40.0, 180.0], category="postick_front",
    ))
    assert result.success
    assert all(pose[3] == pytest.approx(-45.0) for pose in poses)
    assert 310.0 in checked_z and 135.0 in checked_z
    assert 40.0 not in checked_z


def test_outer_high_transit_drop_uses_25deg_outward_tilt(node, zoned_workspace, monkeypatch):
    from store_robot_control.core.safety_guard import SafetyGuard

    zoned_workspace["safety"]["workspace_bounds_mm"]["x_min"] = -200.0
    zoned_workspace["safety"]["workspace_bounds_mm"]["y_min"] = -660.0
    monkeypatch.setattr(node, "_guard", SafetyGuard(zoned_workspace))
    poses_6d = []
    orig_move_6d = node._robot.move_linear_6d
    monkeypatch.setattr(
        node._robot, "move_linear_6d", lambda p, *a, **k: (poses_6d.append(list(p)), orig_move_6d(p, *a, **k))[1],
    )
    result = run_goal(node, GoalHandle(
        "pick_place", target=[275.1, 0.1, 15.0, 0.0],
        destination=[459.4, -329.4, 115.0, 0.0], category="postick_front",
    ))
    assert result.success
    assert len(poses_6d) == 6
    assert all(pose[4] == pytest.approx(180.0) for pose in poses_6d[:3])
    tilted = poses_6d[3:]
    assert [pose[2] for pose in tilted] == [310.0, 210.0, 310.0]
    assert all(pose[4] == pytest.approx(155.0) for pose in tilted)
    assert all(pose[0] == pytest.approx(519.4) and pose[1] == pytest.approx(-431.4) for pose in tilted)

    # [P1] 쇼핑백 외곽 좌표(X < 450, 낮은 투하)는 반경이 595mm 이상이어도 기존 수직(ry=180°)을 유지합니다.
    poses_6d.clear()
    bag = run_goal(node, GoalHandle(
        "pick_place", target=[275.1, 0.1, 15.0, 0.0],
        destination=[-69.8, -495.0, -40.0, 0.0], category="postick_front",
    ))
    assert bag.success
    assert all(pose[4] == pytest.approx(180.0) for pose in poses_6d)

    # [P2] 드라이런 사전 검증도 6D 투하 자세의 J6 변화량(-100 -> -184.7°)을 파지 전에 거부합니다.
    gripped = []
    orig_grip = node._gripper.move_mm
    monkeypatch.setattr(node._gripper, "move_mm", lambda *a: (gripped.append(a), orig_grip(*a))[1])
    node._robot._joints[5] = -100.0
    node._robot.set_simulated_reference_pose([380.0, 0.0, 380.0, 0.0, 180.0, 0.0])
    over_j6 = run_goal(node, GoalHandle(
        "pick_place", target=[275.1, 0.1, 15.0, 0.0],
        destination=[459.4, -329.4, 115.0, 0.0], category="postick_front",
    ))
    assert not over_j6.success
    assert over_j6.error_code == "J6_LIMIT_VIOLATION"
    assert not gripped


def test_health_reports_emergency_and_dry_run(node, monkeypatch):
    messages = []
    monkeypatch.setattr(node, "_health", SimpleNamespace(publish=messages.append))
    node._publish_health()
    node._on_emergency_stop(Bool(data=True))
    node._publish_health()
    assert [message.state for message in messages] == ["OK", "ERROR"]
    assert all(message.node_name == "executor_node" for message in messages)
    assert all("dry_run=true" in message.message for message in messages)


def test_quick_stop_failure_latches_fault_and_blocks_goals(node):
    from concurrent.futures import Future

    failed = Future()
    failed.set_result(SimpleNamespace(success=False))
    node._stop_client = SimpleNamespace(call_async=lambda _req: failed)
    node._stop_request = SimpleNamespace
    messages = []
    node._health = SimpleNamespace(publish=messages.append)

    node.quick_stop()
    assert node._stop_fault
    assert node.goal_callback(GoalHandle("home").request) == GoalResponse.REJECT
    node._publish_health()
    assert messages[-1].state == "ERROR"
    assert "급정지 오류" in messages[-1].message


def test_linear_move_rejects_j6_over_limit(node):
    node._robot.move_joint([0, 0, 90, 0, 90, 120], 60, 60)
    handle = GoalHandle("pick_place", target=[350.0, 20.0, 40.0, 170.0])
    result = run_goal(node, handle)
    assert not result.success
    assert result.stopped_for_safety
    assert result.error_code == "J6_LIMIT_VIOLATION"


@pytest.mark.parametrize("mode", ["in_place_yaw_180", "flip_180_in_place"])
def test_legacy_reorient_from_home(node, mode):
    node._grasp.categories["paper_box"]["reorient_mode"] = mode
    handle = GoalHandle("reorient", target=[350.0, 20.0, 40.0, -90.0])
    result = run_goal(node, handle)
    assert result.success
    assert result.error_code == "OK"
    assert node._robot.get_current_joints()[5] == 90.0


def test_ensure_tool_and_tcp_skips_when_matching_and_switches_mode_when_needed():
    robot = DoosanRobotInterface(
        "dsr01", "m0609", "Tool_Weight", "GripperDA_v1", [380, 0, 380, 0, 180, 0],
        [0, 0, 90, 0, 90, 0], dry_run=True,
    )
    calls = []
    robot._api = SimpleNamespace(
        get_tool=lambda: "Tool_Weight",
        get_tcp=lambda: "GripperDA_v1",
        set_tool=lambda name: calls.append(("set_tool", name)) or 0,
        set_tcp=lambda name: calls.append(("set_tcp", name)) or 0,
    )
    robot._ensure_tool_and_tcp("Tool_Weight", "GripperDA_v1")
    assert calls == []

    state = {"tool": "Old_Tool", "tcp": "GripperDA_v1"}

    def set_tool(name):
        calls.append(("set_tool", name))
        state["tool"] = name
        return 0

    def set_tcp(name):
        calls.append(("set_tcp", name))
        state["tcp"] = name
        return 0

    robot._api = SimpleNamespace(
        get_tool=lambda: state["tool"],
        get_tcp=lambda: state["tcp"],
        get_robot_mode=lambda: 1,
        set_robot_mode=lambda mode: calls.append(("set_mode", mode)) or 0,
        set_tool=set_tool,
        set_tcp=set_tcp,
    )
    robot._ensure_tool_and_tcp("Tool_Weight", "GripperDA_v1")
    assert calls == [("set_mode", 0), ("set_tool", "Tool_Weight"), ("set_mode", 1)]


def test_wait_for_dsr_services_waits_and_times_out():
    from store_robot_control.hardware.dsr_interface import wait_for_dsr_services

    attempts = iter([False, True])
    api = SimpleNamespace(
        _ros2_get_current_tool=SimpleNamespace(wait_for_service=lambda timeout_sec: next(attempts)),
    )
    wait_for_dsr_services(api, timeout_sec=5.0)

    never_ready = SimpleNamespace(
        _ros2_get_current_tool=SimpleNamespace(wait_for_service=lambda timeout_sec: False),
    )
    with pytest.raises(RuntimeError, match="대기 시간"):
        wait_for_dsr_services(never_ready, timeout_sec=0.5)


def test_zyz_gimbal_lock_at_ry_180_does_not_false_trigger_j6(node):
    # 실물 M0609 home 자세의 ZYZ 짐벌락 표현: rx≈140.9, ry≈180.0, rz≈140.9 (실제 yaw≈0°)
    node._robot.set_simulated_reference_pose([367.2, 3.7, 182.6, 140.9, 179.98, 140.9])
    handle = GoalHandle("pick_place", target=[350.0, 20.0, 40.0, 0.0])
    result = run_goal(node, handle)
    assert result.success
    assert result.error_code == "OK"
    assert abs(node._robot.get_current_joints()[5]) < 1.0


def test_reorient_rejects_non_reorientable_category(node):
    handle = GoalHandle("reorient", category="cigarette_mock")
    result = run_goal(node, handle)
    assert not result.success
    assert result.error_code == "INVALID_ACTION"
    assert not result.stopped_for_safety
    assert handle.feedback == []


def test_reorient_second_grasp_failure_retreats_at_offset(node, monkeypatch):
    node._grasp.categories["paper_box"]["reorient_mode"] = "two_stage_flip"
    detections = iter([True, False])
    monkeypatch.setattr(node._gripper, "is_grip_detected", lambda: next(detections))
    handle = GoalHandle("reorient")
    result = run_goal(node, handle)
    assert result.error_code == "GRASP_FAIL"
    assert list(result.final_pose) == [350, 55, 260, 0]
    assert handle.feedback[-2:] == ["grasp_fail_retreat", "grasp_fail_release"]


def test_no_arrival_reports_out_of_reach(node, monkeypatch):
    def fail(*args, **kwargs):
        raise MotionUnreachableError("목표 좌표 미도달")

    monkeypatch.setattr(node._robot, "move_linear_6d", fail)
    handle = GoalHandle("reorient")
    result = run_goal(node, handle)
    assert not result.success
    assert result.error_code == "OUT_OF_REACH"
    assert result.stopped_for_safety
    assert handle.feedback == ["open_gripper", "approach"]


@pytest.mark.parametrize("use_6d", [True, False])
def test_movel_checks_actual_xyz_and_orientation_on_hardware(monkeypatch, use_6d):
    from store_robot_control.hardware import dsr_interface

    commands = []
    # 4D 하향 테스트에서는 ZYZ 짐벌락 등가 표현(140.9, 180, 140.9 == 0, 180, 0)도 통과해야 합니다.
    actual = [350, 20, 375, 20, 90, 0] if use_6d else [350, 20, 375, 140.9, 180.0, 140.9]
    api = SimpleNamespace(
        DR_BASE=0, DR_MV_MOD_ABS=0,
        get_tool=lambda: "tool", get_tcp=lambda: "tcp",
        movel=lambda pose, **kwargs: commands.append(pose) or 0,
        get_current_posx=lambda **kwargs: (actual, 0),
        get_current_posj=lambda: [0, 0, 90, 0, 90, -20],
        get_solution_space=lambda joints: 2,
        ikin=lambda pose, solution, ref: [0, 0, 90, 0, 90, 10],
    )
    monkeypatch.setattr(dsr_interface, "load_dsr_api", lambda *args: api)
    monkeypatch.setitem(sys.modules, "DR_common2", SimpleNamespace(posx=list, posj=list))
    robot = DoosanRobotInterface(
        "dsr01", "m0609", "tool", "tcp", actual, [0, 0, 90, 0, 90, 0],
    )
    assert robot.predict_linear_j6([350, 20, 390, 20, 90, 0]) == (-20, 10)
    move = robot.move_linear_6d if use_6d else robot.move_linear_4d
    orientation = [20, 90, 0] if use_6d else [0]
    move([350, 20, 390, *orientation], 60, 60)
    with pytest.raises(MotionUnreachableError, match="16.0mm > 15.0mm"):
        move([350, 20, 391, *orientation], 60, 60)
    assert commands[-1] == [350, 20, 391, *(orientation if use_6d else [0, 180, 0])]


def test_movel_6d_rejects_orientation_mismatch_at_same_xyz(monkeypatch):
    from store_robot_control.hardware import dsr_interface

    # XYZ는 정확히 일치(0mm)하지만 tilt_90 자세에 도달하지 못하고 하향(0,180,0)에 머문 경우
    actual = [350.0, 20.0, 260.0, 0.0, 180.0, 0.0]
    api = SimpleNamespace(
        DR_BASE=0, DR_MV_MOD_ABS=0,
        get_tool=lambda: "tool", get_tcp=lambda: "tcp",
        movel=lambda pose, **kwargs: 0,
        get_current_posx=lambda **kwargs: (actual, 0),
    )
    monkeypatch.setattr(dsr_interface, "load_dsr_api", lambda *args: api)
    monkeypatch.setitem(sys.modules, "DR_common2", SimpleNamespace(posx=list, posj=list))
    robot = DoosanRobotInterface(
        "dsr01", "m0609", "tool", "tcp", actual, [0, 0, 90, 0, 90, 0],
    )
    with pytest.raises(MotionUnreachableError, match="회전 오차 90.0deg > 10.0deg"):
        robot.move_linear_6d([350.0, 20.0, 260.0, 0.0, 90.0, 0.0], 60, 60)


def test_teach_zones_fails_on_tcp_error_and_prints_effective_rz(capsys):
    from store_robot_control.nodes import teach_zones

    bad_api = SimpleNamespace(
        get_tool=lambda: "Tool_Weight",
        get_tcp=lambda: "Flange",
        get_robot_mode=lambda: 1,
        set_robot_mode=lambda mode: 0,
        set_tool=lambda name: 0,
        set_tcp=lambda name: -1,
    )
    with pytest.raises(RuntimeError, match="set_tcp"):
        teach_zones._ensure_tool_tcp(bad_api, {"tool_name": "Tool_Weight", "tcp_name": "GripperDA_v1"})

    # 하향 자세(rx=100, ry=180, rz=145 -> 유효 rz = +45.0°)
    top_down_api = SimpleNamespace(
        DR_BASE=0,
        get_current_posx=lambda **kwargs: ([350.0, 20.0, 40.0, 100.0, 180.0, 145.0], 0),
        get_current_posj=lambda: [0.0, 0.0, 90.0, 0.0, 90.0, 45.0],
    )
    teach_zones._read_coordinates(top_down_api)
    out = capsys.readouterr().out
    assert "[350.0, 20.0, 40.0, 45.0]" in out

    # 비하향 자세(ry=90°)는 4D 복사 불가 안내 출력 및 4D 저장 거부
    tilted_api = SimpleNamespace(
        DR_BASE=0,
        get_current_posx=lambda **kwargs: ([350.0, 20.0, 40.0, 0.0, 90.0, 0.0], 0),
        get_current_posj=lambda: [0.0, 0.0, 90.0, 0.0, 0.0, 0.0],
    )
    pose, joints = teach_zones._read_coordinates(tilted_api)
    assert "4D 복사 불가" in capsys.readouterr().out
    with pytest.raises(ValueError, match="하향 자세"):
        teach_zones._update_workspace("4", {"poses": {}, "zones": {}}, pose, joints)


@pytest.mark.parametrize("rz", [0.0, -90.0, 90.0, -45.0, 45.0])
def test_two_stage_flip_from_measured_home(node, monkeypatch, rz):
    node._grasp.categories["paper_box"]["reorient_mode"] = "two_stage_flip"
    from conftest import REPO_CONFIG
    from store_robot_control.core.safety_guard import load_settings

    poses = load_settings(REPO_CONFIG / "workspace_zones.yaml")["poses"]
    node._robot.move_joint(poses["home_joint_deg"], 60, 60)
    node._robot.set_simulated_reference_pose(poses["home_cartesian"])
    move = node._robot.move_linear_6d
    recorded_j6 = []

    def record_move(*args):
        move(*args)
        recorded_j6.append(node._robot.get_current_joints()[5])

    monkeypatch.setattr(node._robot, "move_linear_6d", record_move)
    result = run_goal(node, GoalHandle("reorient", target=[*TARGET[:3], rz]))
    assert result.success
    assert recorded_j6 and all(-150 < j6 < 150 for j6 in recorded_j6)
    assert node._robot.get_current_pose_6d() == [350, 20, 260, 90, 90, 90]



def test_remote_override_rejects_goals_and_reports_health(node, monkeypatch):
    messages = []
    monkeypatch.setattr(node, "_health", SimpleNamespace(publish=messages.append))
    handle = GoalHandle("home")
    node._on_remote_override(Bool(data=True))
    assert node.goal_callback(handle.request) == GoalResponse.REJECT
    node._publish_health()
    assert messages[-1].state == "WARN"
    assert "원격 모드 활성" in messages[-1].message
    assert "remote_override=true" in messages[-1].message
    assert "busy=false" in messages[-1].message
    # 원격 모드 발행자가 존재했다가 사라지면(크래시) 자동 실행 잠금이 자동 해제되어야 함
    pubs = iter([1, 0])
    monkeypatch.setattr(node, "count_publishers", lambda _topic: next(pubs, 0))
    node._publish_health()
    assert node._remote_override is True
    node._publish_health()
    assert node._remote_override is False
    assert run_goal(node, handle).success


@pytest.mark.parametrize("live_j5", [90.0, -90.0])
def test_gentle_flip_uses_live_j5_and_caps_joint_speed(node, monkeypatch, live_j5):
    node._grasp.categories["paper_box"]["reorient_mode"] = "gentle_flip"
    move_joint = node._robot.move_joint
    move_linear = node._robot.move_linear_4d
    commands = []
    node._velocity = 20.0
    node._apply_depth = False

    def linear(pose, *args, **kwargs):
        move_linear(pose, *args, **kwargs)
        if pose[2] == 310.0:
            joints = node._robot.get_current_joints()
            joints[4] = live_j5
            move_joint(joints, 20.0, 30.0)

    def joint(joints, velocity, acceleration):
        before = node._robot.get_current_joints()
        move_joint(joints, velocity, acceleration)
        commands.append((before, node._robot.get_current_joints(), velocity, acceleration))

    monkeypatch.setattr(node._robot, "move_joint", joint)
    monkeypatch.setattr(node._robot, "move_linear_4d", linear)
    result = run_goal(node, GoalHandle("reorient", target=[350.0, 20.0, 220.0, 0.0]))
    assert result.success
    before, tilted, velocity, acceleration = commands[0]
    assert before[4] == live_j5
    assert tilted[:4] == before[:4] and tilted[5] == before[5]
    assert tilted[4] == (50.0 if live_j5 > 0 else -50.0)
    assert (velocity, acceleration) == (20.0, 30.0)
    assert commands[1] == (tilted, before, 20.0, 30.0)


def test_edge_pivot_uses_measured_tcp_and_restores_only_live_j5(node, monkeypatch):
    node._velocity = 20.0
    node._apply_depth = False
    robot = node._robot
    move_joint = robot.move_joint
    move_linear = robot.move_linear_6d
    fk_samples, joint_commands, tilted_moves = [], [], []
    measured = [510.0, 8.0, 225.0, 2.0, 120.0, 0.0]

    def predict(joints):
        fk_samples.append(joints[4])
        return measured

    def joint(joints, vel, acc):
        joint_commands.append((joints.copy(), vel, acc))
        move_joint(joints, vel, acc)
        if len(joint_commands) == 1:
            robot._pose = measured.copy()

    def linear(pose, vel, acc):
        move_linear(pose, vel, acc)
        if pose[4] == measured[4]:
            tilted_moves.append((pose, vel, acc))
            robot._joints[0] = 12.0

    monkeypatch.setattr(robot, "predict_forward_pose", predict)
    monkeypatch.setattr(robot, "move_joint", joint)
    monkeypatch.setattr(robot, "move_linear_6d", linear)
    result = run_goal(node, GoalHandle("reorient", target=[332.5, 0.0, 40.0, 0.0]))

    assert result.success
    assert fk_samples == [72.5, 55.0, 72.5, 90.0]
    assert tilted_moves == [
        ([565.0, 8.0, 65.0, *measured[3:]], 20.0, 30.0),
        ([565.0, 8.0, 225.0, *measured[3:]], 20.0, 30.0),
    ]
    assert joint_commands == [
        ([0.0, 0.0, 90.0, 0.0, 55.0, 0.0], 20.0, 30.0),
        ([12.0, 0.0, 90.0, 0.0, 90.0, 0.0], 20.0, 30.0),
    ]


@pytest.mark.parametrize("unsafe_j5", [30.0, 39.0, None])
def test_edge_pivot_blocks_unsafe_live_tilt(node, monkeypatch, unsafe_j5):
    robot = node._robot
    move_linear = robot.move_linear_4d

    def linear(pose, *args, **kwargs):
        move_linear(pose, *args, **kwargs)
        if unsafe_j5 is not None and pose[2] == 110.0:
            robot._joints[4] = unsafe_j5

    def predict(joints):
        assert unsafe_j5 is None
        return [721.0, 0.0, 230.0, 0.0, 120.0, 0.0]

    monkeypatch.setattr(robot, "move_linear_4d", linear)
    monkeypatch.setattr(robot, "predict_forward_pose", predict)
    monkeypatch.setattr(robot, "move_joint", lambda *_: pytest.fail("안전 검사 실패 후 J5 회전"))
    node._apply_depth = False
    handle = GoalHandle("reorient")
    result = run_goal(node, handle)

    assert result.error_code == "OUT_OF_REACH"
    assert result.stopped_for_safety
    assert handle.feedback[-1] == "pivot_lift"


def test_edge_pivot_caps_live_j5_at_77_deg_safely(node, monkeypatch):
    # 실물 [312.57, 0, 102.1] 측정값 J5=+77.76°에서 특이점 여유(|J5|>=20°)를 지키며 35° 완주
    robot = node._robot
    move_linear = robot.move_linear_4d
    move_joint = robot.move_joint
    j5_targets = []

    def linear(pose, *args, **kwargs):
        move_linear(pose, *args, **kwargs)
        if abs(pose[2] - 102.0) < 1.0:
            robot._joints[4] = 77.76

    def joint(joints, vel, acc):
        j5_targets.append(joints[4])
        move_joint(joints, vel, acc)

    monkeypatch.setattr(robot, "move_linear_4d", linear)
    monkeypatch.setattr(robot, "move_joint", joint)
    result = run_goal(node, GoalHandle("reorient", target=[330.0, 0.0, 50.0, 0.0]))
    assert result.success
    assert j5_targets == [pytest.approx(42.76), pytest.approx(77.76)]


def test_edge_pivot_falls_back_to_gentle_flip_at_outer_display_edge(node):
    # [480, 0, 40, 0]은 edge_pivot_flip 드래그가 x_max(720)를 넘지만 gentle_flip은 안전하게 통과
    handle = GoalHandle("reorient", target=[480.0, 0.0, 40.0, 0.0])
    result = run_goal(node, handle)
    assert result.success
    assert "gentle_tilt_j5" in handle.feedback
    assert "place_flip" in handle.feedback


def test_edge_pivot_checks_fkin_before_restore_j5(node, monkeypatch):
    calls = []

    def predict(joints):
        calls.append(joints[4])
        # 기울기 검사 2회(60, 30)는 통과, 복원 검사 첫 단계에서 범위 이탈 시뮬레이션
        if len(calls) > 2:
            return [725.0, 0.0, 230.0, 0.0, 180.0, 0.0]
        return [400.0, 0.0, 200.0, 0.0, 120.0, 0.0]

    monkeypatch.setattr(node._robot, "predict_forward_pose", predict)
    handle = GoalHandle("reorient", target=[350.0, 20.0, 40.0, 0.0])
    result = run_goal(node, handle)
    assert not result.success
    assert result.error_code == "OUT_OF_REACH"
    assert result.stopped_for_safety
    assert handle.feedback[-1] == "lift_after_flip"


def test_continuous_ik_preserves_elbow_and_prefers_wrist_continuity(node, monkeypatch):
    robot = node._robot
    reference = [0, 0, 80, 0, 80, 0]
    pose = [560, 0, 100, 0, 105, 0]
    solutions = [
        [0, 0, -11, 0, 80, 0],
        [0, 0, 80, 180, 80, 180],
        [0, 0, 81, 0, 80, 0],
        [0, 10, 120, 1, -50, 1],
        [0, 0, 80, 5, 80, 5],
        [0, 0, 82, 0, 80, 0],
        [0] * 6,
    ]
    queried = []

    def ikin(target, solution, *, ref):
        assert target == pose and ref == 0
        queried.append(solution)
        return solutions[solution]

    def fkin(joints, *, ref):
        if joints == solutions[2]:
            return [590, *pose[1:]]
        if joints == solutions[5]:
            return [*pose[:3], 0, 140, 0]
        return pose

    monkeypatch.setattr(robot, "_dry_run", False)
    monkeypatch.setattr(robot, "_api", SimpleNamespace(ikin=ikin, fkin=fkin, DR_BASE=0), raising=False)
    monkeypatch.setattr(robot, "_posx", list, raising=False)
    monkeypatch.setattr(robot, "_posj", list, raising=False)
    assert robot.solve_continuous_ik(pose, reference) == solutions[3]
    assert queried == list(range(8))

    # J6 경계 근처에서 j6_limits 필터가 범위 초과 후보를 정렬 전에 제외하는지 확인
    near_limit_ref = [0, 0, 80, 0, 80, 145]
    solutions[3] = [0, 10, 120, 0, -50, 151]  # 더 가깝지만 J6 한계 초과
    solutions[4] = [0, 10, 120, 2, -50, 148]  # J6 허용 범위 안
    assert robot.solve_continuous_ik(pose, near_limit_ref, j6_limits=(-150.0, 150.0)) == solutions[4]

    # 손목 방향이나 J2 제한을 위반한 후보가 유효한 후보보다 먼저 선택되지 않아야 합니다.
    solutions[:] = [
        [0, 93, 80, 0, 80, 0],
        [0, 0, 80, 0, -1, 0],
        [0] * 6,
        [0, 90, 80, 3, 80, 3],
        *([[0] * 6] * 4),
    ]
    assert robot.solve_continuous_ik(
        pose, [0, 45, 80, 0, 80, 0], max_j2_abs=92.0, preserve_wrist_direction=True,
    ) == solutions[3]


@pytest.mark.parametrize(("grip_detected", "edge_offset_mm", "expected_y"), [
    (True, 65.0, -65),
    (False, 65.0, -65),
    (True, 50.0, -50),
    (True, None, -65),
])
def test_back_tilt_vertical_flip_execution(node, monkeypatch, grip_detected, edge_offset_mm, expected_y):
    monkeypatch.setitem(node._grasp.products["pepero_almond"], "vertical_edge_offset_mm", edge_offset_mm)
    original_params = dict(node._vertical_flip_params)
    robot = node._robot
    node._velocity = 20.0
    robot._pose[2] = 100.0
    app = [20, -9, 110, -28, 90, 22]
    grip = [20, 3, 128, -32, 63, 38]
    mid = [-3, -12, 97, 0, 96, -3]
    end = [-54, 44, 107, 38, 108, -73]
    retreat_j = [-3, -10, 90, 0, 95, -3]
    solutions = iter([app, grip, mid, end, retreat_j])
    ik_calls, commands = [], []

    def solve(pose, reference, **kwargs):
        ik_calls.append((pose, reference, kwargs))
        return next(solutions)

    monkeypatch.setattr(robot, "solve_continuous_ik", solve)
    monkeypatch.setattr(robot, "move_joint", lambda *args: commands.append(("joint", *args)))
    monkeypatch.setattr(robot, "move_linear_6d", lambda *args: commands.append(("raise", *args)))
    monkeypatch.setattr(node._gripper, "open_mm", lambda *args: commands.append(("open", *args)))
    monkeypatch.setattr(node._gripper, "move_mm", lambda *args: commands.append(("grasp", *args)))
    monkeypatch.setattr(node._gripper, "is_grip_detected", lambda: grip_detected)

    handle = GoalHandle("reorient", target=[300.0, 0.0, 40.0, 0.0], category="pepero_almond")
    result = run_goal(node, handle)
    assert [(pose, ref_j) for pose, ref_j, _ in ik_calls] == [
        ([300, expected_y, 230, 90, -150, 90], [0, 0, 90, 0, 90, 0]),
        ([300, expected_y, 25, 90, -150, 90], app),
        ([300, 0, 215, 0, 180, 0], app),
        ([300, 145, 145, 90, -125, 90], mid),
        ([300, 0, 260, 0, 180, 0], mid),
    ]
    assert node._vertical_flip_params == original_params
    assert ik_calls[0][2]["max_joint_deltas"][0] == 180.0
    assert all(kw["j6_limits"] == (-150.0, 150.0) for _, _, kw in ik_calls)
    assert commands[:6] == [
        ("open", 108.0, 15.0),
        ("raise", [380, 0, 230, 0, 180, 0], 20.0, 30.0),
        ("joint", app, 20.0, 30.0),
        ("joint", grip, 20.0, 30.0),
        ("grasp", 84.0, 3.0),
        ("joint", app, 20.0, 30.0),
    ]
    assert handle.feedback[:4] == ["open_gripper", "approach_back", "descend_back", "grasp"]
    if grip_detected:
        assert result.success
        assert list(result.final_pose) == [300.0, 0.0, 260.0, 0.0]
        assert handle.feedback[4:] == [
            "lift_back", "mid_upright", "flip_over", "release_flip", "lift_after_flip", "retreat",
        ]
        assert commands[6:] == [
            ("joint", mid, 20.0, 30.0),
            ("joint", end, 20.0, 30.0),
            ("open", 108.0, 15.0),
            ("joint", mid, 20.0, 30.0),
            ("joint", retreat_j, 20.0, 30.0),
        ]
    else:
        assert not result.success and result.stopped_for_safety
        assert result.error_code == "GRASP_FAIL"
        assert handle.feedback[4:] == ["grasp_fail_retreat", "grasp_fail_release"]
        assert commands[6:] == [("open", 108.0, 3.0)]


def test_postick_front_vertical_flip_execution(node, monkeypatch):
    ik_poses, gripper_commands = [], []

    def solve(pose, reference, **kwargs):
        ik_poses.append(pose)
        return reference

    monkeypatch.setattr(node._robot, "solve_continuous_ik", solve)
    monkeypatch.setattr(node._gripper, "open_mm", lambda *args: gripper_commands.append(("open", *args)))
    monkeypatch.setattr(node._gripper, "move_mm", lambda *args: gripper_commands.append(("grasp", *args)))
    monkeypatch.setattr(node._gripper, "is_grip_detected", lambda: True)

    handle = GoalHandle("reorient", category="postick_front")
    assert run_goal(node, handle).success
    assert handle.feedback == [
        "open_gripper", "approach_back", "descend_back", "grasp", "lift_back",
        "mid_upright", "flip_over", "release_flip", "lift_after_flip", "retreat",
    ]
    assert [pose[3:] for pose in ik_poses] == [
        [-45.0, -130.0, -90.0], [-45.0, -130.0, -90.0],
        [0.0, 180.0, 0.0], [90.0, -105.0, 90.0], [0.0, 180.0, 0.0],
    ]
    assert gripper_commands == [("open", 70.0, 18.0), ("grasp", 0.0, 18.0), ("open", 70.0, 18.0)]


def test_postick_front_vertical_flip_slides_in_after_outside_descent(node, monkeypatch):
    monkeypatch.setitem(node._grasp.products["postick"], "vertical_slide_in_y_mm", 20.0)
    handle = GoalHandle("reorient", category="postick_front")
    progress = []
    publish_feedback = handle.publish_feedback

    def record_feedback(feedback):
        publish_feedback(feedback)
        progress.append(feedback.progress)

    monkeypatch.setattr(handle, "publish_feedback", record_feedback)
    assert run_goal(node, handle).success
    assert handle.feedback == [
        "open_gripper", "approach_back", "descend_outside", "slide_in_grasp", "grasp",
        "lift_back", "mid_upright", "flip_over", "release_flip", "lift_after_flip", "retreat",
    ]
    assert progress == pytest.approx([step / 11 for step in range(1, 12)])


@pytest.mark.parametrize(("failure", "code"), [
    ("ik", "OUT_OF_REACH"),
    ("path_missing", "OUT_OF_REACH"),
    ("z_min", "Z_MIN_VIOLATION"),
    ("workspace", "OUT_OF_REACH"),
])
def test_back_tilt_vertical_flip_preflight_rejects_before_motion(node, monkeypatch, failure, code):
    robot = node._robot
    monkeypatch.setattr(node, "_dry_run", False)
    fk_calls = []
    ik_calls = []

    def solve(pose, reference, **kwargs):
        ik_calls.append(pose)
        return None if failure == "ik" and len(ik_calls) == 4 else reference

    def predict(joints):
        fk_calls.append(joints)
        if len(fk_calls) == 1:
            return {
                "path_missing": None,
                "z_min": [350, 0, 14, 0, 140, 0],
                "workspace": [721, 0, 180, 0, 140, 0],
            }[failure]
        return [350, 0, 180, 0, 140, 0]

    monkeypatch.setattr(robot, "solve_continuous_ik", solve)
    monkeypatch.setattr(robot, "predict_forward_pose", predict)
    for device, methods in [
        (robot, ["move_joint", "move_linear_4d", "move_linear_6d"]),
        (node._gripper, ["open_mm", "move_mm"]),
    ]:
        for method in methods:
            monkeypatch.setattr(device, method, lambda *args: pytest.fail("사전 검증 중 장치가 움직였습니다."))

    handle = GoalHandle("reorient", category="pepero_almond")
    result = run_goal(node, handle)
    assert not result.success and result.stopped_for_safety
    assert result.error_code == code
    assert handle.feedback == []


def test_back_tilt_vertical_flip_checks_approach_arc_before_first_movej(node, monkeypatch):
    robot = node._robot
    monkeypatch.setattr(node, "_dry_run", False)
    fk_count = 0

    def solve(pose, reference, **kwargs):
        return [0.0, 10.0, 90.0, -30.0, 90.0, 0.0]

    def predict(joints):
        nonlocal fk_count
        fk_count += 1
        # 사전 경로 검사(4+4+5+4+4+4+4=29회, ㄷ자 이탈 포함) 통과 후, approach_back FK에서 범위 이탈
        if fk_count > 29:
            return [725.0, 0.0, 180.0, 0.0, 140.0, 0.0]
        return [350.0, 0.0, 180.0, 0.0, 140.0, 0.0]

    monkeypatch.setattr(robot, "solve_continuous_ik", solve)
    monkeypatch.setattr(robot, "predict_forward_pose", predict)
    monkeypatch.setattr(robot, "move_joint", lambda *args: pytest.fail("접근 경로 FK 실패 후 move_joint 호출"))
    monkeypatch.setattr(node._gripper, "open_mm", lambda *args: None)

    handle = GoalHandle("reorient", target=[300.0, 0.0, 40.0, 0.0], category="pepero_almond")
    result = run_goal(node, handle)
    assert not result.success and result.stopped_for_safety
    assert result.error_code == "OUT_OF_REACH"
    assert handle.feedback == ["open_gripper", "approach_back"]


def test_mock_robot_supports_product_back_tilt_vertical_flip(tmp_path, monkeypatch):
    from store_robot_control.nodes.mock_robot import MockRobot

    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path))
    cfg_dir = make_test_config_dir(tmp_path)
    rclpy.init(args=[
        "--ros-args",
        "-p", f"config_dir:={cfg_dir}",
        "-p", "step_delay_sec:=0.0",
        "-p", f"log_dir:={tmp_path}",
    ])
    mock = None
    try:
        mock = MockRobot()
        handle = GoalHandle("reorient", target=[300.0, 0.0, 40.0, 0.0], category="pepero_almond")
        result = run_goal(mock, handle)
        assert result.success
        assert result.error_code == "OK"
        assert handle.feedback[0] == "approach_back"
        assert handle.feedback[-1] == "retreat"

        postick = GoalHandle("reorient", category="postick_front")
        postick_result = run_goal(mock, postick)
        assert postick_result.success
        assert postick_result.error_code == "OK"
        assert postick.feedback == [
            "approach_back", "descend_back", "grasp", "lift_back", "mid_upright",
            "flip_over", "release_flip", "lift_after_flip", "retreat",
        ]

        # apply_grasp_depth_offset=True 일관성: target Z=290 -> 보정 Z=275로 실행기와 동일하게 통과
        high_handle = GoalHandle("reorient", target=[300.0, 0.0, 290.0, 0.0], category="pepero_almond")
        high_result = run_goal(mock, high_handle)
        assert high_result.success
        assert high_result.error_code == "OK"
    finally:
        if mock is not None:
            mock.destroy_node()
        rclpy.try_shutdown()


def test_back_tilt_vertical_flip_rotates_tilt_axis_with_rz(node, monkeypatch):
    robot = node._robot
    ik_poses = []

    def solve(pose, reference, **kwargs):
        ik_poses.append(pose)
        return reference

    monkeypatch.setattr(robot, "solve_continuous_ik", solve)
    monkeypatch.setattr(robot, "move_joint", lambda *args: None)
    monkeypatch.setattr(robot, "move_linear_6d", lambda *args: None)
    monkeypatch.setattr(node._gripper, "open_mm", lambda *args: None)
    monkeypatch.setattr(node._gripper, "move_mm", lambda *args: None)
    monkeypatch.setattr(node._gripper, "is_grip_detected", lambda: True)

    handle = GoalHandle("reorient", target=[350.0, 20.0, 40.0, 25.0], category="pepero_almond")
    result = run_goal(node, handle)
    assert result.success
    assert ik_poses[0][3:] == pytest.approx([65.0, -150.0, 90.0])
    assert ik_poses[1][3:] == pytest.approx([65.0, -150.0, 90.0])
    assert ik_poses[2][3:] == pytest.approx([0.0, 180.0, 25.0])
    assert ik_poses[3][3:] == pytest.approx([65.0, -125.0, 90.0])
    assert ik_poses[4][3:] == pytest.approx([0.0, 180.0, 25.0])

@pytest.mark.parametrize("category, stage, expected_fkin_checks", [
    ("drink_lying", "roll_90", 16),
])
def test_drink_reorient_dry_run_and_mock_parity(node, tmp_path, monkeypatch, category, stage, expected_fkin_checks):
    from store_robot_control.nodes.mock_robot import MockRobot

    mock = MockRobot(parameter_overrides=[
        Parameter("config_dir", value=str(make_test_config_dir(tmp_path))),
        Parameter("step_delay_sec", value=0.0),
        Parameter("log_dir", value=str(tmp_path)),
    ])
    checks = []
    check_path = node._check_joint_path_fkin

    def record_check(start, end):
        checks.append((start, end))
        check_path(start, end)

    monkeypatch.setattr(node, "_check_joint_path_fkin", record_check)
    try:
        target = [350.0, -20.0, 150.0, 25.0]
        executor_goal = GoalHandle("reorient", target=target, category=category)
        mock_goal = GoalHandle("reorient", target=target, category=category)
        executor_result = run_goal(node, executor_goal)
        mock_result = run_goal(mock, mock_goal)
        assert executor_result.success and mock_result.success
        assert list(executor_result.final_pose) == list(mock_result.final_pose)
        assert node._robot.get_current_joints()[5] == mock._j6
        assert executor_goal.feedback == ["open_gripper", *mock_goal.feedback]
        assert stage in executor_goal.feedback
        assert len(checks) == expected_fkin_checks

        for server in (node, mock):
            assert run_goal(server, GoalHandle("scan_pose")).success
            front = run_goal(server, GoalHandle("scan_front_pose"))
            assert front.success and list(front.final_pose) == [350.0, 0.0, 220.0, 0.0]
            server._guard.poses.pop("scan_front_pose_cartesian")
        for server in (node, mock):
            missing = run_goal(server, GoalHandle("scan_front_pose"))
            assert missing.error_code == "INVALID_ACTION"
            assert not missing.stopped_for_safety
    finally:
        mock.destroy_node()

def test_long_axis_roll_rejects_unsafe_intermediate_z_before_joint_move(node, monkeypatch):
    def unsafe_intermediate(joints):
        return [350.0, 20.0, 0.0, 0.0, 90.0, 0.0]

    joint_moves = []
    monkeypatch.setattr(node._robot, "predict_forward_pose", unsafe_intermediate)
    monkeypatch.setattr(node._robot, "move_joint", lambda *args, **kwargs: joint_moves.append(args))
    handle = GoalHandle("reorient", category="drink_lying")
    result = run_goal(node, handle)
    assert result.error_code == "Z_MIN_VIOLATION"
    assert result.stopped_for_safety
    assert handle.feedback[-1] == "approach"
    assert not joint_moves


def test_camera_orbit_dry_run_and_mock_parity(node, tmp_path, monkeypatch):
    from store_robot_control.nodes.mock_robot import MockRobot
    from store_robot_control.nodes import executor_node, mock_robot

    mock = MockRobot(parameter_overrides=[
        Parameter("config_dir", value=str(make_test_config_dir(tmp_path))),
        Parameter("step_delay_sec", value=0.0),
        Parameter("log_dir", value=str(tmp_path)),
    ])
    target = [350.0, -20.0, 150.0, 25.0]
    node._camera_orbit["num_steps"] = mock._reorient["camera_orbit_steps"] = 4
    events = []
    solve = node._robot.solve_continuous_ik
    move = node._robot.move_joint

    def solve_ik(*args, **kwargs):
        events.append(("ik", kwargs["max_joint_deltas"], kwargs["max_j3_abs"]))
        return solve(*args, **kwargs)

    def move_joint(*args, **kwargs):
        events.append(("move", args[1:]))
        return move(*args, **kwargs)

    def unexpected_gripper_call(*args):
        pytest.fail("비접촉 스캔에서 그리퍼가 호출됐습니다.")

    monkeypatch.setattr(node._robot, "solve_continuous_ik", solve_ik)
    monkeypatch.setattr(node._robot, "move_joint", move_joint)
    for name in ("open_mm", "move_mm", "is_grip_detected"):
        monkeypatch.setattr(node._gripper, name, unexpected_gripper_call)
    for module in (executor_node, mock_robot):
        planner = module.plan_camera_orbit_scan

        def check_target(pose, *args, planner=planner, **kwargs):
            assert pose == target
            return planner(pose, *args, **kwargs)

        monkeypatch.setattr(module, "plan_camera_orbit_scan", check_target)
    try:
        executor_goal = GoalHandle("reorient", target=target, category="drink_standing")
        mock_goal = GoalHandle("reorient", target=target, category="drink_standing")
        executor_result = run_goal(node, executor_goal)
        mock_result = run_goal(mock, mock_goal)
        assert executor_result.success and mock_result.success
        assert list(executor_result.final_pose) == list(mock_result.final_pose)
        assert executor_goal.feedback == mock_goal.feedback == [
            "approach_orbit", "orbit_45", "orbit_60", "orbit_75", "orbit_90",
        ]
        count = len(executor_goal.feedback)
        assert [event[0] for event in events] == ["ik"] * count + ["move"] * count
        assert events[0][1] == (160.0, 120.0, 120.0, 120.0, 140.0, 300.0)
        assert events[1][1] == (65.0, 60.0, 65.0, 65.0, 65.0, 90.0)
        assert all(event[2] == 134.0 for event in events[:count])
        assert all(event[1] == (30.0, 30.0) for event in events[count:])
    finally:
        mock.destroy_node()


def test_camera_orbit_cancel_during_pause(node, monkeypatch):
    from store_robot_control.nodes import executor_node

    handle = GoalHandle("reorient", target=[350, 0, 150, 0], category="drink_standing")
    node._step_delay = 0.01

    def cancel_during_pause(duration):
        if handle.feedback[-1] == "orbit_45" and duration < node._step_delay:
            handle.is_cancel_requested = True

    monkeypatch.setattr(executor_node, "sleep", cancel_during_pause)
    result = run_goal(node, handle)
    assert result.error_code == "CANCELED"
    assert handle.status == "canceled"
    assert handle.feedback == ["approach_orbit", "orbit_45"]


def test_camera_orbit_rejects_late_ik_failure_before_any_move(node, monkeypatch):
    solve = node._robot.solve_continuous_ik
    count = 0

    def fail_last(*args, **kwargs):
        nonlocal count
        count += 1
        return None if count == 4 else solve(*args, **kwargs)

    monkeypatch.setattr(node._robot, "solve_continuous_ik", fail_last)
    monkeypatch.setattr(node._robot, "move_joint", lambda *a, **kw: pytest.fail("사전 검사 완료 전 이동"))
    handle = GoalHandle("reorient", target=[350, 0, 150, 0], category="drink_standing")
    result = run_goal(node, handle)
    assert result.error_code == "OUT_OF_REACH"
    assert not handle.feedback


def test_camera_orbit_raises_before_low_approach(node, monkeypatch):
    robot = node._robot
    robot.set_simulated_reference_pose([380, 0, 182, 0, 180, 0])
    move = robot.move_joint
    poses = []

    def record_pose(*args, simulated_pose):
        poses.append(simulated_pose)
        return move(*args, simulated_pose=simulated_pose)

    monkeypatch.setattr(robot, "move_joint", record_pose)
    handle = GoalHandle("reorient", target=[350, -65, 150, 0], category="drink_standing")
    assert run_goal(node, handle).success
    assert len(poses) == 5
    assert poses[0] == [380, 0, 280, 0, 180, 0]
    assert poses[1][2] < poses[0][2]
    assert handle.feedback == ["approach_orbit", "orbit_45", "orbit_67.5", "orbit_90"]


def test_camera_orbit_rejects_fk_path_near_bottle_before_motion(node, monkeypatch):
    robot = node._robot
    warnings = []
    monkeypatch.setattr(node.get_logger(), "warning", warnings.append)
    monkeypatch.setattr(robot, "predict_forward_pose", lambda joints: [350, 0, 100, 0, 90, 0])
    monkeypatch.setattr(robot, "move_joint", lambda *a, **kw: pytest.fail("위험 경로로 이동"))
    handle = GoalHandle("reorient", target=[350, 0, 150, 0], category="drink_standing")
    assert run_goal(node, handle).error_code == "OUT_OF_REACH"
    assert not handle.feedback
    assert any("approach_orbit 경로 검사 실패" in message and "세워진 병" in message
               for message in warnings)


@pytest.mark.parametrize("use_legacy_j6_delta", [False, True])
def test_camera_orbit_lifts_from_directly_above_flip_zone(node, monkeypatch, use_legacy_j6_delta):
    # 실물 재현: 직전 작업 후 플립존 바로 위(Z=130) 대기 자세에서도 수직 상승 후 궤도 스캔을 시작합니다.
    robot = node._robot
    robot.set_simulated_reference_pose([275.1, 0.1, 130.0, 18.5, -180.0, 108.5])
    # 당시 읽기 전용 IK 기록의 상승 J6와 궤도 관절 해를 사용해 첫 접근의 관절 연속성을 재현합니다.
    solutions = iter([
        [-0.73, -10.89, 84.39, -0.10, 106.51, 88.88],
        [104.40, -1.57, 115.72, -30.74, 118.70, -122.34],
        [104.3, 9.8, 126.3, -27.0, 99.4, -111.3],
        [81.1, 22.0, 108.9, -28.1, 103.7, -114.2],
        [62.6, 33.6, 89.8, -25.8, 111.9, -114.8],
    ])
    monkeypatch.setattr(robot, "get_current_joints", lambda: [-1.3, -12.7, 109.3, 0.0, 83.4, 88.9])

    def solve_recorded_pose(pose, reference, *, max_joint_deltas, max_j3_abs, j6_limits,
                            max_j2_abs, preserve_wrist_direction):
        candidate = next(solutions)
        if use_legacy_j6_delta and max_joint_deltas[-1] == 300.0:
            max_joint_deltas = (*max_joint_deltas[:-1], 160.0)
        if (abs(candidate[1]) > max_j2_abs or abs(candidate[2]) > max_j3_abs
                or not j6_limits[0] <= candidate[5] <= j6_limits[1]
                or (preserve_wrist_direction and candidate[4] * reference[4] <= 0)
                or any(abs(a - b) > limit for a, b, limit in zip(candidate, reference, max_joint_deltas))):
            return None
        return candidate

    monkeypatch.setattr(robot, "solve_continuous_ik", solve_recorded_pose)
    move = robot.move_joint
    poses = []

    def record_pose(*args, simulated_pose):
        poses.append(simulated_pose)
        return move(*args, simulated_pose=simulated_pose)

    monkeypatch.setattr(robot, "move_joint", record_pose)
    handle = GoalHandle("reorient", target=[275.1, 0.1, 15.0, 0.0], category="drink_standing")
    warnings = []
    monkeypatch.setattr(node.get_logger(), "warning", warnings.append)
    result = run_goal(node, handle)
    if use_legacy_j6_delta:
        assert result.error_code == "OUT_OF_REACH"
        assert not poses
        assert not handle.feedback
        assert any("approach_orbit의 연속 관절 해가 없습니다" in message for message in warnings)
        return
    assert result.success, result.error_code
    assert poses[0][:3] == pytest.approx([275.1, 0.1, 280.0])
    assert handle.feedback == ["approach_orbit", "orbit_45", "orbit_67.5", "orbit_90"]


@pytest.mark.parametrize("target_rz", [-32.87, -25.03, 14.55, -53.92])
def test_pick_place_after_scan_inbound_pose_unwinds_j6(node, target_rz, monkeypatch):
    # 실기 로그 재현: 실제 workspace_zones.yaml의 scan_inbound_pose(J6=+145.73°, ry=-158.80°) 직후
    # 비전 검출값 [258.85, -459.09, -89.22, target_rz] -> 실기 확정 파지점 [231.35, -486.09, -129.22, 0.0] 보정 검증
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    # 향후 teach_zones 9번으로 수직 스캔 자세가 저장되더라도 경사 스캔 J6 복원 회귀 검증이 유지되도록 고정
    node._guard.poses["scan_inbound_pose_joint_deg"] = [-36.98, -7.47, 103.94, -19.49, 74.16, 145.73]
    node._guard.poses["scan_inbound_pose_cartesian"] = [229.17, -313.59, 162.24, 80.48, -158.80, -100.26]
    poses, grips = [], []
    orig_move = node._robot.move_linear_4d
    orig_grip = node._gripper.move_mm
    monkeypatch.setattr(
        node._robot, "move_linear_4d", lambda p, *a, **k: (poses.append(list(p)), orig_move(p, *a, **k))[1],
    )
    monkeypatch.setattr(
        node._gripper, "move_mm", lambda w, f: (grips.append((w, f)), orig_grip(w, f))[1],
    )
    scan_res = run_goal(node, GoalHandle("scan_inbound_pose"))
    assert scan_res.success
    pick_res = run_goal(node, GoalHandle(
        "pick_place",
        target=[258.85, -459.09, -89.22, target_rz],
        destination=[275.1, 0.1, 15.0, 0.0],
        category="pepero_almond",
    ))
    assert pick_res.success, pick_res.error_code
    assert abs(node._robot.get_current_joints()[5]) <= 150.0
    assert poses[0] == pytest.approx([258.85, -459.09, -111.22, -target_rz])
    assert grips == [(76.0, 5.0)]


def test_postick_inbound_selects_inner_corner_and_equivalent_dest_rz(node, monkeypatch):
    # 바깥 코너가 이송 반경을 넘으면 배치에도 반대 코너를 적용한다.
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    node._guard.poses["scan_inbound_pose_joint_deg"] = [-36.98, -7.47, 103.94, -19.49, 74.16, 145.73]
    node._guard.poses["scan_inbound_pose_cartesian"] = [229.17, -313.59, 162.24, 80.48, -158.80, -100.26]
    poses = []
    orig_move = node._robot.move_linear_4d
    monkeypatch.setattr(
        node._robot, "move_linear_4d", lambda p, *a, **k: (poses.append(list(p)), orig_move(p, *a, **k))[1],
    )
    assert run_goal(node, GoalHandle("scan_inbound_pose")).success
    pick_res = run_goal(node, GoalHandle(
        "pick_place",
        target=[238.45, -472.77, -51.93, 40.94],
        destination=[275.1, 0.1, 15.0, -90.0],
        category="postick",
    ))
    assert pick_res.success, pick_res.error_code
    # poses[0]은 scan_inbound_pose에서 Z=260 수직 상승, poses[1]이 실제 파지 하강점(안쪽 코너 +94.06°)
    assert hypot(poses[1][0], poses[1][1]) < 610.0
    assert poses[1][3] == pytest.approx(94.06)
    assert pick_res.final_pose[:2] == pytest.approx([173.1, -59.9])
    assert pick_res.final_pose[3] == pytest.approx(45.0)


@pytest.mark.parametrize(("source_z", "expected_pick_z"), [(51.31, 55.0), (64.0, 55.0)])
def test_standing_drink_pick_inbound_to_flip_zone(node, monkeypatch, source_z, expected_pick_z):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    assert run_goal(node, GoalHandle("scan_inbound_pose")).success

    from store_robot_control.hardware.dsr_interface import _zyz_matrix

    steps = []
    grip = Mock(wraps=node._gripper.move_mm)
    release = Mock(wraps=node._gripper.open_mm)
    monkeypatch.setattr(node._gripper, "move_mm", grip)
    monkeypatch.setattr(node._gripper, "open_mm", release)
    original_step = node._step

    def record_step(handle, stage, index, total, command, *args):
        result = original_step(handle, stage, index, total, command, *args)
        steps.append((stage, node._robot.get_current_pose_6d()))
        return result

    monkeypatch.setattr(node, "_step", record_step)
    result = run_goal(node, GoalHandle(
        "pick_place",
        target=[237.13, -491.55, source_z, 0.0],
        destination=[275.1, 0.1, 15.0, 0.0],
        category="drink_standing",
    ))

    assert result.success, result.error_code
    poses = dict(steps)
    assert poses["descend"][:3] == pytest.approx([237.13, -491.55, expected_pick_z])
    assert poses["lift"][2] == pytest.approx(240.0)
    assert poses["transit"][2] == pytest.approx(240.0)
    assert [stage for stage, _ in steps[6:15]] == [
        "place", "release_standing", "lift_above_bottle", "side_clearance", "side_descend",
        "orient_side", "side_grip", "grasp_body", "lift_body",
    ]
    assert poses["place"] == pytest.approx([275.1, 0.1, 175.0, 0.0, 180.0, 0.0])
    assert poses["release_standing"] == poses["place"]
    assert poses["lift_above_bottle"] == pytest.approx([275.1, 0.1, 250.0, 0.0, 180.0, 0.0])
    assert poses["side_clearance"] == pytest.approx([275.1, -134.9, 250.0, 0.0, 180.0, 0.0])
    assert poses["side_descend"] == pytest.approx([275.1, -134.9, 130.0, 0.0, 180.0, 0.0])
    assert poses["orient_side"][:3] == pytest.approx(poses["side_descend"][:3])
    assert poses["side_grip"][:3] == pytest.approx([275.1, 0.1, 130.0])
    assert poses["side_grip"][3:] == poses["orient_side"][3:]
    assert poses["grasp_body"] == poses["side_grip"]
    assert [row[2] for row in _zyz_matrix(*poses["side_grip"][3:])] == pytest.approx([0, 1, 0])
    assert grip.call_args_list == [call(20.0, 40.0), call(60.0, 40.0)]
    assert release.call_args_list[-2:] == [call(95.0, 40.0), call(95.0, 40.0)]

    assert poses["lift_body"] == pytest.approx([275.1, 0.1, 132.0, *poses["grasp_body"][3:]])
    lay_poses = [pose for stage, pose in steps if stage == "lay_down"]
    assert len(lay_poses) == 6
    for tilt, pose in zip(range(0, 91, 15), [poses["lift_body"], *lay_poses]):
        angle = radians(tilt)
        rotation = _zyz_matrix(*pose[3:])
        assert [row[0] for row in rotation] == pytest.approx([-1, 0, 0])
        assert [row[2] for row in rotation] == pytest.approx([0, cos(angle), -sin(angle)])
        assert pose[:2] == pytest.approx([275.1, 0.1 + 30.0 * sin(angle)])
        assert node._guard.validate_pose([*pose[:3], pose[5]]).ok

    # TCP 높이와 피치각의 선형 보간 구간에서 병의 원형 단면까지 검사합니다.
    lay_path = [poses["lift_body"], *lay_poses]
    for tilt, (first, second) in enumerate(zip(lay_path, lay_path[1:])):
        for sample in range(101):
            fraction = sample / 100
            tcp_z = first[2] + fraction * (second[2] - first[2])
            angle = radians(15 * (tilt + fraction))
            assert tcp_z - 115.0 * cos(angle) - 31.5 * sin(angle) >= 15.0 - 1e-9
    assert lay_poses[-1] == pytest.approx([275.1, 30.1, 48.5, 0, 180, 0])
    assert [stage for stage, _ in steps[-3:]] == ["lay_down", "release", "retreat"]
    assert poses["release"] == lay_poses[-1]
    assert poses["retreat"] == pytest.approx([275.1, 30.1, 240.0, 0, 180, 0])
    assert node._guard.check_j6_limit(node._robot.get_current_joints()[5])


@pytest.mark.parametrize(("side_j6", "alternate_j6", "expected_code"), [
    (169.0, None, "OK"),
    (176.0, None, "J6_LIMIT_VIOLATION"),
    (None, None, "OUT_OF_REACH"),
    (176.0, -31.0, "OK"),
    (None, -31.0, "OK"),
])
def test_standing_drink_orients_side_with_checked_joint_move(
    node, monkeypatch, side_j6, alternate_j6, expected_code,
):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    monkeypatch.setattr(node, "_dry_run", False)
    robot = node._robot
    side_descend = [275.1, -134.9, 130.0, 0.0, 180.0, 0.0]
    side = [275.1, -134.9, 130.0, 90.0, 90.0, 90.0]
    alternate_side = [*side[:5], -90.0]
    chosen_side = alternate_side if alternate_j6 is not None else side
    predicted_descend = [10.0, 20.0, 30.0, 40.0, 0.0, 50.0]
    actual_descend = [11.0, 20.0, 30.0, 40.0, 0.0, 51.0]
    oriented = [11.0, 20.0, 30.0, 40.0, 127.45, alternate_j6 if alternate_j6 is not None else side_j6]
    linear_poses = []
    predict = robot.predict_linear_joints
    linear = robot.move_linear_6d

    def predict_joints(pose, *, reference_joints):
        assert pose not in (side, alternate_side)
        if pose == side_descend:
            return predicted_descend
        if pose == [chosen_side[0], 0.1, *chosen_side[2:]]:
            assert reference_joints == oriented
            return oriented
        if alternate_j6 is not None and reference_joints == oriented:
            # 모의 IK가 대체 자세의 관절 해를 후속 직선 구간으로 이어갑니다.
            return oriented.copy()
        return predict(pose, reference_joints=reference_joints)

    def move_linear(pose, *args):
        assert pose not in (side, alternate_side)
        linear_poses.append(pose)
        linear(pose, *args)
        if pose == side_descend:
            robot._joints = actual_descend.copy()

    monkeypatch.setattr(robot, "predict_linear_joints", predict_joints)
    monkeypatch.setattr(robot, "predict_linear_j6", lambda pose: (robot.get_current_joints()[5], 0.0))
    monkeypatch.setattr(robot, "move_linear_6d", move_linear)
    monkeypatch.setattr(node, "_approach_joint_target", Mock(return_value=None))
    events = Mock()

    def solve(pose, reference, **constraints):
        if constraints.get("preserve_wrist_direction"):
            return reference.copy()
        assert pose[:3] == pytest.approx(side[:3])
        j6 = side_j6 if pose[5] == 90.0 else alternate_j6
        return [*oriented[:5], j6] if j6 is not None else None

    events.solve.side_effect = solve
    events.move.side_effect = robot.move_joint
    events.verify.side_effect = robot.verify_cartesian_arrival
    monkeypatch.setattr(robot, "solve_continuous_ik", events.solve)
    monkeypatch.setattr(node, "_check_joint_path_fkin", events.check)
    monkeypatch.setattr(robot, "move_joint", events.move)
    monkeypatch.setattr(robot, "verify_cartesian_arrival", events.verify)
    monkeypatch.setattr(node, "_enable_standing_drink_live", True)

    result = run_goal(node, GoalHandle(
        "pick_place", target=[237.13, -491.55, 51.31, 0.0],
        destination=[275.1, 0.1, 15.0, 0.0], category="drink_standing",
    ))

    constraints = dict(
        max_joint_deltas=(160.0, 120.0, 120.0, 180.0, 140.0, 300.0),
        max_j3_abs=134.0, max_j5_abs=130.0, j6_limits=(-175.0, 175.0), max_j2_abs=92.0,
    )
    side_calls = [args for args in events.solve.call_args_list if "max_j5_abs" in args.kwargs]
    assert side_calls[0] == call(side, predicted_descend, **constraints)
    assert result.error_code == expected_code
    if expected_code != "OK":
        events.move.assert_not_called()
        return
    assert result.success, result.error_code
    assert events.mock_calls[-4:] == [
        call.solve(chosen_side, actual_descend, **constraints),
        call.check(actual_descend, oriented),
        call.move(oriented, 25.0, 25.0, simulated_pose=chosen_side),
        call.verify(chosen_side),
    ]

    if alternate_j6 is not None:
        from store_vision.core.coordinate_math import pose_6d_to_matrix

        assert side_calls[1] == call(alternate_side, predicted_descend, **constraints)
        executed_pitch = linear_poses[-8:-1]
        assert len(executed_pitch) == 7
        assert executed_pitch[0][3:] == alternate_side[3:]
        assert executed_pitch[-1][2] == pytest.approx(48.5)
        for tilt, pose in zip(range(0, 91, 15), executed_pitch):
            rotation = pose_6d_to_matrix(pose)[:3, :3]
            assert rotation[:, 0] == pytest.approx([1, 0, 0])
            assert rotation[:, 2] == pytest.approx([0, cos(radians(tilt)), -sin(radians(tilt))])


@pytest.mark.parametrize("category", ["drink", "drink_lying", "drink_standing"])
@pytest.mark.parametrize("x, y", [(655.0, 9.8), (645.0, -126.8)])
@pytest.mark.parametrize("source_z, pick_z", [(-57.02, -103.0), (-45.0, -97.0)])
def test_lying_drink_from_inbound_box_to_tier_2(node, monkeypatch, category, x, y, source_z, pick_z):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    assert run_goal(node, GoalHandle("scan_inbound_pose")).success
    grip = Mock(wraps=node._gripper.move_mm)
    release = Mock(wraps=node._gripper.open_mm)
    monkeypatch.setattr(node._gripper, "move_mm", grip)
    monkeypatch.setattr(node._gripper, "open_mm", release)
    poses = {}
    original_step = node._step

    def record_step(handle, stage, index, total, command, *args):
        result = original_step(handle, stage, index, total, command, *args)
        poses[stage] = node._robot.get_current_pose_6d()
        return result

    monkeypatch.setattr(node, "_step", record_step)
    result = run_goal(node, GoalHandle(
        "pick_place", target=[249.57, -466.57, source_z, 0.0],
        destination=[x, y, 120.0, 90.0], category=category,
    ))

    assert result.success, result.error_code
    assert poses["descend"][2] == pytest.approx(pick_z)
    assert poses["transit"] == pytest.approx([x, y, 165.0, 0.0, 180.0, 90.0])
    assert poses["place"] == pytest.approx([x, y, 120.0, 0.0, 180.0, 90.0])
    assert poses["retreat"] == poses["transit"]
    assert poses["release"] == poses["place"]
    assert not any(stage.startswith("push_") for stage in poses)
    assert grip.call_args_list == [call(47.0, 23.0)]
    assert release.call_args_list == [call(95.0, 23.0), call(95.0, 23.0)]


@pytest.mark.parametrize(("observation", "push_y", "repick", "push_start_x"), [
    ([652.0, 21.0, 151.0, -85.0], 9.8, (652.0, 21.0, 90.0), 470.0),
    ([650.0, 9.8, 151.0, -55.0], 9.8, (650.0, 9.8, 55.0), 470.0),
    ([595.0, 21.0, 151.0, -75.0], 9.8, (595.0, 21.0, 75.0), 450.0),
    ([690.0, 60.0, 151.0, -90.0], 9.8, (665.0, 44.8, 90.0), 470.0),
    ([], 9.8, None, 470.0),
    ([652.0, 21.0, 151.0, float("nan")], 9.8, None, 470.0),
])
def test_align_drink_from_scan_pose(node, monkeypatch, observation, push_y, repick, push_start_x):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    assert run_goal(node, GoalHandle("scan_pose")).success
    steps = {}
    original_step = node._step

    def record_step(handle, stage, index, total, command, *args):
        result = original_step(handle, stage, index, total, command, *args)
        steps[stage] = (node._robot.get_current_pose_6d(), command, args)
        return result

    monkeypatch.setattr(node, "_step", record_step)
    joint = Mock(wraps=node._robot.move_joint)
    fk = Mock(wraps=node._check_joint_path_fkin)
    monkeypatch.setattr(node._robot, "move_joint", joint)
    monkeypatch.setattr(node, "_check_joint_path_fkin", fk)
    result = run_goal(node, GoalHandle(
        "align_drink", target=observation,
        destination=[655.0, 9.8, 120.0, 90.0], category="drink_lying",
    ))

    assert result.success, result.error_code
    joint.assert_called_once()
    fk.assert_called_once()
    assert max(joint.call_args.args[1:]) <= 15.0
    first_stage = "repick_pre" if repick else "push_pre"
    assert steps[first_stage][1] == node._transit_to_6d
    assert joint.call_args.kwargs["simulated_pose"] == steps[first_stage][0]
    push_stages = ["push_pre", "push_close", "push_down", "push_forward", "push_retreat", "push_open"]
    assert list(steps)[-6:] == push_stages
    assert steps["push_close"][2] == (0.0, 20.0)
    assert steps["push_open"][2] == (95.0, 20.0)

    for stage, x, z in [
        ("push_pre", push_start_x, 180.0),
        ("push_down", push_start_x, 135.0),
        ("push_forward", 570.0, 135.0),
        ("push_retreat", 570.0, 180.0),
    ]:
        assert steps[stage][0] == pytest.approx([x, push_y, z, 0.0, 180.0, 90.0])

    if repick:
        x, y, rz = repick
        assert list(steps)[:-6] == [
            "repick_pre", "repick_open", "repick_down", "repick_grip", "repick_lift",
            "replace_pre", "replace_down", "replace_release", "replace_retreat",
        ]
        assert steps["repick_down"][0] == pytest.approx([x, y, 130.0, 0.0, 180.0, rz])
        assert steps["repick_pre"][0] == pytest.approx([x, y, 180.0, 0.0, 180.0, rz])
        assert steps["repick_lift"][0] == pytest.approx([x, y, 145.0, 0.0, 180.0, rz])
        assert steps["replace_down"][0] == pytest.approx([x, 9.8, 130.0, 0.0, 180.0, 90.0])
        assert steps["replace_pre"][0] == pytest.approx([x, 9.8, 145.0, 0.0, 180.0, 90.0])
        assert steps["replace_retreat"][0] == pytest.approx([x, 9.8, 180.0, 0.0, 180.0, 90.0])
        assert steps["repick_open"][2] == steps["replace_release"][2] == (95.0, 23.0)
        assert steps["repick_grip"][2] == (47.0, 23.0)
    else:
        assert list(steps) == push_stages

    for _, command, args in steps.values():
        if command == node._move_linear_6d:
            assert max(args[-2:]) <= 20.0


@pytest.mark.parametrize("paired_reachable", [True, False])
def test_lying_drink_j6_fallback_pairs_yaw(node, monkeypatch, paired_reachable):
    from store_robot_control.nodes import executor_node
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    assert run_goal(node, GoalHandle("scan_inbound_pose")).success
    candidates = []
    linear_delta = executor_node.linear_j6_delta

    def record_delta(current, target):
        if current[0] < 300.0 and target[0] == 655.0:
            candidates.append((current[5], target[5]))
        return linear_delta(current, target)

    def approach_joints(pose, current, reference):
        j6 = -90.0 if pose[5] == -180.0 and paired_reachable else 160.0
        return [*reference[:5], j6]

    steps = {}
    original_step = node._step

    def record_step(handle, stage, index, total, command, *args):
        result = original_step(handle, stage, index, total, command, *args)
        steps[stage] = node._robot.get_current_pose_6d()
        return result

    monkeypatch.setattr(executor_node, "linear_j6_delta", record_delta)
    monkeypatch.setattr(node, "_approach_joint_target", approach_joints)
    monkeypatch.setattr(node, "_step", record_step)
    result = run_goal(node, GoalHandle(
        "pick_place", target=[249.57, -466.57, -57.02, 0.0],
        destination=[655.0, 9.8, 120.0, 90.0], category="drink",
    ))

    assert candidates == [(0.0, 90.0), (-180.0, -90.0)]
    if not paired_reachable:
        assert not result.success
        assert result.error_code == "J6_LIMIT_VIOLATION"
        assert not steps
        return
    assert result.success, result.error_code
    assert steps["descend"][5] == -180.0
    assert steps["place"][5] == -90.0
    assert list(steps)[-1] == "retreat"
    assert not any(stage.startswith("push_") for stage in steps)


@pytest.mark.parametrize(
    ("category", "target_rz", "dest_rz", "pick_yaw", "place_yaw"),
    [("postick", 45.0, -90.0, 0.0, -135.0), ("pepero_almond", 30.0, 180.0, -30.0, 180.0)],
)
def test_package_j6_fallback_pairs_yaw(node, monkeypatch, category, target_rz, dest_rz, pick_yaw, place_yaw):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")

    attempts, moves = [], {}
    alt_pick = (pick_yaw + 360.0) % 360.0 - 180.0
    alt_place = (place_yaw + 360.0) % 360.0 - 180.0
    original_step = node._step

    def approach_joints(pose, current, reference):
        attempts.append(pose[5])
        return [*reference[:5], 0.0 if pose[5] == alt_pick else 176.0]

    def record_step(handle, stage, index, total, command, *args):
        moves[stage] = args
        return original_step(handle, stage, index, total, command, *args)

    monkeypatch.setattr(node, "_approach_joint_target", approach_joints)
    monkeypatch.setattr(node, "_step", record_step)
    result = run_goal(node, GoalHandle(
        "pick_place", target=[220.0, -370.0, 40.0, target_rz],
        destination=[425.0, 100.0, 15.0, dest_rz], category=category,
    ))

    assert result.success, result.error_code
    assert attempts[:2] == [pick_yaw, alt_pick]
    assert moves["descend"][0][3] == alt_pick
    assert result.final_pose[3] == alt_place
    assert (alt_place - alt_pick) % 360.0 == (place_yaw - pick_yaw) % 360.0


def test_inbound_drink_transit_uses_joint_move(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    robot = node._robot
    start = [-65.52, 27.84, 52.03, 0.16, 100.13, 108.45]
    end = [0.69, 11.07, 97.55, -0.06, 71.38, -0.07]
    destination = [630.0, 9.8, 162.0, 0.0, 180.0, -90.0]
    events = Mock()

    def linear(pose, *_args):
        if pose == destination:
            events.verify.assert_called_once_with(destination)
        if pose[:3] == [233.1, -502.0, 162.0]:
            robot._joints = start.copy()

    def predict(pose, *, reference_joints):
        assert pose != destination
        return reference_joints if pose[0] == 630.0 else start.copy()

    monkeypatch.setattr(node, "_dry_run", False)
    monkeypatch.setattr(node, "_approach_joint_target", Mock(return_value=None))
    monkeypatch.setattr(robot, "predict_linear_joints", predict)
    monkeypatch.setattr(robot, "predict_linear_j6", lambda pose: (0.0, 0.0))
    monkeypatch.setattr(robot, "move_linear_6d", linear)
    events.solve.return_value = end
    monkeypatch.setattr(robot, "solve_continuous_ik", events.solve)
    monkeypatch.setattr(node, "_check_joint_path_fkin", events.check)
    monkeypatch.setattr(robot, "move_joint", events.move)
    monkeypatch.setattr(robot, "verify_cartesian_arrival", events.verify)
    monkeypatch.setattr(node, "_enable_standing_drink_live", True)

    result = run_goal(node, GoalHandle(
        "pick_place", target=[233.1, -502.0, -57.02, 174.3],
        destination=[638.0, 9.8, 120.0, -90.0], category="drink_lying",
    ))

    assert result.success, result.error_code
    solve = call.solve(
        destination, start,
        max_joint_deltas=(160.0, 120.0, 120.0, 160.0, 140.0, 300.0),
        max_j3_abs=134.0, j6_limits=(-175.0, 175.0), max_j2_abs=92.0,
        preserve_wrist_direction=True,
    )
    assert events.mock_calls == [
        solve, solve, call.check(start, end),
        call.move(end, 25.0, 25.0, simulated_pose=destination),
        call.verify(destination),
    ]


def test_transfer_precheck_uses_unwound_approach_joints(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    node._guard.poses["scan_inbound_pose_joint_deg"] = [-36.98, -7.47, 103.94, -19.49, 74.16, 145.73]
    node._guard.poses["scan_inbound_pose_cartesian"] = [229.17, -313.59, 162.24, 80.48, -158.80, -100.26]
    assert run_goal(node, GoalHandle("scan_inbound_pose")).success
    assert node._robot.get_current_joints()[5] == pytest.approx(145.73, abs=0.01)

    monkeypatch.setattr(node, "_dry_run", False)
    unwound = [-37.0, -7.0, 104.0, -19.0, 74.0, -117.98]
    solve = Mock(return_value=unwound)
    monkeypatch.setattr(node._robot, "solve_continuous_ik", solve)
    monkeypatch.setattr(node, "_check_joint_path_fkin", Mock())
    references = []

    def predict(pose, *, reference_joints=None):
        ref = node._robot.get_current_joints() if reference_joints is None else reference_joints
        references.append(ref[5])
        return ref[5], 163.0 if ref[5] > 140.0 else unwound[5]

    def predict_joints(pose, *, reference_joints):
        return [*reference_joints[:5], predict(pose, reference_joints=reference_joints)[1]]

    monkeypatch.setattr(node._robot, "predict_linear_j6", predict)
    monkeypatch.setattr(node._robot, "predict_linear_joints", predict_joints)
    result = run_goal(node, GoalHandle(
        "pick_place", target=[249.57, -466.57, -57.02, 0.0],
        destination=[638.0, 9.8, 120.0, 90.0], category="drink_lying",
    ))

    assert result.success, result.error_code
    assert solve.call_count == 4
    assert solve.call_args_list[0].args[1][5] == pytest.approx(145.73, abs=0.01)
    assert references and references == pytest.approx([-117.98] * len(references))


def test_standing_drink_tries_quarter_turn_if_initial_approach_has_no_solution(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    assert run_goal(node, GoalHandle("scan_inbound_pose")).success
    monkeypatch.setattr(node, "_dry_run", False)
    monkeypatch.setattr(node, "_enable_standing_drink_live", True)
    monkeypatch.setattr(node, "_check_joint_path_fkin", Mock())
    unwound = [-37.0, -7.0, 104.0, -19.0, 74.0, -117.98]

    def solve(pose, reference, **constraints):
        if constraints["max_joint_deltas"][3] == 160.0:
            return reference.copy()
        return unwound if pose[5] == -90.0 or pose[3:] == [90.0, 90.0, 90.0] else None

    solve_mock = Mock(side_effect=solve)
    monkeypatch.setattr(node._robot, "solve_continuous_ik", solve_mock)
    predict = node._robot.predict_linear_joints

    def predict_joints(pose, *, reference_joints):
        if reference_joints == unwound:
            return unwound.copy()
        return predict(pose, reference_joints=reference_joints)

    monkeypatch.setattr(node._robot, "predict_linear_joints", predict_joints)
    result = run_goal(node, GoalHandle(
        "pick_place", target=[237.13, -491.55, 51.31, 0.0],
        destination=[275.1, 0.1, 15.0, 0.0], category="drink_standing",
    ))

    assert result.success, result.error_code
    assert solve_mock.call_args_list[0].args[0][5] == 0.0
    approach_calls = [args for args in solve_mock.call_args_list if args.kwargs["max_joint_deltas"][3] == 120.0]
    assert approach_calls[-1].args[0][5] == -90.0


@pytest.mark.parametrize(("category", "target"), [
    ("pepero_almond", [258.85, -459.09, -89.22, -32.87]),
    ("postick", [238.45, -472.77, -51.93, -40.94]),
    ("drink_lying", [249.57, -466.57, -57.02, -50.8]),
    ("drink_standing", [249.57, -466.57, -57.02, -50.8]),
])
def test_nonstanding_pick_place_does_not_use_compliance(node, monkeypatch, category, target):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    assert run_goal(node, GoalHandle("scan_inbound_pose")).success
    soft_place = Mock()
    monkeypatch.setattr(node._robot, "soft_place_linear_4d", soft_place)
    result = run_goal(node, GoalHandle(
        "pick_place", target=target, destination=[275.1, 0.1, 15.0, 0.0], category=category,
    ))
    assert result.success, result.error_code
    soft_place.assert_not_called()


@pytest.mark.parametrize("outcome", ["contact", "transient", "canceled", "finished", "early_finished", "timeout"])
def test_soft_place_linear_4d_mock_api(monkeypatch, capsys, outcome):
    from store_robot_control.hardware import dsr_interface

    robot = DoosanRobotInterface(
        "dsr01", "m0609", "", "", [275.1, 0.1, 220.0, 0.0, 180.0, 0.0],
        [0.0] * 6, dry_run=True,
    )
    now = 0.0

    def advance(seconds):
        nonlocal now
        now += seconds

    monkeypatch.setattr(dsr_interface, "sleep", advance)
    monkeypatch.setattr(dsr_interface, "monotonic", lambda: now)
    api = Mock(DR_BASE=0, DR_MV_MOD_ABS=0)
    api.task_compliance_ctrl.return_value = 0
    api.release_compliance_ctrl.return_value = 0
    api.amovel.return_value = 0
    api.move_stop.return_value = 0
    if outcome == "contact":
        api.get_current_posx.side_effect = [
            ([275.1, 0.1, 220.0, 0.0, 180.0, 0.0], 0),
            ([275.1, 0.1, 173.0, 0.0, 180.0, 0.0], 0),
        ]
    else:
        del api.get_current_posx

    def check_motion():
        if (outcome == "finished" or (outcome == "transient" and now >= 0.65)
                or (outcome == "early_finished" and now >= 0.1)):
            return 0
        return 2

    api.check_motion.side_effect = check_motion
    robot._dry_run = False
    robot._api = api
    robot._posx = tuple
    forces = iter([5.0, 6.0, 7.0, 14.0, 6.0, 14.0, 14.0, 14.0]
                  if outcome == "contact" else [5.0, 6.0, 7.0, 14.0])
    sampled_after_settle = []

    def read_force(*, ref):
        assert api.amovel.called
        fz = 30.0
        if now >= 0.45:
            fz = next(forces, 6.0)
            sampled_after_settle.append((now, fz))
        return [0.0, 0.0, fz, 0.0, 0.0, 0.0]

    api.get_tool_force.side_effect = read_force

    def stop_check():
        if outcome == "canceled" and api.amovel.called:
            raise TaskFailure("CANCELED", True)

    pose = [275.1, 0.1, 165.0, 0.0]
    log = Mock()
    if outcome == "canceled":
        with pytest.raises(TaskFailure) as exc:
            robot.soft_place_linear_4d(pose, stop_check=stop_check)
        assert exc.value.code == "CANCELED"
        assert exc.value.stopped_for_safety
    elif outcome == "timeout":
        with pytest.raises(RuntimeError, match="15초"):
            robot.soft_place_linear_4d(pose, stop_check=stop_check)
    else:
        robot.soft_place_linear_4d(pose, stop_check=stop_check, log_fn=log if outcome == "contact" else None)

    motion_calls = [c for c in api.mock_calls if c[0] != "get_current_posx"]
    assert motion_calls[:2] == [
        call.task_compliance_ctrl(stx=[3000, 3000, 300.0, 200, 200, 200]),
        call.amovel((275.1, 0.1, 165.0, 0.0, 180.0, 0.0), vel=10.0, acc=10.0, ref=0, mod=0),
    ]
    if outcome in ("transient", "finished", "early_finished"):
        api.move_stop.assert_not_called()
        diagnostic = capsys.readouterr().out
        assert "stop_reason=motion_done" in diagnostic
        assert "last_fz=" in diagnostic
        assert "elapsed=" in diagnostic
        assert "motion_seen=" in diagnostic
        assert "z=None -> None dz=None" in diagnostic
        if outcome == "transient":
            assert "baseline_fz=6.0" in diagnostic
            assert "delta_fz=0.0" in diagnostic
        else:
            assert "baseline_fz=6.0" in diagnostic
            assert "motion_seen=False" in diagnostic
            assert now >= 1.6
    else:
        api.move_stop.assert_called_once_with(stop_mode=1)
        assert motion_calls[-2] == call.move_stop(stop_mode=1)
    api.release_compliance_ctrl.assert_called_once_with()
    assert motion_calls[-1] == call.release_compliance_ctrl()
    if outcome == "contact":
        times, values = zip(*sampled_after_settle)
        assert times[0] >= 0.45
        assert times == pytest.approx([times[0] + i * 0.02 for i in range(8)])
        assert values == (5.0, 6.0, 7.0, 14.0, 6.0, 14.0, 14.0, 14.0)
        assert now == pytest.approx(times[-1] + 0.1)
        log.assert_called_once()
        diagnostic = log.call_args.args[0]
        assert "stop_reason=force" in diagnostic
        assert "motion_seen=True z=220.0 -> 173.0 dz=-47.0" in diagnostic
        assert "baseline_fz=6.0 trigger_fz=14.0 delta_fz=8.0" in diagnostic
        assert f"elapsed={times[-1] - 0.1:.3f}s" in diagnostic


def test_soft_place_stop_uses_driver_service_without_api_wrapper(monkeypatch):
    from rclpy.task import Future

    robot = DoosanRobotInterface(
        "dsr01", "m0609", "", "", [275.1, 0.1, 220.0, 0.0, 180.0, 0.0],
        [0.0] * 6, dry_run=True,
    )
    monkeypatch.setitem(sys.modules, "dsr_msgs2.srv", SimpleNamespace(
        MoveStop=SimpleNamespace(Request=SimpleNamespace),
    ))
    spin = Mock()
    monkeypatch.setattr(rclpy, "spin_until_future_complete", spin)
    dsr_node = Mock()
    robot._api = SimpleNamespace(g_node=dsr_node, _srv_name_prefix="dsr_controller2/", DR_QSTOP=1)
    client = dsr_node.create_client.return_value
    client.wait_for_service.return_value = True
    future = Future()
    future.set_result(SimpleNamespace(success=True))
    client.call_async.return_value = future

    robot._soft_place_stop_command()()

    assert dsr_node.create_client.call_args.args[1] == "dsr_controller2/motion/move_stop"
    assert client.call_async.call_args.args[0].stop_mode == 1
    spin.assert_called_once_with(dsr_node, future, timeout_sec=1.0)


def test_postick_tier1_place_and_align_avoid_tier2_wall(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    monkeypatch.setattr(node, "_guard", SafetyGuard(find_config_dir() / "workspace_zones.yaml"))
    node._inbound_box = node._guard.zones.get("inbound_box")

    # 1) 입고상자 두산 작업대 근처 포스틱 코너 회피 후 tier_1_1(459.3, -202.5) 배치 시에도
    #    그리퍼 TCP가 2단 선반 앞벽(X>=490mm)으로 밀리지 않고 로봇 쪽(X<490mm, Z=95mm)에 놓여야 한다.
    res_place = run_goal(node, GoalHandle(
        "pick_place",
        target=[230.9, -486.35, -50.0, 0.0],
        destination=[459.3, -202.5, 15.0, -90.0],
        category="postick",
    ))
    assert res_place.success
    assert res_place.final_pose[0] < 490.0
    assert -285.0 < res_place.final_pose[1] < 65.0

    # 2) tier_1_0 및 tier_1_1에서 align_postick 수행 시에도 항상 2단·3단·입고상자 테두리를 피한 로봇 쪽 코너를 선택한다.
    orig_linear = node._move_linear
    visited = []
    monkeypatch.setattr(node, "_move_linear", lambda p, *a, **kw: (visited.append(list(p)), orig_linear(p, *a, **kw))[1])
    for slot_xy, obs_xy in (
        ((445.5, -6.2), (435.0, -18.0)),
        ((459.3, -202.5), (450.0, -190.0)),
    ):
        visited.clear()
        res_align = run_goal(node, GoalHandle(
            "align_postick",
            target=[obs_xy[0], obs_xy[1], 45.0, 75.0],
            destination=[slot_xy[0], slot_xy[1], 15.0, -90.0],
            category="postick",
        ))
        assert res_align.success
        assert visited
        for pose in visited:
            assert pose[0] < 490.0
            assert -285.0 < pose[1] < 65.0


def test_live_pepero_deep_grasp_soft_flip_place_and_standing_tip(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    monkeypatch.setattr(node, "_guard", SafetyGuard(find_config_dir() / "workspace_zones.yaml"))
    node._flip_zone = node._guard.zones.get("flip_zone")
    node._inbound_box = node._guard.zones.get("inbound_box")
    monkeypatch.setattr(node, "_dry_run", False)
    monkeypatch.setattr(node, "_check_grip", False)
    monkeypatch.setattr(node._gripper, "verify_ready", lambda: None, raising=False)
    monkeypatch.setattr(node._robot, "solve_continuous_ik", lambda p, ref, **kw: list(ref))
    monkeypatch.setattr(node._robot, "predict_linear_joints", lambda p, reference_joints: list(reference_joints))
    monkeypatch.setattr(node._robot, "predict_linear_j6", lambda p, **kw: (0.0, 0.0))
    monkeypatch.setattr(node, "_check_joint_path_fkin", lambda *a, **kw: None)

    stages = {}
    orig_step = node._step

    def record_step(handle, stage, idx, total, cmd, *args):
        out = orig_step(handle, stage, idx, total, cmd, *args)
        stages[stage] = list(node._robot.get_current_pose_6d())
        return out

    monkeypatch.setattr(node, "_step", record_step)

    # 1) 입고상자 빼빼로 -> Flip Zone 배치: TCP Z=-131.5mm 깊숙한 파지 & Flip Zone Z=+2.0mm 순응 안착
    res_in = run_goal(node, GoalHandle(
        "pick_place",
        target=[250.0, -470.0, -90.0, 0.0],
        destination=[275.1, 0.1, 15.0, 0.0],
        category="pepero_almond",
    ))
    assert res_in.success, res_in.error_code
    assert stages["descend"][2] == pytest.approx(-131.5)
    assert stages["place"][2] == pytest.approx(2.0)

    # 2) Flip Zone 직립 빼빼로(Z=160mm) -> 상단 옆면(Z=105mm) 수평 밀기로 눕히기
    stages.clear()
    res_tip = run_goal(node, GoalHandle(
        "nudge_from_wall",
        target=[265.0, -45.0, 160.0, 90.0],
        destination=[275.1, 0.1, 160.0, 0.0],
        category="pepero_almond",
    ))
    assert res_tip.success, res_tip.error_code
    assert "tip_flat" in stages
    assert stages["descend"][2] == pytest.approx(105.0)
    assert stages["tip_flat"][2] == pytest.approx(105.0)

    # 3) 입고상자 벽 밀착 토마토주스(직육면체, Z=-57.05mm): 구르지 않게 정중앙(tx,ty) 평행 슬라이드(5.5N)
    #    및 빼빼로(종이상자): 세 상품 중 가장 약하게(3.0N, 강성 150, -1.5mm) 끌어오기 검증
    soft_calls = []

    def fake_soft_place(pose_4d, vel=10.0, acc=10.0, **kw):
        soft_calls.append((list(pose_4d), kw))
        node._robot.set_simulated_reference_pose([pose_4d[0], pose_4d[1], pose_4d[2] + 1.5, 0.0, 180.0, pose_4d[3]])

    monkeypatch.setattr(node._robot, "soft_place_linear_4d", fake_soft_place)
    res_nudge_drink = run_goal(node, GoalHandle(
        "nudge_from_wall",
        target=[267.19, -590.88, -57.05, -92.6],
        destination=[249.15, -538.92, -57.05, -92.6],
        category="drink_lying",
    ))
    assert res_nudge_drink.success, res_nudge_drink.error_code
    assert len(soft_calls) == 1
    assert soft_calls[0][0][:2] == pytest.approx([267.19, -590.88])  # 모서리 굴림 없이 윗면 정중앙 슬라이드
    assert soft_calls[0][0][2] == pytest.approx(-87.05)  # 30mm 순응 하강 목표
    assert soft_calls[0][1]["force_threshold_n"] == pytest.approx(5.5)

    soft_calls.clear()
    res_nudge_pepero = run_goal(node, GoalHandle(
        "nudge_from_wall",
        target=[240.0, -585.0, -92.0, 0.0],
        destination=[235.0, -530.0, -92.0, 0.0],
        category="pepero_almond",
    ))
    assert res_nudge_pepero.success, res_nudge_pepero.error_code
    assert len(soft_calls) == 1
    assert soft_calls[0][0][2] == pytest.approx(-110.0)  # -18.0mm 순응 하강 여유(3.5N 힘 센서 정지)
    assert soft_calls[0][1]["force_threshold_n"] == pytest.approx(3.5)
    assert soft_calls[0][1]["stiffness_z"] == pytest.approx(230.0)


def test_live_lift_slip_aborts_before_transit(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    monkeypatch.setattr(node, "_guard", SafetyGuard(find_config_dir() / "workspace_zones.yaml"))
    node._flip_zone = node._guard.zones.get("flip_zone")
    node._inbound_box = node._guard.zones.get("inbound_box")
    monkeypatch.setattr(node, "_dry_run", False)
    monkeypatch.setattr(node, "_check_grip", True)
    monkeypatch.setattr(node._gripper, "verify_ready", lambda: None, raising=False)
    monkeypatch.setattr(node._robot, "solve_continuous_ik", lambda p, ref, **kw: list(ref))
    monkeypatch.setattr(node._robot, "predict_linear_joints", lambda p, reference_joints: list(reference_joints))
    monkeypatch.setattr(node._robot, "predict_linear_j6", lambda p, **kw: (0.0, 0.0))
    monkeypatch.setattr(node, "_check_joint_path_fkin", lambda *a, **kw: None)

    executed_stages = []
    orig_step = node._step

    def track_step(handle, stage, idx, total, cmd, *args):
        executed_stages.append(stage)
        return orig_step(handle, stage, idx, total, cmd, *args)

    monkeypatch.setattr(node, "_step", track_step)
    # open_gripper(108.0mm) -> grasp 직후(96.7mm, 모서리 걸림) -> lift 직후(50.0mm, 빠져 닫힘) 재현
    widths = iter([108.0, 96.7, 50.0])
    monkeypatch.setattr(node._gripper, "get_width_mm", lambda: next(widths, 50.0), raising=False)
    monkeypatch.setattr(node._gripper, "is_grip_detected", lambda: True)

    res = run_goal(node, GoalHandle(
        "pick_place",
        target=[277.0, -475.0, -40.0, 86.0],
        destination=[275.1, 0.1, 15.0, 0.0],
        category="product_back",
    ))
    assert not res.success
    assert res.error_code == "GRASP_FAIL"
    assert "lift" in executed_stages
    assert "grasp_fail_release" in executed_stages
    assert "transit" not in executed_stages
    assert "place" not in executed_stages


def test_flip_zone_4corner_avoidance_and_soft_slide_j6_spin(node, monkeypatch):
    from math import hypot
    from store_robot_control.core.grasp_planner import GraspPlanner
    from store_robot_control.nodes.mock_robot import find_config_dir

    real_cfg = find_config_dir()
    monkeypatch.setattr(node, "_guard", SafetyGuard(real_cfg / "workspace_zones.yaml"))
    monkeypatch.setattr(node, "_grasp", GraspPlanner(real_cfg / "products_catalog.yaml"))
    node._flip_zone = node._guard.zones.get("flip_zone")
    node._inbound_box = node._guard.zones.get("inbound_box")
    monkeypatch.setattr(node, "_dry_run", False)
    monkeypatch.setattr(node, "_check_grip", False)
    monkeypatch.setattr(node._gripper, "verify_ready", lambda: None, raising=False)
    monkeypatch.setattr(node._robot, "solve_continuous_ik", lambda p, ref, **kw: [*ref[:5], float(p[5])])
    monkeypatch.setattr(node._robot, "predict_linear_joints", lambda p, reference_joints: list(reference_joints))
    monkeypatch.setattr(node._robot, "predict_linear_j6", lambda p, **kw: (0.0, 0.0))
    monkeypatch.setattr(node, "_check_joint_path_fkin", lambda *a, **kw: None)

    descend_poses = []
    orig_step = node._step

    def capture_step(handle, stage, idx, total, cmd, *args):
        out = orig_step(handle, stage, idx, total, cmd, *args)
        if stage == "descend":
            descend_poses.append(list(node._robot.get_current_pose_6d()))
        return out

    monkeypatch.setattr(node, "_step", capture_step)

    # 1) 3단계 실기 실패 재현: [301.39, 94.28, 59.06, 87.1] + PC=[410.3, 162.9]에서
    #    180° 반대 코너([192.5, 25.7], r=194mm 내측 사각지대)가 아닌 도달 가능한 안전 코너(r>=225mm)를 선택해야 한다.
    gh_pick = GoalHandle(
        "pick_place",
        target=[301.39, 94.28, 59.06, 87.1],
        destination=[459.3, -202.5, 15.0, -90.0],
        category="postick_front",
    )
    gh_pick.request.grasp_point_base = [410.3, 162.9, 29.2, 8.0]
    res_pick = run_goal(node, gh_pick)
    assert res_pick.success, res_pick.error_code
    assert len(descend_poses) == 1
    dx_p, dy_p = descend_poses[0][0], descend_poses[0][1]
    assert hypot(dx_p, dy_p) >= 225.0
    assert not (dx_p >= 340.0 and dy_p >= 90.0)
    # 회피로 다른 코너를 선택했으므로 원래 코너의 들뜬 높이를 쓰지 않는다.
    assert descend_poses[0][2] == pytest.approx(1.0)


@pytest.fixture
def simulated_live_transfer(node, monkeypatch):
    from store_robot_control.core.grasp_planner import GraspPlanner
    from store_robot_control.nodes.mock_robot import find_config_dir

    config = find_config_dir()
    node._guard = SafetyGuard(config / "workspace_zones.yaml")
    node._grasp = GraspPlanner(config / "products_catalog.yaml")
    node._flip_zone = node._guard.zones["flip_zone"]
    node._inbound_box = node._guard.zones["inbound_box"]
    node._dry_run = False
    node._check_grip = False
    assert node._robot._dry_run
    monkeypatch.setattr(node._robot, "solve_continuous_ik", lambda pose, ref, **kwargs: list(ref))
    monkeypatch.setattr(node._robot, "predict_linear_joints", lambda pose, reference_joints: list(reference_joints))
    monkeypatch.setattr(node._robot, "predict_linear_j6", lambda pose, **kwargs: (0.0, 0.0))
    monkeypatch.setattr(node, "_check_joint_path_fkin", Mock())
    stages = {}
    step = node._step

    def record(handle, stage, index, total, command, *args):
        result = step(handle, stage, index, total, command, *args)
        stages[stage] = node._robot.get_current_pose_4d()
        return result

    monkeypatch.setattr(node, "_step", record)
    return node, stages


@pytest.mark.parametrize(("ox", "oy", "yaw"), [(45, -55, -45), (-45, 55, 135), (-45, -55, 45), (45, 55, -135)])
def test_pick_place_keeps_measured_postick_corner_and_yaw(simulated_live_transfer, ox, oy, yaw):
    node, stages = simulated_live_transfer
    goal = GoalHandle(
        "pick_place", target=[190, -455, -55, 0], destination=[320, -100, 15, 0],
        category="postick",
    )
    goal.request.grasp_point_base = [190 + ox, -455 + oy, -66.0, 2.0]
    result = run_goal(node, goal)
    assert result.success, result.error_code
    assert stages["descend"] == pytest.approx([190 + ox, -455 + oy, -89, yaw])
    assert stages["place"][:2] == pytest.approx([320 + ox, -100 + oy])
    assert stages["place"][3] == pytest.approx(yaw)


def test_flatten_drink_soft_drop_and_live_repick_heights(simulated_live_transfer, monkeypatch):
    node, stages = simulated_live_transfer
    soft_place = Mock(wraps=node._robot.soft_place_linear_4d)
    monkeypatch.setattr(node._robot, "soft_place_linear_4d", soft_place)
    flip = [275.1, 0.1, 15.0, 0.0]
    result = run_goal(node, GoalHandle(
        "pick_place", target=[240, -470, -28, 0], destination=flip, category="drink_lying",
    ))
    assert result.success, result.error_code
    assert soft_place.call_args.args[0] == pytest.approx([275.1, 0.1, 5.0, 0.0])
    assert stages["release"] == pytest.approx([275.1, 0.1, 5.0, 0.0])

    result = run_goal(node, GoalHandle(
        "pick_place", target=[275.1, 0.1, 59.0, 0.0],
        destination=[655.0, 9.8, 115.0, 90.0], category="drink_lying",
    ))
    assert result.success, result.error_code
    assert stages["descend"][2] == pytest.approx(4.0)
    assert stages["place"] == pytest.approx([630.0, 9.8, 112.0, 90.0])
    assert soft_place.call_count == 2

    # 입고상자 -> 2단 직행 토마토주스도 외곽 특이점 회피를 위해 r<=632mm & Z=112mm 소프트 랜딩으로 안전 안착한다.
    result = run_goal(node, GoalHandle(
        "pick_place", target=[220.0, -560.0, -35.0, 0.0],
        destination=[655.0, 9.8, 115.0, 90.0], category="drink_lying",
    ))
    assert result.success, result.error_code
    assert stages["place"] == pytest.approx([630.0, 9.8, 112.0, 90.0])
    assert soft_place.call_count == 3

    # 2단 앞쪽 슬롯(tier_2_1: Y=-126.8)도 반경 632mm(X≈619.1mm) + 소프트 랜딩으로 특이점/선반 충돌을 방지한다.
    result_t2_1 = run_goal(node, GoalHandle(
        "pick_place", target=[163.57, -468.92, -63.0, -2.33],
        destination=[645.0, -126.8, 115.0, 90.0], category="drink_lying",
    ))
    assert result_t2_1.success, result_t2_1.error_code
    assert stages["place"][0] == pytest.approx(619.15, abs=0.2)
    assert stages["place"][2] == pytest.approx(112.0)
    assert soft_place.call_count == 4


def test_wall_nudge_warns_when_soft_landing_stops_high(simulated_live_transfer, monkeypatch):
    node, _ = simulated_live_transfer
    logger = Mock()
    monkeypatch.setattr(node, "get_logger", lambda: logger)
    monkeypatch.setattr(node._robot, "soft_place_linear_4d", Mock())
    result = run_goal(node, GoalHandle(
        "nudge_from_wall", target=[250, -590, -57, 0],
        destination=[250, -535, -57, 0], category="drink_lying",
    ))
    assert result.success, result.error_code
    diagnostic = logger.warning.call_args.args[0]
    assert "pre_z=-27.0 cur_z=-27.0 drag_z=-55.0" in diagnostic


@pytest.mark.parametrize(("measured_y", "expected_z"), [(55.0, 1.0), (-55.0, 1.0)])
def test_align_postick_keeps_z_only_for_matching_corner(simulated_live_transfer, measured_y, expected_z):
    node, stages = simulated_live_transfer
    action = GoalHandle(
        "align_postick", target=[435, -45, 42, 0], destination=[465, -45, 15, 0], category="postick",
    )
    action.request.grasp_point_base = [390, -45 + measured_y, 29.0, 2.0]
    result = run_goal(node, action)
    assert result.success, result.error_code
    assert stages["descend"] == pytest.approx([390, 10, expected_z, 135])


@pytest.mark.parametrize(("ox", "oy", "expected_x", "expected_edge"), [
    (80.0, -115.0, 72.0, 106.0),
    (-80.0, -115.0, 60.0, 102.0),
    (-80.0, 115.0, 60.0, 102.0),
    (80.0, 115.0, 60.0, 102.0),
])
def test_postick_reorient_uses_only_canonical_measurement(node, monkeypatch, ox, oy, expected_x, expected_edge):
    from store_robot_control.nodes import executor_node

    plan = Mock(wraps=executor_node.plan_back_tilt_vertical_flip)
    monkeypatch.setattr(executor_node, "plan_back_tilt_vertical_flip", plan)
    grip = Mock(wraps=node._gripper.move_mm)
    monkeypatch.setattr(node._gripper, "move_mm", grip)
    action = GoalHandle("reorient", category="postick")
    action.request.grasp_point_base = [TARGET[0] + ox, TARGET[1] + oy, 22.0, 2.0]
    result = run_goal(node, action)
    assert result.success, result.error_code
    assert plan.call_args.kwargs["corner_x_offset_mm"] == expected_x
    assert plan.call_args.kwargs["edge_offset_mm"] == expected_edge
    grip.assert_called_once_with(0.0, 18.0)


def test_soft_place_raises_when_motion_never_started_far_from_target(monkeypatch):
    from store_robot_control.hardware.dsr_interface import DoosanRobotInterface

    iface = DoosanRobotInterface(
        robot_id="dsr01", robot_model="m0609", tool_name="Tool_Weight", tcp_name="GripperDA_v1",
        home_cartesian=[367.0, 0.0, 182.0, 0.0, 180.0, 0.0],
        home_joint_deg=[0.0, 0.0, 90.0, 0.0, 90.0, 0.0],
        dry_run=True,
    )
    iface._dry_run = False
    api = Mock()
    api.DR_BASE = 0
    api.DR_MV_MOD_ABS = 0
    api.DR_SSTOP = 1
    api.task_compliance_ctrl.return_value = 0
    api.release_compliance_ctrl.return_value = 0
    api.amovel.return_value = 0
    api.check_motion.return_value = 0
    api.get_tool_force.return_value = [0.0, 0.0, 2.0, 0.0, 0.0, 0.0]
    api.get_current_posx.return_value = ([275.0, 0.0, 160.0, 0.0, 180.0, 0.0], 0)
    iface._api = api
    iface._posx = lambda p: p
    t_now = [0.0]

    def fake_mono():
        t_now[0] += 0.4
        return t_now[0]

    monkeypatch.setattr("store_robot_control.hardware.dsr_interface.monotonic", fake_mono)
    monkeypatch.setattr("store_robot_control.hardware.dsr_interface.sleep", lambda _s: None)
    with pytest.raises(RuntimeError, match="목표 높이"):
        iface.soft_place_linear_4d([275.0, 0.0, 30.0, 0.0], vel=20.0, acc=20.0)


def test_wall_nudge_skips_diagonal_drag_when_soft_landing_stays_high(simulated_live_transfer, monkeypatch):
    node, stages = simulated_live_transfer
    monkeypatch.setattr(node._robot, "soft_place_linear_4d", Mock())
    move_calls = []
    orig_move = node._move_linear

    def spy_move(pose, *args, **kwargs):
        move_calls.append(list(pose))
        return orig_move(pose, *args, **kwargs)

    monkeypatch.setattr(node, "_move_linear", spy_move)
    result = run_goal(node, GoalHandle(
        "nudge_from_wall", target=[250, -590, -57, 0],
        destination=[250, -535, -57, 0], category="drink_lying",
    ))
    assert result.success, result.error_code
    # pre_touch(-27mm)와 retreat(140mm)만 실행하고, 허공 대각선 drag_end(-55mm, y=-535)는 생략해야 한다.
    assert not any(abs(p[1] - (-535.0)) < 1.0 and p[2] < 0.0 for p in move_calls)


def test_flip_zone_postick_to_tier1_1_avoids_tier2_and_uses_low_transit(simulated_live_transfer):
    node, stages = simulated_live_transfer
    assert run_goal(node, GoalHandle("scan_flip_pose")).success
    goal = GoalHandle(
        "pick_place",
        target=[238.71, 3.01, 47.95, 4.96],
        destination=[459.3, -202.5, 15.0, -90.0],
        category="postick",
    )
    goal.request.grasp_point_base = [329.7, -81.0, 23.5, 8.0]
    result = run_goal(node, goal)
    assert result.success, result.error_code
    # 0.9mm 차이(-285.9)로 거절되어 X>=490 2단 앞벽으로 빠지지 않고 로봇 쪽 열린 X<490을 선택해야 한다.
    assert stages["place"][0] < 490.0
    assert -298.0 < stages["place"][1] < 65.0
    # Flip Zone -> 1단 포스틱 이송은 기존 1단 포스틱 위를 +50mm 여유로 넘도록 255mm를 사용하고 70mm에서 안착한다.
    assert stages["transit"][2] == pytest.approx(255.0)
    assert stages["place"][2] == pytest.approx(70.0)


def test_inbound_postick_deep_bite_low_flip_drop_and_wide_flip_recenter(simulated_live_transfer):
    node, stages = simulated_live_transfer

    # 1) 입고상자 포스틱: 실측 코너(-33mm)에서 -16mm 물려 -49mm로 깊게 잡고 Flip Zone 75mm에서 자연스럽게 내려놓는다.
    g_in = GoalHandle(
        "pick_place",
        target=[182.4, -452.4, -10.8, 1.92],
        destination=[250.1, -14.9, 15.0, 0.0],
        category="postick",
    )
    g_in.request.grasp_point_base = [113.6, -550.4, -33.0, 8.0]
    res_in = run_goal(node, g_in)
    assert res_in.success, res_in.error_code
    assert stages["descend"][2] == pytest.approx(-56.0)
    assert stages["place"][2] == pytest.approx(75.0)

    # 2) Flip Zone -Y 외곽(Y=-113.3mm) 재정렬도 same_plane_flip_postick(저고도 45mm, 안착 20mm, 복귀 160mm)로 처리한다.
    stages.clear()
    g_re = GoalHandle(
        "pick_place",
        target=[219.8, -113.3, 51.6, 87.43],
        destination=[250.1, -14.9, 15.0, 0.0],
        category="postick",
    )
    assert run_goal(node, g_re).success
    assert stages["transit"][2] == pytest.approx(45.0)
    assert stages["place"][2] == pytest.approx(20.0)
    assert stages["retreat"][2] == pytest.approx(160.0)


def test_tilted_6d_pepero_normal_approach_and_vertical_fallback(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._enable_tilted_grasp = True
    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    poses_6d = []
    poses_4d = []
    orig_6d = node._robot.move_linear_6d
    orig_4d = node._robot.move_linear_4d
    monkeypatch.setattr(node._robot, "move_linear_6d", lambda p, *a, **k: (poses_6d.append(list(p)), orig_6d(p, *a, **k))[1])
    monkeypatch.setattr(node._robot, "move_linear_4d", lambda p, *a, **k: (poses_4d.append(list(p)), orig_4d(p, *a, **k))[1])

    node._pending_approach_vec = (0.0, -0.766, -0.643)
    res_ok = run_goal(node, GoalHandle(
        "move_to_buffer",
        target=[280.0, -520.0, -10.0, 0.0],
        destination=[275.1, 0.1, -15.0, 0.0],
        category="pepero_almond_front",
    ))
    assert res_ok.success, res_ok.error_code
    assert len(poses_6d) >= 2
    assert poses_6d[0][0] == pytest.approx(280.0 - 4.0, abs=0.2)
    assert poses_6d[0][1] == pytest.approx(-520.0 - 0.766 * 47.0, abs=0.2)
    assert poses_6d[0][2] == pytest.approx(-10.0 - 0.643 * 47.0, abs=0.2)

    poses_6d.clear()
    poses_4d.clear()
    node._pending_approach_vec = (0.0, 0.866, -0.5)
    res_fb = run_goal(node, GoalHandle(
        "move_to_buffer",
        target=[280.0, -630.0, -10.0, 0.0],
        destination=[275.1, 0.1, -15.0, 0.0],
        category="pepero_almond_front",
    ))
    assert res_fb.success, res_fb.error_code
    assert all(abs(p[4] - 180.0) < 1e-3 for p in poses_6d)
    assert any(abs(p[1] + 630.0) < 0.2 and abs(p[2] + 52.0) < 0.2 for p in poses_4d)


def test_postick_3d_inbound_keeps_wing_height_without_35mm_plunge(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._enable_tilted_grasp = True
    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    poses_4d = []
    orig_4d = node._robot.move_linear_4d
    monkeypatch.setattr(node._robot, "move_linear_4d", lambda p, *a, **k: (poses_4d.append(list(p)), orig_4d(p, *a, **k))[1])

    node._pending_approach_vec = (0.0, 0.0, -1.0)
    res = run_goal(node, GoalHandle(
        "move_to_buffer",
        target=[230.0, -400.0, -95.0, 45.0],
        destination=[275.1, 0.1, 15.0, 0.0],
        category="postick_front",
    ))
    assert res.success, res.error_code
    assert min(p[2] for p in poses_4d) == pytest.approx(-103.0)


def test_inbound_stacked_drink_near_zero_z_uses_lying_grasp_not_standing_55mm_clamp(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    assert run_goal(node, GoalHandle("scan_inbound_pose")).success
    poses = {}
    grip = Mock(wraps=node._gripper.move_mm)
    release = Mock(wraps=node._gripper.open_mm)
    monkeypatch.setattr(node._gripper, "move_mm", grip)
    monkeypatch.setattr(node._gripper, "open_mm", release)
    original_step = node._step

    def record_step(handle, stage, index, total, command, *args):
        result = original_step(handle, stage, index, total, command, *args)
        poses[stage] = node._robot.get_current_pose_6d()
        return result

    monkeypatch.setattr(node, "_step", record_step)
    res = run_goal(node, GoalHandle(
        "pick_place",
        target=[161.20, -426.54, -0.52, 21.56],
        destination=[275.1, 0.1, 15.0, 0.0],
        category="drink_standing",
    ))
    assert res.success, res.error_code
    assert poses["descend"][2] == pytest.approx(-52.52, abs=0.05)
    assert "lay_down" not in poses
    assert grip.call_args_list == [call(47.0, 23.0)]
    assert release.call_args_list == [call(95.0, 23.0), call(95.0, 23.0)]


def test_zone_motion_profile_display_z_bias_couples_pick_and_place_without_affecting_other_zones(node, monkeypatch):
    from store_robot_control.core.motion_profiles import ZoneProfileRegistry
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    default_reg = ZoneProfileRegistry()
    biased_reg = ZoneProfileRegistry({
        "display_tier_2": {"products": {"drink": {"z_bias_mm": -5.0}}},
    })
    grasp = node._grasp.plan_grasp("drink_lying")

    def plan_pair(reg, goal_dict, *, dry_run: bool, live_flip: bool = False):
        monkeypatch.setattr(node, "_dry_run", dry_run)
        monkeypatch.setattr(node, "_motion_profiles", reg)
        raw_t = node._checked_pose(goal_dict["target_pose"])
        p_plan = node._resolve_pick_plan(
            goal_dict, grasp, raw_t, raw_t[2],
            is_live_flip_scan=live_flip, from_3d_scan=False, from_tilted_scan=False,
            has_measured_gp=False, measured_gp=None, rg2_retract=0.0,
        )
        d_plan = node._resolve_place_plan(goal_dict, grasp, p_plan, is_live_flip_scan=live_flip)
        return p_plan.pose_4d[2], d_plan.pose_4d[2]

    # 1) 진열대(2단) 토마토주스 z_bias_mm=-5.0 시: 진열대 Place와 진열대 Pick 모두 -5.0mm 연동 (실기 & 드라이런)
    in_to_t2 = {
        "action_type": "pick_place",
        "target_pose": [249.57, -466.57, -57.02, 0.0],
        "dest_pose": [655.0, 9.8, 120.0, 90.0],
    }
    in_pick_base, t2_place_base = plan_pair(default_reg, in_to_t2, dry_run=False)
    in_pick_bias, t2_place_bias = plan_pair(biased_reg, in_to_t2, dry_run=False)
    assert t2_place_bias - t2_place_base == pytest.approx(-5.0)
    assert in_pick_bias - in_pick_base == pytest.approx(0.0)  # 입고상자 Pick 무영향

    t2_to_bag = {
        "action_type": "pick_place",
        "target_pose": [655.0, 9.8, 151.0, 90.0],
        "dest_pose": [-69.8, -477.4, -40.0, 0.0],
    }
    t2_pick_base, bag_drop_base = plan_pair(default_reg, t2_to_bag, dry_run=False)
    t2_pick_bias, bag_drop_bias = plan_pair(biased_reg, t2_to_bag, dry_run=False)
    assert t2_pick_bias - t2_pick_base == pytest.approx(-5.0)  # 진열대 Pick 함께 -5mm
    assert bag_drop_bias - bag_drop_base == pytest.approx(0.0)  # 결제 쇼핑백 Drop 무영향

    # 2) 플립존(작업대) 집기·놓기는 전혀 변경되지 않음
    in_to_flip = {
        "action_type": "pick_place",
        "target_pose": [249.57, -466.57, -57.02, 0.0],
        "dest_pose": [275.1, 0.1, 15.0, 0.0],
    }
    _, flip_place_base = plan_pair(default_reg, in_to_flip, dry_run=False)
    _, flip_place_bias = plan_pair(biased_reg, in_to_flip, dry_run=False)
    assert flip_place_bias - flip_place_base == pytest.approx(0.0)

    flip_to_t1 = {
        "action_type": "pick_place",
        "target_pose": [275.1, 0.1, 62.0, 0.0],
        "dest_pose": [450.0, 0.0, 15.0, 90.0],
    }
    flip_pick_base, _ = plan_pair(default_reg, flip_to_t1, dry_run=False, live_flip=True)
    flip_pick_bias, _ = plan_pair(biased_reg, flip_to_t1, dry_run=False, live_flip=True)
    assert flip_pick_bias - flip_pick_base == pytest.approx(0.0)


def test_non_contact_approach_and_scan_speeds_stay_separate_from_contact_moves(node, monkeypatch):
    recorded_linear = []
    recorded_joint = []
    orig_lin = node._robot.move_linear_6d
    orig_jnt = node._robot.move_joint

    def spy_lin(pose, vel, acc):
        recorded_linear.append((list(pose[:3]), vel, acc))
        return orig_lin(pose, vel, acc)

    def spy_jnt(joints, vel, acc, *, simulated_pose=None):
        recorded_joint.append((list(joints), vel, acc))
        return orig_jnt(joints, vel, acc, simulated_pose=simulated_pose)

    monkeypatch.setattr(node._robot, "move_linear_6d", spy_lin)
    monkeypatch.setattr(node._robot, "move_joint", spy_jnt)

    # 1) home & scan_pose는 60.0으로 하향, 빈 그리퍼 approach 이동은 고속 85.0 유지
    assert run_goal(node, GoalHandle("home")).success
    assert recorded_joint[-1][1:] == pytest.approx((60.0, 60.0))
    assert run_goal(node, GoalHandle("scan_pose")).success
    assert recorded_joint[-1][1:] == pytest.approx((60.0, 60.0))
    assert node._home_speeds() == pytest.approx((60.0, 60.0))
    assert node._scan_speeds() == pytest.approx((60.0, 60.0))
    assert node._scan_closeup_speeds() == pytest.approx((60.0, 60.0))

    recorded_linear.clear()
    recorded_joint.clear()
    assert run_goal(
        node,
        GoalHandle("pick_place", target=[350.0, 20.0, 40.0, 0.0], destination=[420.0, -200.0, 40.0, 0.0]),
    ).success
    # approach 단계의 빈 그리퍼 이동은 85.0, 접촉 구간(descend/lift/place)은 기본 60.0 유지
    assert any(vel == pytest.approx(85.0) for _, vel, _ in recorded_linear)
    assert recorded_linear[-2][1] == pytest.approx(60.0)  # place
    assert recorded_linear[-1][1] == pytest.approx(60.0)  # retreat

    # 2) 사용자가 velocity를 낮추면(예: 20.0) 비접촉/스캔/home 속도도 함께 상한 제한됨
    node._velocity = 20.0
    assert node._free_move_speeds() == pytest.approx((20.0, 85.0))
    assert node._scan_speeds() == pytest.approx((20.0, 60.0))
    assert node._home_speeds() == pytest.approx((20.0, 60.0))


def test_scan_global_pose_moves_home_and_runs_15_view_multiview(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import MockRobot, find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    node._robot._joints = [45.0, 10.0, 70.0, 0.0, 80.0, 0.0]
    scan_calls = []
    joint_speeds = []
    orig_jnt = node._robot.move_joint

    monkeypatch.setattr(node, "_call_scan_workspace", lambda zone: scan_calls.append(zone) or True)
    monkeypatch.setattr(
        node._robot,
        "move_joint",
        lambda joints, vel, acc, *, simulated_pose=None: (
            joint_speeds.append((list(joints), vel, acc)),
            orig_jnt(joints, vel, acc, simulated_pose=simulated_pose),
        )[1],
    )

    res = run_goal(node, GoalHandle("scan_global_pose"))
    assert res.success, res.error_code
    assert scan_calls[0] == "multiview_begin:global"
    assert scan_calls.count("multiview_add") == 15
    assert scan_calls[-1] == "multiview_finalize:global"
    # 시작 전 home 경유 1회 + 15-View 모두 scan_velocity(60.0)로 실행
    assert len(joint_speeds) == 16
    assert all(vel == pytest.approx(60.0) and acc == pytest.approx(60.0) for _, vel, acc in joint_speeds)

    mock = MockRobot()
    try:
        assert run_goal(mock, GoalHandle("scan_global_pose")).success
    finally:
        mock.destroy_node()


def test_postick_tier1_upright_avoids_j6_limit_corner(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    node._inbound_box = node._guard.zones.get("inbound_box")
    monkeypatch.setattr(node, "_dry_run", False)
    grasp = node._grasp.plan_grasp("postick", 0.0, 0.0)
    goal = {
        "action_type": "pick_place",
        "target_pose": [191.29, -496.12, -59.5, -90.28],
        "dest_pose": [459.3, -202.5, 15.0, -90.0],
    }
    pick_plan = node._resolve_pick_plan(
        goal, grasp, list(goal["target_pose"]), -59.5,
        is_live_flip_scan=False, from_3d_scan=False, from_tilted_scan=True,
        has_measured_gp=True, measured_gp=[87.2, -412.0, -92.6, 2.0], rg2_retract=8.7,
    )
    place_plan = node._resolve_place_plan(goal, grasp, pick_plan, is_live_flip_scan=False)

    # J6 ±175° 확장 후 est_j6≈+170.9°도 한계 이내로 허용되며, j6_max=170°일 때는 _adjust_postick_rz_for_j6가 안쪽으로 보정
    assert pick_plan.chosen_postick_corner == pytest.approx((-83.6, 104.5, 135.0), abs=0.5)
    assert node._is_vertical_j6_safe(*pick_plan.pose_4d[:2], pick_plan.pose_4d[3], margin_deg=2.0)
    assert node._is_vertical_j6_safe(*place_plan.pose_4d[:2], place_plan.pose_4d[3])

    node._guard.j6_min_deg, node._guard.j6_max_deg = -170.0, 170.0
    pick_strict = node._resolve_pick_plan(
        goal, grasp, list(goal["target_pose"]), -59.5,
        is_live_flip_scan=False, from_3d_scan=False, from_tilted_scan=True,
        has_measured_gp=True, measured_gp=[87.2, -412.0, -92.6, 2.0], rg2_retract=8.7,
    )
    assert node._is_vertical_j6_safe(*pick_strict.pose_4d[:2], pick_strict.pose_4d[3], margin_deg=5.0)


def test_relaxed_safety_bounds_and_collision_sensitivity(node, monkeypatch):
    from store_robot_control.hardware import dsr_interface
    from store_robot_control.nodes.mock_robot import find_config_dir

    # 1) 실설정 workspace_zones.yaml의 J6(±355°), 작업반경(790mm), Z상한(430mm) 완화 및 바닥 z_min 보존 검증
    guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    assert (guard.j6_min_deg, guard.j6_max_deg) == (-355.0, 355.0)
    assert guard.check_j6_limit(354.5)
    assert not guard.check_j6_limit(355.5)
    assert guard.max_radial_reach_mm == pytest.approx(790.0)
    assert guard.bounds["z_max"] == pytest.approx(430.0)
    assert guard.z_min_at(300.0, 0.0) == pytest.approx(-18.0)
    assert guard.z_min_at(230.0, -480.0) == pytest.approx(-150.0)

    # 2) 두산 충돌 감지 민감도(1%) 적용 검증 (실패 시에도 예외로 죽지 않음)
    calls = []
    api = SimpleNamespace(
        get_tool=lambda: "tool", get_tcp=lambda: "tcp",
        change_collision_sensitivity=lambda val: calls.append(val) or 0,
    )
    monkeypatch.setattr(dsr_interface, "load_dsr_api", lambda *args: api)
    monkeypatch.setitem(sys.modules, "DR_common2", SimpleNamespace(posx=list, posj=list))
    robot = DoosanRobotInterface(
        "dsr01", "m0609", "tool", "tcp", [380, 0, 380, 0, 180, 0], [0, 0, 90, 0, 90, 0],
        collision_sensitivity=1,
    )
    assert calls == [1]
    assert robot._collision_sensitivity_applied is True

    api_fail = SimpleNamespace(
        get_tool=lambda: "tool", get_tcp=lambda: "tcp",
        change_collision_sensitivity=lambda _val: -1,
    )
    monkeypatch.setattr(dsr_interface, "load_dsr_api", lambda *args: api_fail)
    robot_fail = DoosanRobotInterface(
        "dsr01", "m0609", "tool", "tcp", [380, 0, 380, 0, 180, 0], [0, 0, 90, 0, 90, 0],
        collision_sensitivity=1,
    )
    assert robot_fail._collision_sensitivity_applied is False

    # 3) 벽 여유(-8mm까지 허용, -8mm 미만은 차단)
    node._guard = guard
    node._inbound_box = guard.zones.get("inbound_box")
    monkeypatch.setattr(node, "_dry_run", False)
    monkeypatch.setattr(node, "_check_grip", False)
    monkeypatch.setattr(node, "_check_live_robot_bounds", lambda: None)
    monkeypatch.setattr(node, "_step", lambda *_a, **_kw: None)
    monkeypatch.setattr(node, "_verify_grasp", lambda *_a, **_kw: None)
    monkeypatch.setattr(node._robot, "predict_linear_joints", lambda _p, *, reference_joints: list(reference_joints))
    monkeypatch.setattr(node._robot, "solve_continuous_ik", lambda _p, ref, **_kw: list(ref))
    monkeypatch.setattr(node, "_check_joint_path_fkin", lambda *_a, **_kw: None)
    monkeypatch.setattr(node, "_inbound_box_margin", lambda *_a, **_kw: -5.0)
    assert run_goal(node, GoalHandle(
        "pick_place", target=[220.0, -480.0, -40.0, 0.0], destination=[275.1, 0.1, 15.0, 0.0],
        category="pepero_almond",
    )).success

    monkeypatch.setattr(node, "_inbound_box_margin", lambda *_a, **_kw: -9.5)
    res_block = run_goal(node, GoalHandle(
        "pick_place", target=[220.0, -480.0, -40.0, 0.0], destination=[275.1, 0.1, 15.0, 0.0],
        category="pepero_almond",
    ))
    assert not res_block.success
    assert res_block.error_code == "WALL_COLLISION_RISK"


def test_tier2_pull_pick_executes_without_name_error(simulated_live_transfer, monkeypatch):
    node, stages = simulated_live_transfer
    monkeypatch.setattr(node, "_check_grip", False)
    res = run_goal(node, GoalHandle(
        "pick_place",
        target=[676.64, 6.07, 150.07, 88.02],
        destination=[-69.8, -477.4, -40.0, 0.0],
        category="drink_lying",
    ))
    assert res.success, res.error_code
    assert "pull_bottle" in stages


def test_inbound_only_3d_grasp_and_yong_non_inbound_grip(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._enable_tilted_grasp = True
    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    opens, grips, poses_6d = [], [], []
    orig_open = node._gripper.open_mm
    orig_grip = node._gripper.move_mm
    orig_6d = node._robot.move_linear_6d
    monkeypatch.setattr(node._gripper, "open_mm", lambda w, f: (opens.append((w, f)), orig_open(w, f))[1])
    monkeypatch.setattr(node._gripper, "move_mm", lambda w, f: (grips.append((w, f)), orig_grip(w, f))[1])
    monkeypatch.setattr(node._robot, "move_linear_6d", lambda p, *a, **k: (poses_6d.append(list(p)), orig_6d(p, *a, **k))[1])

    # 1) 입고박스(Y < -335mm): 3D 법선 접근(_pending_approach_vec) + inbound 3D 그리퍼 규격(110 / 76 / 5N) 허용
    node._pending_approach_vec = (0.0, -0.766, -0.643)
    res_inb = run_goal(node, GoalHandle(
        "move_to_buffer",
        target=[280.0, -520.0, -10.0, 0.0],
        destination=[275.1, 0.1, 15.0, 0.0],
        category="pepero_almond_front",
    ))
    assert res_inb.success, res_inb.error_code
    assert opens[0][0] == pytest.approx(110.0)
    assert grips[0] == pytest.approx((76.0, 5.0))
    assert any(abs(abs(p[4]) - 180.0) > 5.0 for p in poses_6d)

    # 2) Flip Zone / 진열대 등 입고박스 외 구역: 3D 법선 접근 차단 + origin/yong 그리퍼 규격(108 / 84 / 10N) 적용
    opens.clear()
    grips.clear()
    poses_6d.clear()
    node._pending_approach_vec = (0.0, -0.766, -0.643)
    res_flip = run_goal(node, GoalHandle(
        "pick_place",
        target=[272.8, 234.0, 28.5, 4.7],
        destination=[498.1, 197.6, 168.3, 0.0],
        category="pepero_almond",
    ))
    assert res_flip.success, res_flip.error_code
    assert opens[0][0] == pytest.approx(108.0)
    assert grips[0] == pytest.approx((84.0, 10.0))
    assert all(abs(abs(p[4]) - 180.0) < 1e-3 for p in poses_6d)


def test_tier3_pepero_place_avoids_tilted_shelf_collision(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    moves_4d, moves_6d = [], []
    orig_4d = node._robot.move_linear_4d
    orig_6d = node._robot.move_linear_6d
    monkeypatch.setattr(node._robot, "move_linear_4d", lambda p, *a, **k: (moves_4d.append(list(p)), orig_4d(p, *a, **k))[1])
    monkeypatch.setattr(node._robot, "move_linear_6d", lambda p, *a, **k: (moves_6d.append(list(p)), orig_6d(p, *a, **k))[1])

    # 1) flip_zone -> tier_3_1 배치 시 목적지 반경(664mm >= 635mm)을 반영해 transit_z=198.3mm(<200) 유지,
    #    outer_dest_tilt(25° 기울기 하강) 없이 수직(ry=180°)으로 선반 바닥(168.3mm)에 평평하게 안착한다.
    res = run_goal(node, GoalHandle(
        "pick_place",
        target=[272.82, 233.99, 28.54, 4.69],
        destination=[634.5, 196.7, 168.3, 0.0],
        category="pepero_almond",
    ))
    assert res.success, res.error_code
    assert any(p[0] == pytest.approx(634.5) and p[2] == pytest.approx(168.3) for p in moves_4d)
    assert all(abs(abs(p[4]) - 180.0) < 1e-3 for p in moves_6d)

    # 2) 만약 높은 Z 등으로 인해 25° 기울기가 켜지더라도(ry=155°), 평면 상자 놓기 Z에 +22mm(194.0mm) 보상 적용
    moves_6d.clear()
    res_high = run_goal(node, GoalHandle(
        "pick_place",
        target=[498.1, 197.6, 172.0, 0.0],
        destination=[634.5, 196.7, 172.0, 0.0],
        category="pepero_almond",
    ))
    assert res_high.success, res_high.error_code
    tilted_place = [p for p in moves_6d if abs(p[4] - 155.0) < 1e-3 and p[2] < 200.0]
    assert tilted_place and tilted_place[0][2] == pytest.approx(194.0)


def test_goal_approach_vec_drives_6d_normal_grasp_for_inbound_pepero_and_drink(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    node._enable_tilted_grasp = True
    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    poses_6d = []
    joint_moves = []
    orig_6d = node._robot.move_linear_6d
    orig_j = node._robot.move_joint
    monkeypatch.setattr(node._robot, "move_linear_6d", lambda p, *a, **k: (poses_6d.append(list(p)), orig_6d(p, *a, **k))[1])
    monkeypatch.setattr(node._robot, "move_joint", lambda j, *a, **k: (joint_moves.append(list(k.get("simulated_pose") or [])), orig_j(j, *a, **k))[1])

    av = (0.0, -0.643, -0.766)
    # 1) Inbound pick_place Pepero via Goal.approach_vec (without topic _pending_approach_vec)
    res_pep = run_goal(node, GoalHandle(
        "pick_place",
        target=[280.0, -520.0, -10.0, 0.0],
        destination=[275.1, 0.1, 15.0, 0.0],
        category="pepero_almond_front",
        approach_vec=av,
    ))
    assert res_pep.success, res_pep.error_code
    assert len(poses_6d) >= 2
    assert poses_6d[0][0] == pytest.approx(280.0 - 4.0, abs=0.2)
    assert poses_6d[0][1] == pytest.approx(-520.0 + av[1] * 47.0, abs=0.3)
    assert poses_6d[0][2] == pytest.approx(-10.0 + av[2] * 47.0, abs=0.3)
    # Verify linear approach vector from above_6d to target_6d aligns with av
    above_pose = next(p for p in joint_moves if p)
    delta = [poses_6d[0][i] - above_pose[i] for i in range(3)]
    norm_d = sum(d * d for d in delta) ** 0.5
    assert norm_d > 50.0
    for i in range(3):
        assert delta[i] / norm_d == pytest.approx(av[i], abs=0.02)

    # 2) Inbound pick_place Drink leaning via Goal.approach_vec plunges along av (not pure -Z)
    poses_6d.clear()
    joint_moves.clear()
    res_drk = run_goal(node, GoalHandle(
        "pick_place",
        target=[250.0, -500.0, -20.0, 0.0],
        destination=[275.1, 0.1, 15.0, 0.0],
        category="drink_lying",
        approach_vec=av,
    ))
    assert res_drk.success, res_drk.error_code
    assert len(poses_6d) >= 2
    assert poses_6d[0][0] == pytest.approx(250.0, abs=0.2)
    assert poses_6d[0][1] == pytest.approx(-500.0 + av[1] * 45.0, abs=0.3)
    assert poses_6d[0][2] == pytest.approx(-20.0 + av[2] * 45.0, abs=0.3)


def test_disabled_tilted_grasp_ignores_approach_vec_and_uses_vertical_pick(node, monkeypatch):
    from store_robot_control.nodes.mock_robot import find_config_dir

    assert node._enable_tilted_grasp is False
    node._guard = SafetyGuard(find_config_dir() / "workspace_zones.yaml")
    poses_6d, poses_4d = [], []
    orig_6d = node._robot.move_linear_6d
    orig_4d = node._robot.move_linear_4d
    monkeypatch.setattr(node._robot, "move_linear_6d", lambda p, *a, **k: (poses_6d.append(list(p)), orig_6d(p, *a, **k))[1])
    monkeypatch.setattr(node._robot, "move_linear_4d", lambda p, *a, **k: (poses_4d.append(list(p)), orig_4d(p, *a, **k))[1])

    res = run_goal(node, GoalHandle(
        "pick_place",
        target=[280.0, -520.0, -10.0, 0.0],
        destination=[275.1, 0.1, 15.0, 0.0],
        category="pepero_almond",
        approach_vec=(0.0, -0.766, -0.643),
    ))
    assert res.success, res.error_code
    assert all(abs(abs(p[4]) - 180.0) < 1e-3 for p in poses_6d)
    assert any(abs(p[0] - 280.0) < 0.2 and abs(p[1] + 520.0) < 0.2 for p in poses_4d)
