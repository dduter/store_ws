#!/usr/bin/env python3
"""실기 테스트/시연 후 ROS 2 노드 로그·하드웨어 상태·아카이브 디버그 이미지를 한 번에 수집·병합한다.

터미널 스크롤백이 잘려도 ~/.ros/log/latest/launch.log 의 모든 노드 PID 로그를 시간순으로 병합하여
터미널 출력 + /tmp/store_last_diag.txt 에 전체 보존한다.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import re
import subprocess
from pathlib import Path

ROS_LOG_DIR = Path.home() / ".ros" / "log"
DEBUG_HIST_DIR = Path("/tmp/store_debug_history")
BLACKBOX_FILE = Path("/home/yongsoo/store_ws/data/logs/robot_blackbox.jsonl")
OUT_FILE = Path("/tmp/store_last_diag.txt")

PID_RE = re.compile(r"\[([a-zA-Z0-9_\-]+)\]: process started with pid \[(\d+)\]")
LAUNCH_TS_RE = re.compile(r"^(\d+\.\d+)\s+\[")
LINE_TS_RE = re.compile(r"^\[([A-Z]+)\]\s+\[(\d+\.\d+)\]\s+\[([^\]]+)\]:\s*(.*)$")
STORE_BOT_NODES = ("perception_node", "orchestrator", "executor_node")

IMPORTANT_TAGS = (
    "[ERROR]", "[WARN]",
    "[DEPTH_FUSE]", "[INBOUND_TOP3D]", "[INBOUND_DET]", "[BACK_INFER]", "[BACK_GUARD_TOP3D]",
    "[INBOUND_SKIP_FLOOR]", "[GRASP_PC]", "[FLIP_DET]", "[FLIP_CONTEXT_KEEP]",
    "[PICK_PC]", "[PICK_CORNER_AVOID]", "[TABLE_CORNER_AVOID]", "[PICK_EXEC]",
    "[GRIPPER_OPEN]", "[GRASP_CHECK]", "[LIFT_SLIP_DETECTED]", "[WALL_NUDGE]",
    "[WALL_COLLISION_BLOCK]", "[REORIENT_EXEC]", "[REORIENT_PC]", "[ALIGN_POSTICK]",
    "[CLOSEUP_RESULT]", "[GOAL_LATE_CANCEL]", "[STEP_FAIL]", "J6 차단",
    "소프트 랜딩", "로봇 단계", "작업 시작:", "작업 종료:", "명령 처리 종료:",
    "모드 자동 전환:", "NO_FRESH_SCAN_FRAMES", "GRIPPER_SAFETY_LATCH",
    "OUT_OF_REACH", "INVALID_POSE", "GRASP_FAIL", "SAFETY_STOP",
)


def _is_store_bot_session(launch_dir: Path) -> bool:
    launch_log = launch_dir / "launch.log"
    if not launch_log.exists():
        return False
    try:
        head = launch_log.read_text(encoding="utf-8", errors="replace")[:4096]
    except OSError:
        return False
    return any(name in head for name in STORE_BOT_NODES)


def _find_latest_launch_dir(session_name: str | None) -> Path | None:
    if session_name:
        cand = ROS_LOG_DIR / session_name
        if cand.is_dir():
            return cand
    latest = ROS_LOG_DIR / "latest"
    latest_resolved = latest.resolve() if latest.exists() else None
    if latest_resolved and latest_resolved.is_dir() and _is_store_bot_session(latest_resolved):
        return latest_resolved
    dirs = sorted(
        (p for p in ROS_LOG_DIR.iterdir() if p.is_dir() and (p / "launch.log").exists()),
        key=lambda p: p.stat().st_mtime,
        reverse=True,
    )
    for d in dirs[:20]:
        if _is_store_bot_session(d):
            return d
    return latest_resolved or (dirs[0] if dirs else None)


def _parse_session_pids(launch_dir: Path) -> tuple[dict[int, str], float]:
    launch_log = launch_dir / "launch.log"
    pids: dict[int, str] = {}
    launch_start_ts = launch_dir.stat().st_mtime
    if not launch_log.exists():
        return pids, launch_start_ts
    first_ts: float | None = None
    for line in launch_log.read_text(encoding="utf-8", errors="replace").splitlines():
        if first_ts is None:
            tm = LAUNCH_TS_RE.match(line)
            if tm:
                first_ts = float(tm.group(1))
        m = PID_RE.search(line)
        if m:
            pids[int(m.group(2))] = m.group(1)
    return pids, (first_ts if first_ts is not None else launch_start_ts)


def _pid_log_belongs_to_session(path: Path, launch_start_ts: float) -> bool:
    # 동일 PID가 과거 날짜에 재사용된 로그 파일 혼입 차단
    m = re.search(r"_(\d{10,16})\.log$", path.name)
    if m:
        raw_num = int(m.group(1))
        file_ts = raw_num / 1000.0 if raw_num > 10**11 else float(raw_num)
        if file_ts < launch_start_ts - 10.0:
            return False
    try:
        if path.stat().st_mtime < launch_start_ts - 5.0:
            return False
    except OSError:
        return False
    return True


def _collect_node_logs(
    pids: dict[int, str], launch_start_ts: float, launch_mtime: float,
) -> tuple[list[tuple[float, str, str]], tuple[float, float]]:
    entries: list[tuple[float, str, str]] = []
    matched_files: set[Path] = set()
    for pid, node_label in pids.items():
        for fp in glob.glob(str(ROS_LOG_DIR / f"*_{pid}_*.log")):
            path = Path(fp)
            if not _pid_log_belongs_to_session(path, launch_start_ts):
                continue
            matched_files.add(path)
            _read_log_file(path, node_label, entries)

    # 별도 런치로 실행된 realsense2_camera_node / ros2_control_node의 같은 세션 시간대 WARN/ERROR 수집
    ts_vals = [e[0] for e in entries if e[0] > 0]
    ts_lo = (min(ts_vals) - 10.0) if ts_vals else (launch_start_ts - 10.0)
    ts_hi = (max(ts_vals) + 120.0) if ts_vals else (launch_mtime + 120.0)
    for pattern in ("realsense2_camera_node_*.log", "ros2_control_node_*.log"):
        for fp in glob.glob(str(ROS_LOG_DIR / pattern)):
            path = Path(fp)
            if path in matched_files:
                continue
            try:
                if abs(path.stat().st_mtime - launch_mtime) <= 7200 and path.stat().st_mtime >= ts_lo:
                    _read_log_file(
                        path, path.name.split("_")[0], entries,
                        only_warn_err=True, ts_range=(ts_lo, ts_hi),
                    )
            except OSError:
                continue

    entries.sort(key=lambda x: x[0])
    return entries, (ts_lo, ts_hi)


def _read_log_file(
    path: Path,
    fallback_node: str,
    out: list[tuple[float, str, str]],
    *,
    only_warn_err: bool = False,
    ts_range: tuple[float, float] | None = None,
) -> None:
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return
    last_ts = 0.0
    for raw in text.splitlines():
        m = LINE_TS_RE.match(raw)
        if m:
            lvl, ts_s, node, msg = m.groups()
            last_ts = float(ts_s)
            if ts_range is not None and not (ts_range[0] <= last_ts <= ts_range[1]):
                continue
            if only_warn_err and (
                lvl not in ("WARN", "ERROR", "FATAL")
                or "Skip dt=" in msg
                or "Overrun detected!" in msg
                or "Overrun might occur" in msg
                or "Could not enable FIFO" in msg
                or "HARDWARE_CLOCK" in msg
            ):
                continue
            out.append((last_ts, lvl, f"[{lvl}] [{ts_s}] [{node}]: {msg}"))
        elif not only_warn_err and raw.strip():
            out.append((last_ts + 1e-6, "RAW", f"[RAW] [{fallback_node}]: {raw}"))


def _check_realsense_usb() -> str:
    try:
        res = subprocess.run(["lsusb"], capture_output=True, text=True, timeout=3.0, check=False)
        lines = [ln for ln in res.stdout.splitlines() if re.search(r"8086:|realsense", ln, re.I)]
        return "\n".join(lines) if lines else "⚠️ RealSense USB 장치(8086) 미인식!"
    except Exception as exc:
        return f"lsusb 실행 실패: {exc}"


def _check_yolo_docker() -> str:
    try:
        res = subprocess.run(
            ["docker", "ps", "-a", "--filter", "name=^yolo-detection$", "--format", "{{.Status}}"],
            capture_output=True, text=True, timeout=3.0, check=False,
        )
        status = (res.stdout or "").strip()
        if not status:
            return "⚠️ yolo-detection 컨테이너 없음"
        return status if status.startswith("Up") else f"⚠️ yolo-detection 비정상 상태: {status}"
    except Exception as exc:
        return f"docker 확인 실패: {exc}"


def _collect_blackbox_summary(ts_range: tuple[float, float]) -> list[str]:
    if not BLACKBOX_FILE.exists():
        return ["  (robot_blackbox.jsonl 없음)"]
    from datetime import datetime
    out: list[str] = []
    try:
        raw_lines = BLACKBOX_FILE.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError:
        return ["  (robot_blackbox.jsonl 읽기 실패)"]
    for raw in raw_lines[-200:]:
        try:
            rec = json.loads(raw)
        except Exception:
            continue
        ts_iso = rec.get("timestamp_utc")
        if not ts_iso:
            continue
        try:
            ep = datetime.fromisoformat(ts_iso).timestamp()
        except Exception:
            continue
        # 2026 시스템 시계 vs ROS 타임스탬프 보정 불필요 (둘 다 wall clock), 단 여유 30초 허용
        if not (ts_range[0] - 30.0 <= ep <= ts_range[1] + 30.0):
            continue
        g = rec.get("goal") or {}
        gp = rec.get("grasp_plan") or {}
        t_local = str(rec.get("timestamp_local", ""))[11:19]
        out.append(
            f"  [{t_local}] action={rec.get('action_type')} cat={rec.get('product_category')} "
            f"ok={rec.get('success')} err={rec.get('error_code')} "
            f"target={g.get('target_pose')} dest={g.get('dest_pose')} "
            f"gp_width=({gp.get('open_width_mm')},{gp.get('grasp_width_mm')}) final={rec.get('final_pose')}"
        )
    return out[-20:] if out else ["  (해당 세션 시간대의 blackbox 기록 없음)"]


def _collect_launch_errors(launch_dir: Path) -> list[str]:
    launch_log = launch_dir / "launch.log"
    if not launch_log.exists():
        return []
    out: list[str] = []
    for line in launch_log.read_text(encoding="utf-8", errors="replace").splitlines():
        if "[ERROR]" in line or "process has died" in line or "Traceback" in line:
            out.append(f"  [launch.log] {line}")
    return out


def _list_debug_images() -> list[str]:
    found: list[str] = []
    for name in (
        "/tmp/inbound_det_debug.jpg",
        "/tmp/flip_zone_debug.jpg",
        "/tmp/display_grasp_debug.jpg",
        "/tmp/closeup_debug.jpg",
        "/tmp/inspect_debug.jpg",
    ):
        p = Path(name)
        if p.exists():
            mtime = os.path.getmtime(p)
            import time as _t
            found.append(f"  - {name} ({_t.strftime('%H:%M:%S', _t.localtime(mtime))})")
    if DEBUG_HIST_DIR.exists():
        hist = sorted(DEBUG_HIST_DIR.glob("*.jpg"))[-12:]
        if hist:
            found.append(f"  [아카이브 최근 {len(hist)}장: {DEBUG_HIST_DIR}]")
            for p in hist:
                found.append(f"  - {p}")
    return found or ["  (저장된 디버그 이미지 없음)"]


def main() -> None:
    parser = argparse.ArgumentParser(description="store_ws 실기 진단 로그 자동 수집기")
    parser.add_argument("--session", default=None, help="특정 ~/.ros/log/<dir> 세션 지정")
    parser.add_argument("--tail", type=int, default=120, help="화면 출력 최대 줄 수 (파일에는 전체 저장)")
    parser.add_argument("--all", action="store_true", help="화면에도 필터 없이 모든 로그 줄 포함")
    args = parser.parse_args()

    launch_dir = _find_latest_launch_dir(args.session)
    if launch_dir is None:
        print("ROS 2 launch 로그 디렉터리를 찾지 못했습니다.")
        return

    pids, launch_start_ts = _parse_session_pids(launch_dir)
    entries, ts_range = _collect_node_logs(pids, launch_start_ts, launch_dir.stat().st_mtime)

    selected = entries if args.all else [
        e for e in entries
        if e[1] in ("WARN", "ERROR", "FATAL") or any(tag in e[2] for tag in IMPORTANT_TAGS)
    ]

    warn_err = _collect_launch_errors(launch_dir) + [
        e[2] for e in entries if e[1] in ("WARN", "ERROR", "FATAL") or "[STEP_FAIL]" in e[2]
    ]
    blackbox_lines = _collect_blackbox_summary(ts_range)

    header_lines: list[str] = [
        "=== STORE DEMO DIAGNOSTIC REPORT ===",
        f"Launch Session : {launch_dir.name}",
        f"Tracked PIDs   : {pids}",
        f"RealSense USB  : {_check_realsense_usb()}",
        f"YOLO Docker    : {_check_yolo_docker()}",
        f"Total Lines    : {len(entries)} (핵심 필터: {len(selected)}줄, WARN/ERROR: {len(warn_err)}건)",
        "",
        "--- [1] WARN / ERROR / FAIL 요약 ---",
        *(warn_err[-30:] if warn_err else ["  (경고/오류 없음)"]),
        "",
        "--- [2] 디버그 이미지 목록 ---",
        *_list_debug_images(),
        "",
        "--- [3] robot_blackbox 최근 실행 요약 ---",
        *blackbox_lines,
        "",
    ]
    # 파일(/tmp/store_last_diag.txt)에는 누락 방지를 위해 필터 없는 전체 시계열 로그 저장
    file_report = "\n".join([
        *header_lines,
        "--- [4] 통합 시계열 전체 로그 (필터 없음, 미잘림) ---",
        *(e[2] for e in entries),
    ]) + "\n"
    OUT_FILE.write_text(file_report, encoding="utf-8")

    # 화면에는 요약 + 핵심 필터 마지막 --tail 줄만 간결히 출력
    body_lines = [e[2] for e in selected]
    if len(body_lines) > args.tail:
        shown = [f"  ... ({len(body_lines) - args.tail}줄 생략 — 전체는 {OUT_FILE} 참조) ...", *body_lines[-args.tail:]]
    else:
        shown = body_lines
    print("\n".join([*header_lines, "--- [4] 통합 시계열 핵심 로그 (요약) ---", *shown]))
    print(f"\n[저장 완료] 전체 미잘림 로그: {OUT_FILE}")


if __name__ == "__main__":
    main()
