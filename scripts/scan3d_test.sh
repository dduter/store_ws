#!/usr/bin/env bash
set -euo pipefail

WS_DIR="/home/ms-04/store_ws"
COBOT_DIR="/home/ms-04/cobot2_ws"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-40}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://${WS_DIR}/config/cyclonedds.xml}"
# ROS 2 Jazzy 종료 시 joint_state_publisher/ros2 CLI의 ExternalShutdownException이 Apport 데스크톱 팝업을 띄우지 않도록 격리
export APPORT_REPORT_DIR="/tmp/sodreal_crash"
mkdir -p /tmp/sodreal_crash 2>/dev/null || true

set +u
source /opt/ros/jazzy/setup.bash
source "${COBOT_DIR}/install/setup.bash"
source "${WS_DIR}/install/setup.bash"
set -u

ros2 daemon start >/dev/null 2>&1 || true

STARTED_PIDS=()
_kill_orphans() {
  for pat in "[r]os2_control_node" "[O]nRobotRGControllerServer" "[g]ripper_joint_state_publisher" "[e]xecutor_node" "[p]erception_node" "[w]eb_ui_node" "[m]0609_rg2_bringup"; do
    pkill -f "$pat" 2>/dev/null || true
  done
  sleep 1
  for pat in "[r]os2_control_node" "[O]nRobotRGControllerServer" "[e]xecutor_node" "[p]erception_node"; do
    pkill -9 -f "$pat" 2>/dev/null || true
  done
}

cleanup() {
  if [ "${#STARTED_PIDS[@]}" -gt 0 ]; then
    echo ""
    echo "[sodreal] 이번 세션에서 띄운 백그라운드 노드를 종료합니다..."
    for pid in "${STARTED_PIDS[@]}"; do
      kill -INT "$pid" 2>/dev/null || true
    done
    sleep 1.5
    for pid in "${STARTED_PIDS[@]}"; do
      pkill -P "$pid" 2>/dev/null || true
      kill "$pid" 2>/dev/null || true
    done
    _kill_orphans
    rm -f /var/crash/_opt_ros_jazzy_*.crash 2>/dev/null || true
    echo "[sodreal] 종료 완료."
  fi
}
trap cleanup EXIT

echo "=========================================="
echo "  24시 무인편의점 실물 로봇 · 3D 비전 테스트 (sodreal)"
echo "=========================================="

if ! ping -c 1 -W 1 192.168.1.100 >/dev/null 2>&1; then
  echo "[오류] 로봇(192.168.1.100)에 ping이 닿지 않습니다. 이더넷/전원을 확인하세요."
  exit 1
fi
echo "[OK] 로봇 네트워크(192.168.1.100) 연결 확인"

# 1. RealSense 확인 (토픽 실제 발행까지 대기)
if ! pgrep -f "realsense2_camera_node" >/dev/null 2>&1; then
  echo "[시작] RealSense D435i 드라이버 기동 중..."
  ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true camera_namespace:=/ >/tmp/sodreal_realsense.log 2>&1 &
  STARTED_PIDS+=($!)
  echo -n "  카메라 토픽 대기 중"
  cam_ready=0
  for _ in $(seq 1 15); do
    if ros2 topic list 2>/dev/null | grep -qE "/camera(/camera)?/aligned_depth_to_color/image_raw"; then
      echo " -> 준비 완료!"
      cam_ready=1
      break
    fi
    echo -n "."
    sleep 1
  done
  if [ "$cam_ready" -eq 0 ]; then
    echo " -> [경고] 카메라 토픽 지연 (/tmp/sodreal_realsense.log 확인)"
  fi
else
  echo "[OK] RealSense 이미 실행 중"
fi

# 2. 기존 잔여 프로세스 정리 후 perception_node / web_ui_node 기동
_kill_orphans
sleep 1

echo "[시작] perception_node (3D 월드/파지 엔진) 기동 중..."
ros2 launch store_bringup vision.launch.py enable_realsense:=false enable_yolo_docker:=false enable_webcam:=false >/tmp/sodreal_vision.log 2>&1 &
STARTED_PIDS+=($!)

echo "[시작] web_ui_node (3D 월드 뷰어: http://localhost:8080) 기동 중..."
ros2 launch store_bringup web_ui.launch.py >/tmp/sodreal_webui.log 2>&1 &
STARTED_PIDS+=($!)

echo -n "  비전 스캔 서비스 대기 중"
vis_ready=0
for _ in $(seq 1 20); do
  if ros2 service list 2>/dev/null | grep -q "/store/scan_workspace"; then
    echo " -> 준비 완료!"
    vis_ready=1
    break
  fi
  echo -n "."
  sleep 1
done
if [ "$vis_ready" -eq 0 ]; then
  echo " -> [오류] perception_node 서비스(/store/scan_workspace) 기동 실패 (/tmp/sodreal_vision.log 확인)"
  exit 1
fi

# 3. 실물 로봇 bringup 기동 (컨트롤러 서비스 활성화까지 대기)
if ! ros2 service list 2>/dev/null | grep -q "dsr_controller2/motion/move_line"; then
  echo "[시작] m0609_rg2_bringup (mode:=real host:=192.168.1.100) 기동 중..."
  ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=192.168.1.100 >/tmp/sodreal_bringup.log 2>&1 &
  STARTED_PIDS+=($!)
  echo -n "  컨트롤러 및 그리퍼 서비스 대기 중"
  bringup_ready=0
  for _ in $(seq 1 35); do
    if ros2 service list 2>/dev/null | grep -q "dsr_controller2/motion/move_line"; then
      echo " -> 준비 완료!"
      bringup_ready=1
      break
    fi
    echo -n "."
    sleep 1
  done
  if [ "$bringup_ready" -eq 0 ]; then
    echo " -> [오류] 로봇 컨트롤러 기동 타임아웃 (/tmp/sodreal_bringup.log 확인)"
    exit 1
  fi
else
  echo "[OK] dsr_controller2 이미 실행 중"
fi

# 4. executor_node 기동
if ! ros2 action list 2>/dev/null | grep -q "/store/execute_robot_task"; then
  echo "[시작] executor_node (dry_run:=false) 기동 중..."
  ros2 launch store_bringup executor.launch.py dry_run:=false >/tmp/sodreal_executor.log 2>&1 &
  STARTED_PIDS+=($!)
  echo -n "  액션 서버 대기 중"
  exec_ready=0
  for _ in $(seq 1 25); do
    if ros2 action list 2>/dev/null | grep -q "/store/execute_robot_task"; then
      echo " -> 준비 완료!"
      exec_ready=1
      break
    fi
    echo -n "."
    sleep 1
  done
  if [ "$exec_ready" -eq 0 ]; then
    echo " -> [오류] executor_node 액션 서버 기동 타임아웃 (/tmp/sodreal_executor.log 확인)"
    exit 1
  fi
else
  echo "[OK] executor_node 이미 실행 중"
fi

echo ""
echo "[준비 완료] 웹 UI 3D 뷰어: http://localhost:8080 (직원·관리자 관제 -> 매장 관리 하단)"

run_action() {
  local action_type="$1"
  echo "[실행] action_type=${action_type} ..."
  ros2 action send_goal /store/execute_robot_task store_interfaces/action/ExecuteRobotTask "{action_type: '${action_type}'}" --feedback
}

_build_inbound_move_goal() {
  python3 - <<'PYEOF'
import json, sys, urllib.request
from pathlib import Path
import numpy as np

meta = None
p = Path("/home/ms-04/store_ws/data/scans/latest_world3d_meta.json")
if p.is_file():
    meta = json.loads(p.read_text(encoding="utf-8"))
else:
    try:
        meta = json.loads(urllib.request.urlopen("http://127.0.0.1:8080/api/world3d", timeout=2).read())
    except Exception:
        pass
if not meta:
    raise SystemExit("ERR: 스캔 데이터가 없습니다. 먼저 1(또는 6)번을 실행하세요.")

inb_objs = [
    o for o in meta.get("objects", [])
    if isinstance(o.get("center"), (list, tuple)) and len(o["center"]) >= 3
    and 36.1 <= float(o["center"][0]) <= 425.7
    and -631.4 <= float(o["center"][1]) <= -341.3
]
if not inb_objs:
    raise SystemExit("ERR: inbound_box 내부에서 탐지된 객체가 없습니다.")

tgt_info = None
tgt_p = Path("/tmp/sodreal_closeup_target.json")
if tgt_p.is_file():
    try:
        tgt_info = json.loads(tgt_p.read_text(encoding="utf-8"))
        tgt_p.unlink(missing_ok=True)
    except Exception:
        pass

def _prod_family(lbl: str) -> str:
    s = lbl.lower()
    if any(k in s for k in ("drink", "bottle", "tomato")):
        return "drink"
    if any(k in s for k in ("pepero", "paper_box")):
        return "pepero"
    if any(k in s for k in ("postick", "snack_bag")):
        return "postick"
    if "back" in s:
        return "back"
    return s.replace("_front", "").replace("_back", "")

if tgt_info and "x" in tgt_info and "y" in tgt_info:
    tx, ty = float(tgt_info["x"]), float(tgt_info["y"])
    tz = float(tgt_info["z"]) if "z" in tgt_info else None
    tlbl = str(tgt_info.get("label", "")).lower()
    tfamily = _prod_family(tlbl)
    near_same = [
        o for o in inb_objs
        if ((float(o["center"][0]) - tx) ** 2 + (float(o["center"][1]) - ty) ** 2) ** 0.5 <= 65.0
        and (tz is None or abs(float(o["center"][2]) - tz) <= 45.0)
        and (tfamily == "back" or _prod_family(str(o.get("label", ""))) in (tfamily, "back"))
    ]
    if not near_same:
        print(f"[근접 후 소실] target={tlbl} ({tx:.1f}, {ty:.1f}, {tz if tz is not None else 0:.1f}) 반경 65mm/Z 45mm 내 미검출", file=sys.stderr)
        print("SKIP_RESCAN")
        sys.exit(0)
    obj = min(
        near_same,
        key=lambda o: (
            0 if str(o.get("label", "")).lower() == tlbl else 1,
            (float(o["center"][0]) - tx) ** 2 + (float(o["center"][1]) - ty) ** 2
            + ((float(o["center"][2]) - tz) ** 2 if tz is not None else 0.0),
        ),
    )
    oc = obj["center"]
    print(
        f"[근접 스캔 후 매칭] 선정={tlbl}({tx:.1f},{ty:.1f}) -> 최종={obj.get('label')}({oc[0]:.1f},{oc[1]:.1f},{oc[2]:.1f})",
        file=sys.stderr,
    )
else:
    obj = max(inb_objs, key=lambda o: (int(o.get("depth_layer", 0)), float(o["center"][2])))

label = str(obj.get("label", "pepero_almond_front"))
cx, cy, cz = (round(float(v), 1) for v in obj["center"][:3])
yaw = float(obj.get("yaw_deg", 0.0))

best_strategy = ""
best_tilt = 0.0
best_app = (0.0, 0.0, -1.0)
fwd_hint = None
if isinstance(obj.get("forward_xy"), (list, tuple)) and len(obj["forward_xy"]) >= 2:
    fwd_hint = (float(obj["forward_xy"][0]), float(obj["forward_xy"][1]))

npz_path = Path("/home/ms-04/store_ws/data/scans/latest_world3d.npz")
chosen_cand = None
if npz_path.is_file():
    try:
        from store_vision.core.grasp_3d import plan_3d_grasps_for_object
        npz = np.load(npz_path)
        key = f"obj_{obj['id']}"
        obj_xyz = npz[key] if key in npz else npz["world_xyz"]
        cands = plan_3d_grasps_for_object(
            label, obj_xyz, npz["world_xyz"],
            depth_layer=int(obj.get("depth_layer", 1)),
            forward_xy_hint=fwd_hint,
        )
        chosen_cand = next(
            (
                c for c in cands
                if 20.0 <= float(c.center_mm[0]) <= 445.0
                and -650.0 <= float(c.center_mm[1]) <= -325.0
            ),
            None,
        )
        if chosen_cand is not None:
            cx, cy, cz = (round(float(v), 1) for v in chosen_cand.center_mm)
            yaw = float(chosen_cand.yaw_deg)
            best_strategy = str(chosen_cand.strategy)
            best_tilt = float(chosen_cand.tilt_deg)
            best_app = tuple(round(float(v), 3) for v in chosen_cand.approach_vec)
    except Exception:
        pass
else:
    if "pepero" in label.lower():
        yaw = ((yaw + 90.0 + 180.0) % 360.0) - 180.0

exec_label = label
if "back" in label.lower():
    if best_strategy.startswith("bag_"):
        exec_label = "postick_front"
    elif best_strategy.startswith("box_"):
        exec_label = "pepero_almond_front"
    elif best_strategy.startswith("square_bottle_"):
        exec_label = "drink_lying"
elif any(k in label.lower() for k in ("drink", "bottle", "tomato")):
    exec_label = "drink_lying"

if any(k in exec_label.lower() for k in ("drink", "bottle", "tomato", "postick", "snack_bag")) or best_strategy:
    cz = round(max(cz, -102.0), 1)
else:
    cz = round(max(cz - 3.0, -94.0), 1)

is_directed = any(k in exec_label.lower() for k in ("drink", "bottle", "tomato")) or (
    any(k in exec_label.lower() for k in ("pepero", "paper_box")) and fwd_hint is not None
)
is_postick = any(k in exec_label.lower() for k in ("postick", "snack_bag"))
try:
    from store_vision.core.coordinate_math import closing_yaw_to_inbound_raw_rz
    raw_rz = closing_yaw_to_inbound_raw_rz(yaw, directed=is_directed)
except Exception:
    raw_rz = round(((yaw + 180.0) % 360.0) - 180.0, 1)

final_rz = round(-raw_rz, 1)
print(
    f"[검증] strategy={best_strategy or 'meta'} | tilt={best_tilt:.1f}° | app={list(best_app)} | "
    f"물체 yaw={yaw:.1f}° -> raw_rz={raw_rz:.1f}° -> final_rz={final_rz:.1f}°",
    file=sys.stderr,
)
if chosen_cand is not None:
    ax, ay, az = (round(float(v), 4) for v in chosen_cand.approach_vec)
    Path("/tmp/sodreal_approach_vec.json").write_text(json.dumps([ax, ay, az]), encoding="utf-8")
else:
    Path("/tmp/sodreal_approach_vec.json").write_text(json.dumps([0.0, 0.0, -1.0]), encoding="utf-8")

dest_pose = [275.1, 0.1, -15.0, 0.0]
try:
    import yaml
    z_cfg = yaml.safe_load(Path("/home/ms-04/store_ws/config/workspace_zones.yaml").read_text(encoding="utf-8"))
    fz = z_cfg.get("zones", {}).get("flip_zone") or z_cfg.get("poses", {}).get("flip_zone")
    if isinstance(fz, (list, tuple)) and len(fz) >= 4:
        if is_postick:
            fz_drop_off = 0.0
        elif any(k in exec_label.lower() for k in ("drink", "bottle", "tomato")):
            fz_drop_off = 35.0
        else:
            fz_drop_off = 30.0
        dest_pose = [round(float(fz[0]), 1), round(float(fz[1]), 1), round(float(fz[2]) - fz_drop_off, 1), round(float(fz[3]), 1)]
except Exception:
    pass

Path("/tmp/sodreal_place_meta.json").write_text(
    json.dumps({"exec_label": exec_label, "is_back": ("back" in label.lower())}),
    encoding="utf-8",
)
print(f"{{action_type: 'move_to_buffer', product_category: '{exec_label}', target_pose: [{cx}, {cy}, {cz}, {raw_rz}], dest_pose: {dest_pose}}}")
PYEOF
}

while true; do
  echo ""
  echo "------ [실물 테스트 메뉴] ------"
  echo "  1) 입고박스 3-View 스캔 (scan_inbound_pose)"
  echo "  2) 진열대 3-View 스캔 (scan_pose)"
  echo "  3) 전체 구역 15-View 스윕 (scan_global_pose)"
  echo "  4) 최신 3D 월드 스캔 요약 확인 (/api/world3d)"
  echo "  5) 현재 3D 스캔 데이터 백업 저장 (data/scans/)"
  echo "  6) 입고박스 타겟 근접 다각도 3-View 스캔 (closeup_inbound_pose)"
  echo "  7) 최상단 탐지 객체 실물 파지 후 버퍼 이동 테스트 (move_to_buffer)"
  echo "  8) 다중 객체 자동 연속 정리 (스캔 -> 3각 근접 스캔 -> 파지 -> 진열 반복)"
  echo "  0) 홈 자세 이동 (home)"
  echo "  r) 비상 정지 해제 (emergency_stop=false)"
  echo "  q) 종료"
  read -r -p "선택: " choice || break
  case "$choice" in
    1) run_action "scan_inbound_pose" ;;
    2) run_action "scan_pose" ;;
    3) run_action "scan_global_pose" ;;
    4)
      python3 - <<'PYEOF'
import json, urllib.request
try:
    data = json.loads(urllib.request.urlopen("http://127.0.0.1:8080/api/world3d", timeout=3).read())
    print(f"zone={data.get('zone')} | views={data.get('view_count')} | points={data.get('total_points')} | objects={len(data.get('objects', []))}")
    for o in data.get("objects", []):
        print(f"  - {o['label']} (L{o['depth_layer']}): center={o['center']} extent={o['extent']} yaw={o['yaw_deg']}° pts={o['point_count']}")
except Exception as e:
    print(f"조회 실패: {e}")
PYEOF
      ;;
    5)
      python3 - <<'PYEOF'
import json, urllib.request
from datetime import datetime
from pathlib import Path
try:
    raw = urllib.request.urlopen("http://127.0.0.1:8080/api/world3d", timeout=3).read().decode("utf-8")
    out_dir = Path("/home/ms-04/store_ws/data/scans")
    out_dir.mkdir(parents=True, exist_ok=True)
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = out_dir / f"world3d_backup_{ts}.json"
    out_path.write_text(raw, encoding="utf-8")
    data = json.loads(raw)
    print(f"[백업 완료] {out_path} (points={data.get('total_points')}, objects={len(data.get('objects', []))})")
    print("  (원본 고해상도 포인트 클라우드는 data/scans/latest_world3d.npz 에도 자동 저장됩니다.)")
except Exception as e:
    print(f"백업 실패: {e}")
PYEOF
      ;;
    6) run_action "closeup_inbound_pose" ;;
    7)
      GOAL_YAML=$(_build_inbound_move_goal) || { echo "$GOAL_YAML"; continue; }
      if [ "$GOAL_YAML" = "SKIP_RESCAN" ]; then
        echo "[재스캔] 정밀 스캔 후 타겟 물품이 90mm 이내에서 소실되어 파지를 취소합니다."
        continue
      fi
      echo "[준비] $GOAL_YAML"
      read -r -p "실물 로봇을 이동해 집기 테스트를 진행할까요? (y/N): " go_ans || go_ans="n"
      if [[ "${go_ans,,}" == "y" ]]; then
        APP_VEC=$(cat /tmp/sodreal_approach_vec.json 2>/dev/null || echo "[0.0, 0.0, -1.0]")
        ros2 topic pub --once /store/grasp_approach_vec std_msgs/msg/Float64MultiArray "{data: ${APP_VEC}}" >/dev/null 2>&1 || true
        sleep 0.05
        ros2 action send_goal /store/execute_robot_task store_interfaces/action/ExecuteRobotTask "$GOAL_YAML" --feedback
      else
        echo "[취소] 파지 테스트를 취소했습니다."
      fi
      ;;
    8)
      echo "[자동 연속 실행] 입고 -> flip_zone -> (뒷면 뒤집기) -> 진열대(tier_1/2/3) 순차 정리 시작"
      read -r -p "파지 순서 지정 (엔터=자동 최상단 순, 예: drink,pepero,postick): " MANUAL_ORDER || MANUAL_ORDER=""
      rm -f /tmp/sodreal_tier_counts.json
      for iter_idx in $(seq 1 10); do
        echo ""
        echo "=== [다중 객체 루프 ${iter_idx}/10] 1) 전체 스캔 (scan_inbound_pose) ==="
        run_action "scan_inbound_pose"

        TARGET_JSON=$(MANUAL_ORDER="$MANUAL_ORDER" ITER_IDX="$iter_idx" python3 - <<'PYEOF'
import json, os, sys, urllib.request
from pathlib import Path
meta = None
p = Path("/home/ms-04/store_ws/data/scans/latest_world3d_meta.json")
if p.is_file():
    meta = json.loads(p.read_text(encoding="utf-8"))
else:
    try:
        meta = json.loads(urllib.request.urlopen("http://127.0.0.1:8080/api/world3d", timeout=2).read())
    except Exception:
        pass
inb = [
    o for o in (meta or {}).get("objects", [])
    if isinstance(o.get("center"), (list, tuple)) and len(o["center"]) >= 3
    and 36.1 <= float(o["center"][0]) <= 425.7
    and -631.4 <= float(o["center"][1]) <= -341.3
    and (float(o["center"][0]) ** 2 + float(o["center"][1]) ** 2) ** 0.5 <= 745.0
]
if not inb:
    print("EMPTY")
else:
    ranked = sorted(inb, key=lambda o: (int(o.get("depth_layer", 0)), float(o["center"][2])), reverse=True)
    print("[3각 스캔 입고박스 탐지 목록 (높은 순)]", file=sys.stderr)
    for idx_o, o in enumerate(ranked, 1):
        oc = o["center"]
        print(
            f"  {idx_o}. {o.get('label')} | layer={o.get('depth_layer', 0)} | "
            f"XYZ=({oc[0]:.1f}, {oc[1]:.1f}, {oc[2]:.1f})",
            file=sys.stderr,
        )
    top = ranked[0]
    order_raw = [s.strip().lower() for s in os.environ.get("MANUAL_ORDER", "").split(",") if s.strip()]
    if order_raw:
        iter_i = max(1, int(os.environ.get("ITER_IDX", "1")))
        want = order_raw[(iter_i - 1) % len(order_raw)]
        matched = [o for o in ranked if want in str(o.get("label", "")).lower()]
        if matched:
            top = matched[0]
            print(f"[수동 순서 적용] '{want}' -> {top.get('label')}", file=sys.stderr)
    c = top["center"]
    print(
        f"[선정 최상단 타겟] {top.get('label')} | layer={top.get('depth_layer', 0)} | "
        f"XYZ=({c[0]:.1f}, {c[1]:.1f}, {c[2]:.1f})",
        file=sys.stderr,
    )
    Path("/tmp/sodreal_closeup_target.json").write_text(
        json.dumps({"label": str(top.get("label", "")), "x": float(c[0]), "y": float(c[1]), "z": float(c[2])}),
        encoding="utf-8",
    )
    print(f"{{action_type: 'closeup_inbound_pose', target_pose: [{round(float(c[0]),1)}, {round(float(c[1]),1)}, {round(float(c[2]),1)}, 0.0]}}")
PYEOF
        )
        if [[ "$TARGET_JSON" == "EMPTY" || -z "$TARGET_JSON" ]]; then
          echo "[완료] 입고박스에 남은 객체가 없습니다. 연속 정리를 종료합니다."
          break
        fi

        echo "=== [다중 객체 루프 ${iter_idx}/10] 2) 타겟 5각 근접 스캔: $TARGET_JSON ==="
        ros2 action send_goal /store/execute_robot_task store_interfaces/action/ExecuteRobotTask "$TARGET_JSON" --feedback || {
          echo "[중단] 근접 5각 스캔 실패로 연속 실행을 중단합니다."
          break
        }
        sleep 0.5

        echo "=== [다중 객체 루프 ${iter_idx}/10] 3) 고밀도 3D 파지 계획 및 실행 ==="
        GOAL_YAML=$(_build_inbound_move_goal) || { echo "$GOAL_YAML"; break; }
        if [ "$GOAL_YAML" = "SKIP_RESCAN" ]; then
          echo "[재스캔] 정밀 스캔 후 타겟 물품이 90mm 이내에서 소실되어 이번 라운드를 건너뛰고 재스캔합니다."
          continue
        fi
        echo "[자동 파지] $GOAL_YAML"
        APP_VEC=$(cat /tmp/sodreal_approach_vec.json 2>/dev/null || echo "[0.0, 0.0, -1.0]")
        ros2 topic pub --once /store/grasp_approach_vec std_msgs/msg/Float64MultiArray "{data: ${APP_VEC}}" >/dev/null 2>&1 || true
        sleep 0.05
        OUT_LOG=$(ros2 action send_goal /store/execute_robot_task store_interfaces/action/ExecuteRobotTask "$GOAL_YAML" --feedback 2>&1 | tee /dev/tty)
        if ! echo "$OUT_LOG" | grep -qi "success: true"; then
          echo "[중단] 파지 실패(success != true)로 연속 실행을 안전 중단합니다."
          break
        fi

        # 4) flip_zone 뒷면 뒤집기(reorient) -> 5) 진열대(tier_1/2/3) 배치 -> 6) 정렬(align)
        DISPLAY_STEPS=$(python3 - <<'PYEOF'
import json, yaml
from pathlib import Path

pm = json.loads(Path("/tmp/sodreal_place_meta.json").read_text(encoding="utf-8"))
cat = str(pm.get("exec_label", "pepero_almond_front"))
is_back = bool(pm.get("is_back", False))

z_cfg = yaml.safe_load(Path("/home/ms-04/store_ws/config/workspace_zones.yaml").read_text(encoding="utf-8"))
zones = z_cfg.get("zones", {})
fz = [round(float(v), 1) for v in zones.get("flip_zone", [275.1, 0.1, 15.0, 0.0])[:4]]
tiers = zones.get("display_tiers", {})

cnt_p = Path("/tmp/sodreal_tier_counts.json")
counts = json.loads(cnt_p.read_text(encoding="utf-8")) if cnt_p.is_file() else {"tier_1": 0, "tier_2": 0, "tier_3": 0}

if "postick" in cat.lower():
    tier_key = "tier_1"
elif "drink" in cat.lower():
    tier_key = "tier_2"
else:
    tier_key = "tier_3"

slots = tiers.get(tier_key, [])
idx = int(counts.get(tier_key, 0))
if not slots:
    raise SystemExit(f"ERR: {tier_key} 슬롯 설정이 없습니다.")
slot_pose = [round(float(v), 1) for v in slots[idx % len(slots)][:4]]
counts[tier_key] = idx + 1
cnt_p.write_text(json.dumps(counts), encoding="utf-8")

steps = []
fz_pick = fz if tier_key != "tier_3" else [fz[0], fz[1], round(fz[2] - 15.0, 1), fz[3]]
steps.append(f"{{action_type: 'pick_place', product_category: '{cat}', target_pose: {fz_pick}, dest_pose: {slot_pose}}}")
if tier_key == "tier_2":
    steps.append(f"{{action_type: 'align_drink', product_category: 'drink_lying', target_pose: {slot_pose}, dest_pose: {slot_pose}}}")
elif tier_key == "tier_3":
    pep_obs = [slot_pose[0], round(slot_pose[1] + 30.0, 1), slot_pose[2], slot_pose[3]]
    steps.append(f"{{action_type: 'align_pepero', product_category: 'pepero_almond_front', target_pose: {pep_obs}, dest_pose: {slot_pose}}}")

for s in steps:
    print(s)
PYEOF
        ) || { echo "$DISPLAY_STEPS"; break; }

        while IFS= read -r step_goal; do
          [[ -z "$step_goal" ]] && continue
          echo "=== [다중 객체 루프 ${iter_idx}/10] 진열 후속 실행: $step_goal ==="
          STEP_LOG=$(ros2 action send_goal /store/execute_robot_task store_interfaces/action/ExecuteRobotTask "$step_goal" --feedback 2>&1 | tee /dev/tty)
          if ! echo "$STEP_LOG" | grep -qi "success: true"; then
            echo "[중단] 진열/뒤집기 실패로 연속 실행을 안전 중단합니다."
            break 2
          fi
        done <<< "$DISPLAY_STEPS"
        sleep 0.5
      done
      ;;
    0) run_action "home" ;;
    r|R)
      ros2 topic pub --once /store/emergency_stop std_msgs/msg/Bool "{data: false}"
      echo "[OK] 비상 정지 해제 신호 전송 완료"
      ;;
    q|Q) break ;;
    *) echo "잘못된 입력입니다." ;;
  esac
done
