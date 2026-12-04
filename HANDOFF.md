# Project Handoff & Context Recovery Guide (`store_ws`)

> **작성 시점**: `2026-12-04 10:51 KST`  
> **Git 기준**: `main` @ `c525e2c` (`Merge remote-tracking branch 'origin/main'`) + **워킹 트리에 미커밋 변경 다수 존재**  
> **목적**: Google 계정 전환 또는 새 대화 시작 시, AI 에이전트가 프로젝트의 전체 구조·최신 수정사항·파일 현황·남은 TODO를 누락 없이 파악하고 즉시 작업을 이어갈 수 있도록 안내하는 진입점 문서입니다.

---

## 1. 새 세션 시작 시 문서 읽기 순서

1. **[HANDOFF.md](HANDOFF.md)** *(이 파일)* — 최신 상태(`2026-12-04 10:51`), 미커밋 변경/이동 파일, 필독 파일 맵, 남은 TODO 확인
2. **[README.md](README.md)** — 전체 프로젝트 개요, `2026-12-01` 기준 통합/병합 주의사항, 기본 실행법
3. **[APPLIED_TECH_SUMMARY.md](APPLIED_TECH_SUMMARY.md)** — 프로젝트에 적용된 핵심 기술 요약
4. **[WORKLOG.md](WORKLOG.md)** *(약 370KB 이상으로 매우 크므로 전체 읽기 대신 마지막 250~350줄 위주 확인)* — 최근 디버깅 이력, 파라미터 조정 근거, 테스트 결과 확인

> **주의**: [README.md](README.md)는 `2026-12-01` (`182a771`) 기준입니다. `2026-12-01` 이후 실물 3D 비전 스캔(`World3DModel`, `grasp_3d`), 근접 3각 스캔, `sodreal` E2E 테스트(`scripts/scan3d_test.sh`), 실시간 경계 감시 전환, Web UI 분리, `executor_node.py` 실물 튜닝이 대폭 진행되었으므로 반드시 `WORKLOG.md` 하단과 아래 파일 맵을 기준으로 현재 코드를 읽으세요.

---

## 2. 현재 Git 워킹 트리 및 파일 현황 (`2026-12-04 10:51` 기준)

현재 `main` (`c525e2c`) 위에 커밋되지 않은 수정·추가·백업 이동 파일들이 있습니다. **절대 임의로 `git checkout` / `git reset` 하지 마세요.**

### 수정된 파일 (`M`)
- 로그/설정: `WORKLOG.md`, `config/control_params.yaml`, `config/products_catalog.yaml`, `config/workspace_zones.yaml`
- 비전/도커: `docker/vision_ws/store_yolo_docker/store_yolo_docker/yolo_docker_node.py`, `src/store_vision/store_vision/core/coordinate_math.py`, `src/store_vision/store_vision/core/depth_layer.py`, `src/store_vision/store_vision/core/feature_pose.py`, `src/store_vision/store_vision/nodes/perception_node.py`, `src/store_vision/tests/test_vision_core.py`
- 로봇 제어: `src/store_robot_control/store_robot_control/hardware/dsr_interface.py`, `src/store_robot_control/store_robot_control/nodes/executor_node.py`, `src/store_robot_control/store_robot_control/nodes/mock_robot.py`, `src/store_robot_control/tests/test_executor_dry_run.py`, `src/store_robot_control/tests/test_grasp_planner.py`
- 웹 UI: `src/store_web_ui/store_web_ui/core/state_store.py`, `server.py`, `web_ui_node.py`, `static/app.js`, `static/index.html`, `static/style.css`, `tests/test_web_ui.py`

### 새로 추가된 주요 파일 및 폴더 (`??`)
- 문서/핸드오프: `HANDOFF.md`, `APPLIED_TECH_SUMMARY.md`
- 미사용 파일 백업(`backup_unused/`): `sam2.1_b.pt` (155MB) 및 레거시 단독 스크립트 6종(`backup_unused/scripts/`로 이동)
- 모델/참조 이미지/스캔 데이터: `config/weights/checkpoint-rs.tar`, `config/ref_images/pepero_almond_back/`, `config/ref_images/postick_back/`, `data/scans/`
- 비전 3D/파지: `src/store_vision/store_vision/core/world_3d.py`, `src/store_vision/store_vision/core/grasp_3d.py`, `src/store_vision/tests/test_world_3d.py`, `src/store_vision/tests/test_grasp_3d.py`
- 실물 테스트/도구 스크립트: `scripts/scan3d_test.sh`, `scripts/preview_grasp_3d.py`, `scripts/preview_scan_poses.py`, `scripts/vision_monitor.py`, `scripts/capture_ref_back.py`
- GraspNet 도커: `docker/Dockerfile.graspnet`, `docker/docker-compose.graspnet.yaml`, `docker/graspnet_server.py`

### `backup_unused/scripts/`로 이동되어 Git 상 `D` 표시된 레거시 스크립트 (6종)
- `scripts/mobile_ocr_test.py`, `scripts/test_ocr_expiry.py`, `scripts/view_d435i_yolo.py`, `scripts/view_vest_ros.py`, `scripts/view_vest_topic.py`, `scripts/view_vest_webcam.py`
  - 삭제가 아니라 `backup_unused/scripts/`에 보관되어 있으므로 필요 시 복구 가능합니다.

---

## 3. 패키지·디렉토리별 필독 파일 맵

새 세션에서 코드 전체를 파악할 때 아래 핵심 파일들을 우선 확인하세요.

### A. 설정 및 데이터 (`config/`)
- `config/workspace_zones.yaml` — 작업 영역(`inbound_box`, `flip_zone`, `tier_1/2/3`, `disposal`, `scan_pose` 등) 실측 좌표 및 조인트 한계
- `config/products_catalog.yaml` — 상품 카탈로그(`drink`, `pepero_almond`, `postick`, `ciga` 등) 파지/오프셋/높이/파지력(`pepero_almond.pick_grasp_force_n: 5.0` 등) 파라미터
- `config/control_params.yaml` — 로봇 속도·가속도·힘제어·재정렬(`reorient`) 파라미터
- `config/ontology/store_ontology.ttl` — OWL 2 RL 매장 온톨로지
- `config/calibration/T_gripper2camera.npy` — Eye-in-Hand 캘리브레이션 행렬

### B. 공용 ROS 2 인터페이스 (`src/store_interfaces/`)
- `msg/`: `ContainerPose.msg`, `DetectedProduct.msg`, `NodeHealth.msg`
- `srv/`: `ScanWorkspace.srv`, `VerifyRemoteKey.srv`
- `action/`: `ExecuteRobotTask.action`

### C. 비전 및 3D 월드 모델 (`src/store_vision/`)
- `store_vision/nodes/perception_node.py` — YOLO/VLM/OCR/오염 탐지, 다각 스캔(`_handle_multiview_scan`, 실기 최신 YOLO + `<=150ms` 깊이 프레임 동기화), 근접 재스캔(`_handle_closeup_scan`)
- `store_vision/core/world_3d.py` — `World3DModel` (다각 스캔 클러스터 병합, `<=45mm` 이종 라벨 중복 객체 병합)
- `store_vision/core/grasp_3d.py` — 3D 점군/형상 기반 파지점·접근 벡터 계산
- `store_vision/core/coordinate_math.py`, `depth_layer.py`, `feature_pose.py` — 3D 좌표 변환, 깊이 보정, 360° 특징점 자세 추정
- `store_vision/core/contamination_detector.py`, `expiration_ocr.py`, `vision_vlm.py` — 오염/유통기한/VLM 판정

### D. 로봇 제어 (`src/store_robot_control/`)
- `store_robot_control/nodes/executor_node.py` — 실물 실행기(`home`, `scan_pose`, `pick_place`, `move_to_buffer`, `restore_from_buffer`, `reorient`, `align_drink`/`align_pepero`, `_closeup_inbound_multiview`, `outer_dest_tilt`, `/{robot_id}/joint_states` 기반 실시간 경계 감시 `_check_live_robot_bounds`, 3D 스캔 XY 보정 분기 등 핵심 로직 집중)
- `store_robot_control/hardware/dsr_interface.py`, `rg2_gripper.py` — Doosan M0609 / OnRobot RG2 어댑터
- `store_robot_control/core/safety_guard.py`, `grasp_planner.py`, `reorient_motion.py`, `blackbox_log.py`, `teleop_math.py` — 순수 Python 안전·모션 코어
- `store_robot_control/nodes/mock_robot.py`, `remote_node.py`, `teach_zones.py`, `robot_demo.py`

### E. LLM · 음성 · 오케스트레이션 (`src/store_llm_agent/`)
- `store_llm_agent/nodes/orchestrator.py`, `voice_node.py`
- `store_llm_agent/core/pipeline_engine.py`, `llm_parser.py`, `kg_manager.py`, `symbolic_planner.py`, `task_formalizer.py`, `mode_fsm.py`, `voice_stt.py`, `voice_tts.py`

### F. 웹 UI 및 통합 런치 (`src/store_web_ui/`, `src/store_bringup/`)
- `src/store_web_ui/store_web_ui/server.py`, `web_ui_node.py`, `core/state_store.py`, `static/{index.html,app.js,style.css}`
- `src/store_bringup/launch/`: `store_bot.launch.py`, `executor.launch.py`, `mock_robot.launch.py`, `vision.launch.py`, `web_ui.launch.py`, `remote.launch.py`

### G. 실물 3D 테스트 및 도커 (`scripts/`, `docker/`)
- `scripts/scan3d_test.sh` — `sodreal` 실물 로봇·3D 비전 통합 테스트 스크립트 (`_build_inbound_move_goal()` 공용화, 507줄. 7·8번 메뉴: 입고박스 스캔 → 직교 3각 근접 스캔 → `flip_zone` 이동 → `reorient` → `tier_1/2/3` 배치 & 정렬 E2E 사이클 포함)
- `docker/graspnet_server.py`, `docker/docker-compose.graspnet.yaml`, `docker/vision_ws/store_yolo_docker/store_yolo_docker/yolo_docker_node.py`

---

## 4. 최근 진행 상황 & 현재 남은 TODO (`2026-12-04 10:51` 기준)

### 최근 완료된 주요 수정 (12/03 ~ 12/04 10:38)
- **실시간 상태 경계 감시 전환 (`executor_node.py`)**: `/{robot_id}/joint_states` 실시간 구독(`_on_joint_states`) + `_check_live_robot_bounds()` 추가(`z_min_at`, `max_radial_reach_mm`, `j6_limits` 경계 진입 시 `quick_stop()`). 실기(`not _dry_run`, `strict=False`)에서는 `_checked_pose()`의 raw goal 사전 거부를 생략하고 형식만 검사(`strict=True` 경로 유지).
- **빼빼로 파지력 완화**: `products_catalog.yaml` (`pick_grasp_force_n`) 및 `executor_node.py` (`align_pepero`) 파지력을 `10.0N -> 5.0N`으로 완화.
- **`scan3d_test.sh` 정리 및 재파지 높이 수정**: 7·8번 중복 `GOAL_YAML` 생성 블록을 `_build_inbound_move_goal()`로 통합(842줄 -> 507줄), `latest_ref_fwd.json` 타객체 SIFT 폴백 제거, `pepero` (`tier_3`) `flip_zone` 재파지 Z를 `fz[2] - 15.0 = 0.0mm`(`pz = -15.0mm`)로 보정.
- **미사용 파일 백업 정리**: `sam2.1_b.pt`와 레거시 스크립트 6종을 `backup_unused/`로 이동 백업.
- **3D 스캔 및 동기화 개선**: 근접 스캔 5각→직교 3각 단축, `outer_dest_tilt` 반경 `660->640mm`(`tier_2` 도달 허용), `world_3d.py` `<=45mm` 이종 라벨 중복 병합, `perception_node.py` 다각 스캔 프레임 동기화(`<=150ms`), 3D 스캔 시 레거시 2D XY 편차(`-9.5, -6.0 mm`) 이중 차감 제거.

### 직전 테스트 현황 (`10:38` 기준)
- `bash -n /home/ms-04/store_ws/scripts/scan3d_test.sh`: 통과
- `ROS_DOMAIN_ID=99 pytest src/store_vision/tests src/store_robot_control/tests/test_grasp_planner.py src/store_robot_control/tests/test_safety_guard.py src/store_robot_control/tests/test_executor_dry_run.py -k "not (actual_xyz or orientation_mismatch or gentle_flip or edge_pivot or back_tilt_vertical_flip_execution or camera_orbit_dry_run or [None-None-OUT_OF_REACH])" -q`: **320 passed, 18 deselected**

### 현재 남은 TODO / 확인 필요 사항
1. **실물 로봇 검증 (`sodreal` 8번 재테스트)**:
   - 입고 → `flip_zone` → 필요 시 `reorient` → 진열대 `tier_1/2/3` 전체 E2E 사이클 실물 검증
   - 빼빼로(`5.0N` 파지력, `flip_zone` 재파지 `pz=-15.0mm`), 토마토주스(`flip_zone` 투하 및 `tier_2` 바깥 틸트 적재), 포스틱 실물 파지 중심 정확도 확인
   - `World3DModel` 중복 객체(`product_back` vs `drink_front`) 1개 통합 출력 확인
2. **가상/단위 테스트 전체 정리 (선택)**:
   - 위 `-k` 필터로 제외된 레거시/모의 테스트(`18 deselected`, `OUT_OF_REACH` 전제 목업 테스트 등)의 현행화 필요 여부 점검
3. **작업 완료 후 Git 정리**:
   - 실물 검증이 마무리되면 현재 워킹 트리의 변경·추가 파일과 `backup_unused/` 정리 방안을 결정해 커밋

---

## 5. 빌드 · 테스트 · 실행 명령어

### 환경 로드 및 빌드
```bash
cd /home/ms-04/store_ws
source /opt/ros/jazzy/setup.bash
# 실물 로봇 제어 시 underlay (scan3d_test.sh 기준):
source /home/ms-04/cobot2_ws/install/setup.bash
colcon build --symlink-install
source /home/ms-04/store_ws/install/setup.bash
```

### 단위 테스트 (가상 도메인 격리)
```bash
ROS_DOMAIN_ID=99 pytest src/store_vision/tests -q
ROS_DOMAIN_ID=99 pytest src/store_robot_control/tests -q
ROS_DOMAIN_ID=99 pytest src/store_llm_agent/tests -q
ROS_DOMAIN_ID=99 pytest src/store_web_ui/tests -q
```

### 실물 로봇 · 3D 비전 테스트 (`sodreal`)
```bash
bash /home/ms-04/store_ws/scripts/scan3d_test.sh
```
- 실행 전 로봇(`192.168.1.100`) 네트워크 연결 및 RealSense D435i 연결 확인.
- 스크립트 종료 시 `cleanup` 트랩이 해당 세션에서 띄운 백그라운드 노드를 정리함.

---

## 6. 새 세션 온보딩 프롬프트 (복사용)

```text
계정 전환 후 작업을 이어서 진행하려고 합니다.
먼저 아래 순서대로 프로젝트의 현재 상태와 코드를 꼼꼼하게 읽고 파악한 뒤, 요약 보고와 함께 다음 작업을 진행할 준비가 되었는지 알려주세요.

1. 루트의 `HANDOFF.md`, `README.md`, `APPLIED_TECH_SUMMARY.md`를 읽고 전체 아키텍처와 파일 구조를 파악하세요.
2. `WORKLOG.md`의 최근 항목(마지막 250~350줄)과 `git status`를 확인해 최근 수정 사항과 미커밋 작업 맥락, 남은 TODO를 파악하세요.
3. `HANDOFF.md`의 "필독 파일 맵"에 나열된 핵심 소스 파일(`config/*.yaml`, `store_vision`, `store_robot_control`, `store_llm_agent`, `store_web_ui`, `scripts/scan3d_test.sh`)을 실제로 읽고 현재 구현 상태를 확인하세요.
4. 파악이 끝나면:
   - 현재까지 완료된 작업과 미커밋 변경사항 요약
   - 현재 남은 TODO 및 주의사항
   - 이어서 진행할 작업 확인
   순서로 보고해 주세요. 아직 파일 수정은 하지 마세요.
```
