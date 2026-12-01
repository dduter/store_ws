# 24h Unmanned Store Cobot (`store_ws`)

24시 무인편의점 물류·매장 관리 협동로봇 프로젝트 (Doosan M0609 + OnRobot RG2 + RealSense D435i, ROS 2 Jazzy)

## Current Integration Status & Handoff (AI / Final Merge Guide)

> **기준 시점**: `2026-12-01` (`main` @ `182a771`) — **로봇 제어 파트는 아직 미완료 상태이며, 추가 업데이트 취합 및 실물 검증이 남아 있습니다.**

### 1. 파트별 진행 현황
- **LLM · 음성 · TTS (`store_llm_agent`, `store_web_ui`) — [완료 / 검증됨]**
  - `origin/LLM` 기능 통합 완료: `SpeechTTS`(`enable_tts`, 비동기 TTS 출력), `담배` 명칭 및 `갑` 단위 파싱, 수량 `0` 주문 철회(`active_items`), `openWakeWord` 버퍼 리셋 및 캡처 후 쿨다운.
  - 로봇·비전 연동 로직 통합 완료: 세운 음료 `flip_zone` 경유(`staged_drink`), `closeup_inspect` 루프, `align_tier_2_drink` / `align_tier_3_pepero`, `EMPLOYEE` 모드 `"정리"`/`"입고"` 인텐트 보정.
- **비전 (`store_vision`) — [완료 / 가상 검증됨]**
  - D435i 기본 스트림 `1280x720@30fps`, VLM 검은 스티커/테이프 오염 프롬프트 반영.
  - 다중 프레임(최소 1초, `contam_window_sec`, `contam_min_hits`) 오염 탐지와 OCR(`ThreadPoolExecutor`) 병렬 실행 + 오염 최우선 판정(`MarkerContaminated`) 구현.
  - `closeup` / `closeup:<cls>` 근접 재스캔(`_handle_closeup_scan`), `fresh_scan` 프레임 동기화(`_color_seq`, `_frame_ready`), 360° 방향성 파지(`normalize_rz_360_deg`, `directed=True`) 통합 완료.
- **로봇 제어 (`store_robot_control`, `config/`, `store_bringup`) — [진행 중 / 실물 미검증]**
  - `yong` 브랜치(`dfb1df8`)의 1차 캘리브레이션·모션(`j6 ±170°`, `predict_linear_joints`, `lay_waypoints`, `align_drink`/`align_pepero`, `closeup_inspect`, `scan_pose` 저속 이동, `tier_1/2/3` 실측 좌표)까지 `main`에 취합됨.
  - **남은 작업**: 로봇 제어 파트의 추가 수정분 최종 취합 및 실물 하드웨어(Doosan M0609 + RG2 + D435i) 검증 미완료.

### 2. 현재 검증 상태 (`main` @ `182a771`)
- `pytest` (4개 패키지 전체: `store_robot_control`, `store_vision`, `store_llm_agent`, `store_web_ui`): **598 passed**
- `colcon build --symlink-install`: **7 packages finished**
- 가상 환경 스모크 테스트 (`ROS_DOMAIN_ID=99`, `use_mock_robot:=true`, `enable_realsense_mock:=true`, `enable_orchestrator:=true`): 노드 기동, `/store/scan_workspace`, `CUSTOMER` 권한 차단(`담배`/`inspect`), `EMPLOYEE` 전환 → `scan_pose` → `home` 정상 동작 확인.

### 3. 향후 로봇 제어 최종 취합 시 AI 주의사항 (절대 덮어쓰기 금지)
로봇 제어 브랜치/커밋을 추가로 `main`에 병합할 때 아래 4개 파일은 양쪽 고유 변경이 공존하므로 **반드시 수동 병합으로 둘 다 보존**해야 합니다.
1. `src/store_vision/store_vision/nodes/perception_node.py`
   - 유지 대상(로컬): `_color_frames`, `contam_window_sec`, `contam_min_hits`, `_collect_contam_frames()`, `_inspect_products()` 내 다중 프레임 오염 + OCR 병렬 + 오염 우선 확정 로직, `hasattr(logger, 'info')` 가드.
   - 병합 대상(로봇/비전): `_color_seq`, `_frame_ready`, `_handle_closeup_scan()`, `fresh_scan`, 360° 방향성 파지.
2. `src/store_llm_agent/store_llm_agent/nodes/orchestrator.py`
   - 유지 대상(LLM): `enable_tts` 파라미터 및 `self._tts.speak_async(trace.message)`.
   - 병합 대상(로봇): `enable_closeup_inspect`, `inbound_flip_zone_trial`, `employee_timeout_sec`, 수동 조끼 토글, `rclpy.try_shutdown()`.
3. `src/store_llm_agent/store_llm_agent/core/pipeline_engine.py`
   - 유지 대상(LLM): `handle_command()` 내 수량 `0` 주문 철회(`active_items`).
   - 병합 대상(로봇): `staged_drink`, `_run_closeup_reinspect()`, `_align_tier_2_drink()`, `_align_tier_3_pepero()`.
4. `config/products_catalog.yaml`
   - 유지 대상(LLM): `ciga` / `cigarette_mock`의 `"담배"` 명칭.
   - 병합 대상(로봇): 실측 파지·오프셋·이동 높이 파라미터(`postick` `pick_transit_z_mm: 310.0` 등).

### 4. 실물 로봇 테스트 시 필수 확인 체크리스트
- **실측 좌표·오프셋 검증**: `config/workspace_zones.yaml`(`tier_1/2/3`, `disposal z_min_mm: -150.0`, `j6 ±170°`) 및 `executor_node.py`(`_closeup_inspect`의 `gx=32.75, gy=78.03, gz=-216.29`, 입고/3단 보정치)가 실제 하드웨어 배치와 일치하는지 확인.
- **실기 시나리오**: `inbound`(세운 주스 `flip_zone` 눕히기 → `tier_2` + `align_drink`, 3단 빼빼로 `align_pepero`, 포스틱 `310mm` 이동) → `inspect`(다중 프레임 오염 우선 판정 + `closeup_inspect` 선반 간섭 여부) → `order`(TTS 발화 + 마이크 ALSA 비간섭).
- 상세 작업 이력은 `WORKLOG.md`를 참조하세요.

---

## Workspace Structure
- `config/`: 중앙 YAML 설정 (`workspace_zones.yaml`, `products_catalog.yaml`, `control_params.yaml`), OWL 2 RL 온톨로지 (`ontology/store_ontology.ttl`), Eye-in-Hand 캘리브레이션 (`calibration/T_gripper2camera.npy`)
- `src/store_interfaces/`: 공용 ROS 2 인터페이스 계약 (`.msg` 3종, `.srv` 2종, `ExecuteRobotTask.action`)
- `src/store_llm_agent/`: 음성(STT) · OWL 2 RL 온톨로지 · `STOREPLAN` 판단 에이전트 패키지
  - `core/`: ROS 2 비의존 순수 Python 파서·온톨로지 추론·Task Formalizer·Symbolic BFS 플래너 (`pytest` 단독 실행)
  - `nodes/`: `voice_node`, `orchestrator`
- `src/store_robot_control/`: 로봇 제어 패키지
  - `core/`: ROS 2 비의존 순수 Python 안전·파지·재정렬·블랙박스 모듈 (`pytest` 단독 실행)
  - `hardware/`: Doosan M0609 (`dsr_interface.py`) · OnRobot RG2 (`rg2_gripper.py`) 어댑터
  - `nodes/`: `mock_robot`, `executor_node`, `remote_node`, `teach_zones`, `robot_demo`
- `src/store_bringup/`: 통합 런치 (`mock_robot.launch.py`, `executor.launch.py`, `store_bot.launch.py`)

## Build & Test (Underlay: `ws_dsr` + Overlay: `store_ws`)
> **Underlay 안내**: `ws_dsr`은 실물 하드웨어 제어용 공식 ROS 2 드라이버(`doosan-robot2`, `onrobot-ros2`, `rg2`)가 빌드된 기반 워크스페이스 예시입니다.  
> - **실물 로봇(`executor_node`) 실행 시**: 두산/OnRobot 드라이버가 설치된 워크스페이스(`ws_dsr` 등 실물 PC의 해당 경로)를 먼저 `source`하세요.  
> - **LLM · Mock 로봇 단독 빌드/테스트 시**: 실물 드라이버를 쓰지 않으므로 `ws_dsr` Underlay 없이 `/opt/ros/jazzy/setup.bash`와 `store_ws/.venv`만으로 독립 실행할 수 있습니다.

```bash
cd ~/store_ws
source /opt/ros/jazzy/setup.bash
# 실물 로봇 드라이버 연동 시에만 Underlay source (예: ~/ws_cobot_pjt/ws_dsr/install/setup.bash)
source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
colcon build --symlink-install
source ~/store_ws/install/local_setup.bash

# 순수 Python 계획·안전 테스트와 ROS 2 드라이런·원격 노드 단위 테스트
pytest -v src/store_robot_control/tests
```

## Quick Run
```bash
# 1) 가상 로봇 Action 서버 (LLM / UI 비점유 연동 테스트용)
ros2 launch store_bringup mock_robot.launch.py

# 2) 실물 로봇 실행기 (안전 기본값 dry_run:=true)
ros2 launch store_bringup executor.launch.py dry_run:=true

# 3) 실물 로봇 저속 실행 (자동 모드 robot_mode=1 전환 후)
ros2 launch store_bringup executor.launch.py dry_run:=false velocity:=20.0 acceleration:=20.0

# 4) 직접 교시 좌표 기록 (수동 모드 robot_mode=0에서 실행)
ros2 run store_robot_control teach_zones

# 5) 원격 조작 노드 (안전 기본값 dry_run:=true) 및 입력 클라이언트
REMOTE_ADMIN_KEY=my-secret ros2 launch store_bringup remote.launch.py dry_run:=true
ros2 run store_robot_control hand_client --mode keyboard
```

## 통합 런치와 시나리오 검증

```bash
# 모의 로봇과 전체 시나리오. 각각 별도 터미널에서 실행
ros2 launch store_bringup store_bot.launch.py
ros2 run store_robot_control robot_demo --suite all --log-dir data/logs

# 실행기 드라이런에서 비상 정지와 home 복구 확인
ros2 launch store_bringup store_bot.launch.py use_mock_robot:=false dry_run:=true step_delay_sec:=0.15
ros2 run store_robot_control robot_demo --suite estop

# 실물 저속 실행기와 원격 노드
REMOTE_ADMIN_KEY=my-secret ros2 launch store_bringup store_bot.launch.py \
  use_mock_robot:=false dry_run:=false enable_remote:=true velocity:=20.0 acceleration:=20.0 \
  check_grip_detection:=true apply_grasp_depth_offset:=true
```

- 실행기가 지원하는 작업은 `home`, `scan_pose`, `pick_place`, `move_to_buffer`, `restore_from_buffer`, `reorient`입니다.
- 소매 상품의 기본 재정렬 방식인 `gentle_flip`은 상품을 들어 올린 뒤 J5만 기본 40° 기울여 놓고, 원래 관절 자세를 복원한 다음 수직으로 후퇴합니다. 기울기와 상승 여유는 `control_params.yaml`의 `reorient`에서 설정합니다. J5 이동 속도와 가속도는 일반 동작 설정과 저속 설정의 작은 값을 사용합니다.
- `robot_demo`는 `safety`, `motion`, `estop`을 개별 실행하거나 `all`에서 이 순서로 실행합니다. 비상 정지 검증은 `CANCELED`와 상태 `ERROR`를 확인한 뒤 정지를 해제하고 `home`으로 복귀합니다. `--log-dir`을 지정하면 해당 실행의 블랙박스 기록을 표시합니다.
- 실물 시험 시 `--target-pose X Y Z RZ`와 `--dest-pose X Y Z RZ`로 교시한 테이블 좌표를 전달할 수 있습니다. 테이블 A에 종이상자 하나를 놓고 테이블 B와 첫 번째 버퍼를 비워 둡니다. 데모는 스캔 후 홈으로 돌아와 파지 시험을 시작합니다. 실물 데모는 A에서 B로 옮긴 시험 물품을 다음 버퍼 시험 전에 A로 돌려놓습니다. `--yes`는 실물 실행 확인을 생략합니다.
- `--config-dir`으로 런치와 같은 설정 디렉터리를 지정할 수 있으며 `--timeout-sec`의 기본값은 60초입니다. 워크스페이스 환경을 불러온 뒤 `./scripts/run_robot_demo.py`로도 실행할 수 있습니다.

## Team Interface Conventions
- **좌표 단위**: 모든 3D/4D 좌표는 **`mm` + `deg`** (Robot Base Frame)
- **버퍼 키**: `config/workspace_zones.yaml` → `zones.buffer_slots`
- **`ExecuteRobotTask.product_category`**:
  - 확정 매장 상품 3종(각 3개씩 총 9개 실물): `snack_bag` (봉지과자: 포스틱×3), `paper_box` (종이상자: 아몬드 빼빼로×3), `bottle` (병음료×3) *(레거시 `candy_chocolate` 호환 유지)*
  - 특수 작업용: `ciga` / `cigarette_mock` (모형 담배 — 원격 제어 전용, 일반 폐기 투입은 `pick_place`로 폐기통 좌표 전달)
  - `grasp_width_mm` / `grasp_force_n`은 `0.0` 전달 시 로봇 파트가 자동 계산
- **토픽 / 서비스 / 액션**:
  - Action: `/store/execute_robot_task` (`store_interfaces/action/ExecuteRobotTask`)
  - Topics: `/store/emergency_stop` (`std_msgs/Bool`), `/store/mode/remote_override` (`std_msgs/Bool`), `/store/node_health` (`store_interfaces/msg/NodeHealth`)
  - Service: `/store/verify_remote_key` (`store_interfaces/srv/VerifyRemoteKey`)

---

## LLM · Ontology 파트 취합(Merge) 시 유의사항 (`LLM` → `main`)

1. **설정 파일 병합 시 유지 필수 항목**
   - `config/products_catalog.yaml`:
     - `products.drink.name`은 `"토마토주스"` 정식명 유지 (`"병음료"`, `"음료"`, `"음료수"`, `"토마토 주스"`, `"drink_standing"`, `"drink_lying"`은 `aliases`로 유지).
     - 실측 치수(`pepero_almond`: `88×162×23 mm`, `postick`: `180×235×57 mm`, `drink`: `63×208 mm`) 및 `categories.product_back` (`3.0N / 84mm` 폴백) 보존.
   - `config/workspace_zones.yaml`:
     - `zones.flip_zone: [275.1, 0.1, 15.0, 0.0]` 유지 필수 (`orchestrator`가 자동 로드해 `reorient` 전 경유).
     - 실기 `scan_pose` 화각 내에 `inbound_box`·`display_area`·`flip_zone`·`buffer_slots`가 모두 포함되는지 확인 필요.

2. **Python 의존성 및 `.env` 환경변수**
   - `requirements.txt`에 `rdflib>=7.0`, `owlrl>=7.0`, `faster-whisper>=1.1`가 추가되었습니다. ROS 2 `rclpy`와 함께 쓰려면 `--system-site-packages` 옵션으로 venv를 생성하거나 시스템 Python 환경에 설치하세요.
   - 워크스페이스 루트 `.env`에 `OPENAI_API_KEY`가 필요합니다. `STT_BACKEND`는 기본 `openai` (`whisper-1`)로 확정되어 있으며, 오프라인 로컬 인식이 필요할 때만 `STT_BACKEND=local` (`faster-whisper`)로 전환할 수 있습니다.

3. **파트 간 ROS 2 연동 규약 확인**
   - **`action_timeout_sec`**: 실기 장동작 대응을 위해 `orchestrator` 기본값을 `90.0`초로 상향했습니다.
   - **정면 스캔(`scan_front_pose`)**: `inspect` 중 진열대에 음료가 감지되면 `scan_front_pose` → `ScanWorkspace(zone="shelf_front", run_vlm_inspection=True)`를 추가 호출합니다. 미교시 상태로 로봇이 `INVALID_ACTION`을 반환해도 안전하게 스킵하고 상단 스캔 결과로 계속 진행합니다.
   - **입고 vs 검수 VLM 분리**: `inbound` 단계에서는 `run_vlm_inspection=false`로 즉시 진열하고, 진열 완료 후 이어지는 `inspect` 단계에서 `run_vlm_inspection=true`로 일괄 검수·폐기합니다.
   - **`drink_standing` 비접촉 회전(`camera_orbit_scan`)**: 반드시 `flip_zone` 이동 후 `reorient`를 호출하며, `reorient` 직후에는 로봇이 90° 측면을 바라보므로 `scan_pose` 이동 없이 현재 화면으로 바로 `ScanWorkspace`를 호출합니다(최대 2회 허용 후 폐기).
   - **`/store/vision/vest_detected`**: `{"vest_detected": bool, "max_conf": float}`와 `{"detected": bool, "confidence"|"conf": float}` JSON 포맷을 모두 지원합니다(연속 5프레임 `>=0.7` 시 `EMPLOYEE` 전환).
   - **원격 인증(`REMOTE`) 경계**: `"담배 하나 줘"` 요청 시 LLM은 0스텝 차단 후 `REMOTE_AUTH_REQUIRED`만 발행하며, 이후 `/store/mode/remote_override=True` 구간의 원격 제어는 웹 UI·로봇·비전 측에서 처리합니다.

---

## LLM · Ontology 파트 구현 기술 상세 (`store_llm_agent`)

1. **음성 인식 (`core/voice_stt.py`)**
   - 기본 백엔드는 OpenAI `whisper-1` (`STT_BACKEND=openai`)이며, 매장 도메인 한국어 프롬프트(`DEFAULT_STT_PROMPT`)를 적용해 1~2초대 응답으로 동작합니다. 필요 시 `STT_BACKEND=local`로 로컬 `faster-whisper`(`vad_filter=True`, `beam_size=1`) 전환도 지원합니다.

2. **3-에이전트 계층형 판단 파이프라인 (`OntoPlan` + `STOREPLAN`)**
   - **1차 파서 (`core/llm_parser.py`)**: OpenAI Structured Output(`OrderConditions`)으로 의도(`order`, `query_stock`, `inspect`, `dispose`, `inbound`, `remote`, `clarify`) 및 속성 슬롯 추출, 모호·미매칭 발화 시 로봇 동작 0스텝 정지 후 확인질문(`clarify`) 및 연속 대화 맥락 처리.
   - **지식 탐색 에이전트 (`core/scene_explorer.py`)**: `TaskFormalizer` 호출 전 SPARQL/OWL Ask 툴로 판매 가능 품목·폐기 후보·뒷면 품목·컨테이너·대체품을 조회해 근거 요약 생성.
   - **2차 정규화 (`core/task_formalizer.py`)**: 현재 `WorldState`와 온톨로지 근거를 바탕으로 `Subgoal` 시퀀스(`in_container`, `on_tier_slot`, `front_facing`, `unblock_layer`, `buffer_empty`) 생성 및 Schema Sanitizer 검증.
   - **기호 계획기 (`core/symbolic_planner.py`, `core/action_domain.py`)**: 불변 `WorldState` 위에서 Precondition/Effect 기반 최단 경로 BFS 탐색 수행 및 `RobotActionStep`(mm + deg)으로 그라운딩.

3. **OWL 2 RL 온톨로지 추론 & 부분관측 메모리 (`core/kg_manager.py`, `config/ontology/store_ontology.ttl`)**
   - **OWL 2 RL 전방 추론(`rdflib` + `owlrl`)**: `propertyChainAxiom`(브랜드·맛·색상 상속), `inverseOf`(`blocks ↔ blockedBy`), `Restriction` 기반 자동 분류(`DisposalCandidate`, `NeedsReorientProduct`, `RemoteRestrictedProduct`).
   - **부분관측(Partial Observability) 병합**: `sync_from_scan(..., observed_zone=...)`로 시야 구역(`inbound`, `inspect`, `shelf_front`)만 갱신하고 시야 밖 구역 상태는 보존. 스캔마다 바뀌는 `det_{idx}` ID는 Base 3D 좌표 근접도(`shelf_front` 표면 오프셋 `dxy<=85mm, dz<=125mm`)로 매칭하고 기존 상단 파지 좌표를 유지하며, `apply_robot_move()`로 로봇 이동 직후 메모리 즉시 동기화.

4. **매장 운영 · 안전 규약 (`core/pipeline_engine.py`, `core/mode_fsm.py`)**
   - **선(先) 전체 진열 → 후(後) 일괄 검수**: `inbound` 완료 후 자동으로 `inspect`를 이어 실행해 불량품만 폐기.
   - **부분 품절 선확인 (`partial_stock`)**: 일부 수량만 준비 가능하고 매대에 미확인 뒷면·2층 상품이 남아있지 않을 때, 결제통 이동 전 먼저 수락 여부를 확인질문하고 조건부 재파싱(`"농심꺼라도 줘"`)·취소 지원.
   - **물리 안전 제약**: 고지대(`Z > 200mm`) 직접 `reorient` 차단 및 버퍼 하강/LIFO 복원·`flip_zone` 경유, `vest` 클래스 자동 필터링, 비상정지(`/store/emergency_stop`) 시 진행 중 Goal 즉시 Cancel.

5. **CLI 벤치마크 & 검증 (`scripts/benchmark_storeplan.py`, `core/sim_world.py`)**
   - 가상 매장(`SimWorld`) 기반 단위 테스트(`pytest src/store_llm_agent/tests` **51 passed, 2 skipped**) 및 9개 풀 시연(`--demo`, `demo_9_full`: 입고 → 3단 진열·일괄 검수 → FEFO 판매 → 품절 안내) 오프라인/라이브 PASS.
   ```bash
   PYTHONPATH=src/store_llm_agent .venv/bin/python -m pytest src/store_llm_agent/tests -q
   .venv/bin/python scripts/benchmark_storeplan.py --demo --mode live
   ```
