# StoreBot (`store_ws`) 적용 기술 총정리

지금까지 구현·검증된 `store_ws` 프로젝트의 핵심 및 세부 기술을 카테고리별로 정리한 문서입니다.
현재 **실제 운영(Active)** 중인 기술과 **실험·보조 서버/프리뷰용(Experimental / Offline)** 으로 구축된 기술을 명확히 구분하여 기술했습니다.

---

## 1. 2D 비전 & 객체·상태 인식 (2D Vision & Perception)

### 1.1 객체 검출 — YOLOv8 (`ultralytics`)
- **실운영 모델 (`products_yolov8n.pt`, `vest.pt`)**:
  - Docker GPU 컨테이너([yolo_docker_node.py](file:///home/ms-04/store_ws/docker/vision_ws/store_yolo_docker/store_yolo_docker/yolo_docker_node.py))에서 CUDA(`cuda:0`)로 실시간 추론.
  - 상품 2D Bounding Box 및 클래스(`pepero_almond_front/back`, `postick_front/back`, `drink_front/back`, `drink_lying` 등) 검출 후 `/store/yolo_detections` 발행.
  - 안전 조끼 검출 모델(`vest.pt`)을 별도 로드하여 직원/고객 모드 전환(`/store/vision/vest_detected`) 및 E-Stop 트리거 지원.
- **학습·배포 자동화**: [train_yolo.py](file:///home/ms-04/store_ws/scripts/train_yolo.py)로 커스텀 데이터셋 학습 및 `config/weights/products_yolov8n.pt` 자동 배포.
- **세그멘테이션 가중치 보유 현황 (`products_yolov8s_seg.pt`, `sam2.1_b.pt`)**:
  - `config/weights/products_yolov8s_seg.pt`(YOLOv8s-seg) 및 루트의 `sam2.1_b.pt`(SAM 2.1 Base) 가중치가 워크스페이스에 보관되어 있으나, **현재 실운영 런타임에서는 추론 지연과 안정성 확보를 위해 사용하지 않음**.
  - 대신 [perception_node.py](file:///home/ms-04/store_ws/src/store_vision/store_vision/nodes/perception_node.py#L814)에서 YOLO 박스 바깥 테두리(박스 바닥 배경) 색상 대비 기반 **경량 외곽 마스크 추출 + Depth 3D 필터링**으로 대체해 실시간성을 확보.

### 1.2 특징점 매칭 & 정방향·오염 판별 — SIFT / ORB + RANSAC (OpenCV)
- **상품 회전/정방향 추정 ([feature_pose.py](file:///home/ms-04/store_ws/src/store_vision/store_vision/core/feature_pose.py))**:
  - `cv2.SIFT_create(nfeatures=800)`(폴백 `ORB_create`) + Lowe's Ratio Test + `cv2.estimateAffinePartial2D(..., method=cv2.RANSAC)`를 이용해 레퍼런스 이미지(앞면/뒷면 다중 뷰)와 ROI를 정합.
  - 이미지 상의 2D 정방향(윗방향) 벡터를 계산해 카메라/베이스 좌표계로 투영하여 360° 방향성(`forward_xy`)을 결정.
- **매직 오염 검사 ([contamination_detector.py](file:///home/ms-04/store_ws/src/store_vision/store_vision/core/contamination_detector.py))**:
  - SIFT/ORB + `cv2.findHomography(..., cv2.RANSAC, 5.0)`로 레퍼런스와 정합 후, LAB 색공간·형태학적 필터링(`_black_marker_pixel_mask`, `_filter_dense_blobs`)으로 검은 매직 낙서/오염 여부를 판별.

### 1.3 VLM & OCR 유통기한·불량 검수
- **VLM 병렬 검수 ([vision_vlm.py](file:///home/ms-04/store_ws/src/store_vision/store_vision/core/vision_vlm.py))**:
  - OpenAI GPT-4o Vision API를 `inspect_batch_parallel`로 병렬 호출해 상품 상태(파손/오염/유통기한)를 JSON 구조화 응답으로 판별.
- **로컬 OCR 전처리 및 날짜 파싱 ([expiration_ocr.py](file:///home/ms-04/store_ws/src/store_vision/store_vision/core/expiration_ocr.py))**:
  - A4 흰색 유통기한 라벨 영역 검출(`find_white_label_boxes`), `2.0x` 업스케일 전처리, `RapidOCR` (`rapidocr_onnxruntime`, 0°/90° 회전 검사)로 날짜 텍스트 추출 및 만료 여부 계산(`is_expired`).
  - VLM이 오염과 작은 글씨를 동시에 읽을 수 있도록 상품 ROI 하단에 확대된 라벨 크롭을 합성(`build_vlm_composite`).

### 1.4 실시간 비전 모니터링 & 모바일 테스트
- **라이브 대시보드 ([vision_monitor.py](file:///home/ms-04/store_ws/scripts/vision_monitor.py))**:
  - RealSense 컬러/깊이 + YOLO + SIFT 정방향(분홍색 화살표) + 그리퍼 좌우(주황색) + 3D 포인트 클라우드 투영을 실시간 표시.
  - SIFT 매칭을 백그라운드 스레드로 분리하여 OpenCV UI 깜빡임 제거.
- **모바일 웹 YOLO/VLM 테스터 ([mobile_yolo_test.py](file:///home/ms-04/store_ws/scripts/mobile_yolo_test.py))**:
  - FastAPI + WebSocket 기반 스마트폰 카메라 실시간 추론 및 사진 검수 웹 도구.

---

## 2. 3D 인식, 좌표 변환 & 다중 시점 복원 (3D Perception & Reconstruction)

### 2.1 RGB-D 카메라 & Eye-in-Hand 캘리브레이션
- **Intel RealSense D435i ([realsense_node.py](file:///home/ms-04/store_ws/src/store_vision/store_vision/nodes/realsense_node.py))**: `pyrealsense2` 기반 컬러-깊이 정렬(`aligned_depth_to_color`) 프레임 획득.
- **좌표 변환 수학 ([coordinate_math.py](file:///home/ms-04/store_ws/src/store_vision/store_vision/core/coordinate_math.py))**:
  - 카메라 내부 파라미터(`fx, fy, cx, cy`) 역투영(`pixel_to_camera_3d`) 및 캘리브레이션 행렬 `T_gripper2camera.npy` (`t=[32.8, 78.0, -216.3] mm`, 180° Z축 장착 반전 반영)를 통한 `camera_to_base_3d` 변환.
  - 접근 법선 벡터 → Doosan ZYZ 오일러 각도 변환(`approach_vec_to_zyz`), 단축/방향성 `yaw` → `raw_rz` 변환(`closing_yaw_to_inbound_raw_rz`).

### 2.2 다중 시점(5각) 3D 월드 복원 (`World3DModel`)
- **[world_3d.py](file:///home/ms-04/store_ws/src/store_vision/store_vision/core/world_3d.py)**:
  - **Voxel Downsampling (`_voxel_downsample`)**: 6mm 복셀 격자 기반 포인트 클라우드 경량화.
  - **고립 이상치 제거 (`_remove_isolated_outliers`)**: `scipy.spatial.cKDTree` 반경 이웃 탐색 기반 노이즈 점 제거.
  - **깊이 홀 보간 (`_fill_masked_depth_holes`)**: 마스크 내부의 결손 Depth 픽셀을 주변 유효 깊이로 보간.
  - **Bounded Point-to-Point ICP (`_bounded_icp`)**: 다중 시점 스캔(5각 근접 스캔 등) 정합 시 발산을 방지하는 거리 제한 ICP 정밀 정합.
  - **다중 시점 객체 융합 & 방향 기억**: 여러 뷰에서 관측된 동일 객체의 `forward_xy` 중 최고 SIFT 인라이어 수를 기록한 뷰의 정방향을 보존.

### 2.3 적층(2층) 깊이 레이어 & 3D 기하 분석
- **적층 레이어 분리 ([depth_layer.py](file:///home/ms-04/store_ws/src/store_vision/store_vision/core/depth_layer.py))**:
  - 20mm Z-step 단위로 `depth_layer`를 할당하여 1층/2층으로 쌓인 동일 상품 중 최상단 객체를 우선 선택.
- **3D 형상·자세 추정 ([grasp_3d.py](file:///home/ms-04/store_ws/src/store_vision/store_vision/core/grasp_3d.py))**:
  - **PCA 주성분 분석 (`_pca_3d`)**: 객체 3D 포인트의 장축/단축/법선 축 추출.
  - **원통 중심축 추정 (`_estimate_cylinder_centerline`)**: 누운 음료수 캔/병의 반지름(`31.5mm`)을 고려한 실제 중심축 보정.
  - **3D 부피 비대칭 기반 뚜껑 방향 판별 (`estimate_bottle_cap_direction`)**: 장축 양 끝단의 포인트 부피 프록시를 비교해 뚜껑(좁은 쪽) vs 바닥(두꺼운 쪽)을 3D로 판별.

---

## 3. 3D 파지 계획 & 충돌 회피 (3D Grasp Planning & Collision)

### 3.1 실운영 해석적 3D 파지 플래너 ([grasp_3d.py](file:///home/ms-04/store_ws/src/store_vision/store_vision/core/grasp_3d.py))
GPU 딥러닝 추론 없이 CPU에서 수 ms 내에 안정적으로 동작하는 도메인 특화 3D 파지 엔진:
- **클러스터링 (`extract_main_cluster`)**: `cKDTree` 반경 이웃 기반 BFS 연결 요소 분리(`eps_mm=24.0`)로 배경/인접 물체 분리.
- **품목별 특화 파지 전략 (`plan_3d_grasps_for_object`)**:
  - `square_bottle_center` (음료수): 중심축 + `forward_xy_hint` 기반 `fwd_yaw + 90.0°` 수직 정렬.
  - `pepero` (상자): `offset=0` 정중앙 우선 파지 + `forward_xy_hint` 기반 360° 정방향 정렬.
  - `bag_corner_pinch_45` (포스틱 봉지): 3D 노출 꼭지점을 45° 각도로 12mm 내측 핀치, `forward_xy_hint` 기준 상단 코너 및 로봇 반경 `r <= 615mm` 우선 선택.
  - `*back*` 클래스 자동 판별: 3D 바운딩 크기를 측정해 품목 패밀리 자동 라우팅.
- **6D 법선 틸트 접근 (`compute_clamped_approach`)**: 경사진 표면의 법선 벡터를 안전 각도 내로 클램핑해 `/store/grasp_approach_vec`으로 전달.
- **RG2 충돌 검사 (`evaluate_rg2_collision`) & 가상 벽 (`build_virtual_wall_points`)**: 주변 객체 포인트와 가상 박스 벽면을 생성해 그리퍼 두 핑거·손목 간섭을 3D로 사전 검증.

### 3.2 GraspNet-baseline + Open3D 추론 서버 (Docker / 시각화 검증용)
- **Docker 추론 서버 ([graspnet_server.py](file:///home/ms-04/store_ws/docker/graspnet_server.py), [Dockerfile.graspnet](file:///home/ms-04/store_ws/docker/Dockerfile.graspnet), [docker-compose.graspnet.yaml](file:///home/ms-04/store_ws/docker/docker-compose.graspnet.yaml))**:
  - **GraspNet-baseline** (PointNet++ / KNN CUDA C++ 커널 컴파일, `checkpoint-rs.tar`) + **Open3D (`open3d`)** `PointCloud` + `ModelFreeCollisionDetector` + `GraspGroup`을 **FastAPI (`:8091`)** 로 래핑.
  - 희소 포인트 클라우드 입력 시 4mm 표면 지터(jitter) 복제 패딩(`NUM_POINT=20000`)으로 PointNet++ ball-query 붕괴 방지.
- **3D 파지 프리뷰 ([preview_grasp_3d.py](file:///home/ms-04/store_ws/scripts/preview_grasp_3d.py))**: `--graspnet` 옵션으로 `:8091` 서버에 질의해 6-DoF 후보를 점수화하고 RViz 마커로 시각화 비교.

---

## 4. 로봇 제어, 기구학 & 안전 가드 (Robot Control & Safety)

### 4.1 Doosan M0609 제어 & 기구학 보정 ([dsr_interface.py](file:///home/ms-04/store_ws/src/store_robot_control/store_robot_control/hardware/dsr_interface.py))
- **데드락 방지 전용 보조 노드**: `DSR_ROBOT2` 동기 서비스 호출과 메인 `MultiThreadedExecutor` 간 데드락을 막기 위해 별도 노드(`store_dsr_client`)로 분리.
- **ZYZ 짐벌락 보정 (`top_down_effective_rz`, `zyz_orientation_error_deg`)**: `|ry| ≈ 180°` 하향 자세에서 `rx`/`rz`가 연동 회전하는 ZYZ 짐벌락 특성을 반영해 실효 Z축 회전각 `(rz - rx)` 기준으로 J6 변화량 예측.
- **연속 역기구학 (`solve_continuous_ik`)**: 관절 점프 없는 연속 IK 해 탐색 및 6D 틸트 접근.
- **자동/수동 모드 Tool·TCP 동기화 (`ensure_tool_and_tcp`)**: 현재 Tool/TCP와 다를 때만 일시 수동 모드(`robot_mode=0`) 전환 후 복원.
- **힘 제어 소프트 랜딩 (`soft_place_linear_4d`)**: `get_tool_force` Z축 외력(`7.0N` 등) 감지 시 즉시 `MoveStop`으로 하강을 중단해 충돌·눌림 방지.

### 4.2 OnRobot RG2 그리퍼 제어 ([rg2_gripper.py](file:///home/ms-04/store_ws/src/store_robot_control/store_robot_control/hardware/rg2_gripper.py), [grasp_planner.py](file:///home/ms-04/store_ws/src/store_robot_control/store_robot_control/core/grasp_planner.py))
- **Modbus TCP (`pymodbus`)**: `0–110 mm`, `3–40 N` 제어 및 하드웨어 `grip_detected` 상태 비트 기반 파지 성공 판별.
- **2단계 카탈로그 조회 ([products_catalog.yaml](file:///home/ms-04/store_ws/config/products_catalog.yaml))**: `products` → `categories` → `defaults` 순으로 열림 폭(`open_width_mm`), 닫힘 목표 폭(`grasp_width_mm`), 파지력, 깊이 오프셋(`depth_offset_mm`) 자동 결정.

### 4.3 동작 시퀀스 & 실행기 ([executor_node.py](file:///home/ms-04/store_ws/src/store_robot_control/store_robot_control/nodes/executor_node.py), [reorient_motion.py](file:///home/ms-04/store_ws/src/store_robot_control/store_robot_control/core/reorient_motion.py))
- **입고·적재·정렬 액션**: `home`, `scan_pose`, `move_to_buffer`, `pick_place`, `align_drink`, `align_pepero`, `drag_to_center` (벽면 근접 물체 마찰 드래그).
- **다중 뒤집기 전략 (`reorient_motion.py`)**: `two_stage_flip`, `edge_pivot_flip`, `back_tilt_vertical_flip` (`J4` 롤 + `J5` 특이점 클램핑), `plan_camera_orbit_scan` (5각 궤도 스캔). *(참고: `scan3d_test.sh` 8번 자동 루프에서는 `flip_zone` 테이블 간섭 검증 전까지 자동 `reorient` 호출을 비활성화함)*
- **직접 교시 도구 ([teach_zones.py](file:///home/ms-04/store_ws/src/store_robot_control/store_robot_control/nodes/teach_zones.py))**: 수동 교시 위치(6D/4D)를 `.bak` 백업과 함께 [workspace_zones.yaml](file:///home/ms-04/store_ws/config/workspace_zones.yaml)에 저장.

### 4.4 안전 가드 & 블랙박스 ([safety_guard.py](file:///home/ms-04/store_ws/src/store_robot_control/store_robot_control/core/safety_guard.py), [blackbox_log.py](file:///home/ms-04/store_ws/src/store_robot_control/store_robot_control/core/blackbox_log.py))
- **다중 소프트웨어 안전 경계**: 구역별 `z_min_mm` 하한, 최대 작업 반경 `max_radial_reach_mm` (`760mm` - `5mm` 한계 가드), `J6 ±150°` 회전 리미트, 안전 이동 고도(`safe_transit_z_mm`), `dry_run` 모드.
- **비동기 급정지 & 래치**: `/store/emergency_stop` 및 Action Cancel 시 별도 콜백 그룹으로 `MoveStop(stop_mode=1)` 즉시 송신 후 `_stop_fault` 래치 및 `/store/node_health` `ERROR` 발행.
- **JSONL 블랙박스 로깅**: 모든 실행 목표·파지 계획·결과·에러 코드를 `robot_blackbox.jsonl`에 기록.

---

## 5. AI 에이전트, 지식 그래프 & 음성 (LLM Agent, KG & Voice)

### 5.1 STOREPLAN 2단계 플래닝 엔진 ([store_llm_agent](file:///home/ms-04/store_ws/src/store_llm_agent/store_llm_agent/core/))
- **자연어 의도 파싱 ([llm_parser.py](file:///home/ms-04/store_ws/src/store_llm_agent/store_llm_agent/core/llm_parser.py))**: OpenAI GPT-4o Structured Output (`Pydantic` 스키마) 기반 주문/입고/점검 의도 및 조건 추출.
- **작업 형식화 ([task_formalizer.py](file:///home/ms-04/store_ws/src/store_llm_agent/store_llm_agent/core/task_formalizer.py))**: 2차 LLM으로 `OrderConditions` + `WorldState`를 검증 가능한 `Subgoal` 리스트(`TaskSpec`)로 변환.
- **기호적 경로 탐색 ([symbolic_planner.py](file:///home/ms-04/store_ws/src/store_llm_agent/store_llm_agent/core/symbolic_planner.py), [action_domain.py](file:///home/ms-04/store_ws/src/store_llm_agent/store_llm_agent/core/action_domain.py))**: 불변 `WorldState` 위에서 Precondition/Effect 기반 **BFS 최단 경로 탐색** 및 부분 관측성(4-A) 재스캔 분할 계획 생성.
- **모드 상태 머신 ([mode_fsm.py](file:///home/ms-04/store_ws/src/store_llm_agent/store_llm_agent/core/mode_fsm.py))**: 조끼 인식 디바운싱 기반 `CUSTOMER` / `EMPLOYEE` / `REMOTE` 자동 전환 및 역할별 명령 권한 가드레일.

### 5.2 온톨로지 & 지식 그래프 ([kg_manager.py](file:///home/ms-04/store_ws/src/store_llm_agent/store_llm_agent/core/kg_manager.py), [scene_explorer.py](file:///home/ms-04/store_ws/src/store_llm_agent/store_llm_agent/core/scene_explorer.py))
- **RDFLib + OWL 2 RL (`owlrl`) + SPARQL**: 매장 상품·구역·대체품 관계를 온톨로지로 추론하고 `SPARQL` 질의 지원.
- **NetworkX JSON 변환 & Function Calling**: `to_networkx_json()`으로 UI 시각화 데이터 생성, `SceneExplorer`가 OpenAI Function Calling으로 `Ask(SPARQL)` 도구를 선택 호출.

### 5.3 음성 입출력 ([voice_stt.py](file:///home/ms-04/store_ws/src/store_llm_agent/store_llm_agent/core/voice_stt.py), [voice_tts.py](file:///home/ms-04/store_ws/src/store_llm_agent/store_llm_agent/core/voice_tts.py))
- **STT**: `openWakeWord` 호출어(`hello_rokey`) + Push-to-Talk 감지, 로컬 `faster-whisper` (VAD) 및 OpenAI `whisper-1` 이중 지원.
- **TTS**: 텍스트 정규화(특수문자 제거) 후 음성 안내 합성.

---

## 6. 원격 텔레오퍼레이션 & 웹 UI (Teleoperation & Web UI)

### 6.1 핸드 트래킹 원격 제어 ([hand_client.py](file:///home/ms-04/store_ws/src/store_robot_control/store_robot_control/nodes/hand_client.py), [remote_node.py](file:///home/ms-04/store_ws/src/store_robot_control/store_robot_control/nodes/remote_node.py), [teleop_math.py](file:///home/ms-04/store_ws/src/store_robot_control/store_robot_control/core/teleop_math.py))
- **MediaPipe Hands**: 웹캠 손 랜드마크 기반 XYZ 이동 및 집게 개폐 제스처 인식.
- **신호 안정화 (`teleop_math.py`)**: Deadzone 필터 + EMA Low-Pass 필터 + 그리퍼 제스처 디바운싱(`0.5s`) + 통신 두절 감지 Watchdog(`0.5s`).
- **보안 연동**: `/store/verify_remote_key` 인증 성공 시 `/store/mode/remote_override` 활성화.

### 6.2 실시간 웹 대시보드 ([store_web_ui](file:///home/ms-04/store_ws/src/store_web_ui/store_web_ui/))
- **FastAPI + Uvicorn + WebSocket**: [server.py](file:///home/ms-04/store_ws/src/store_web_ui/store_web_ui/server.py)에서 상태 동기화(`/ws/state`), 원격 핸드 명령 수신(`/ws/remote/hand_cmd`), SSL(HTTPS/WSS) 지원 및 실시간 모니터링 UI 제공.

---

## 7. ROS 2 미들웨어 & 배포 인프라 (ROS 2 & Infrastructure)

- **ROS 2 Jazzy + CycloneDDS ([cyclonedds.xml](file:///home/ms-04/store_ws/config/cyclonedds.xml))**: 다중 노드·컨테이너 간 실시간 토픽/서비스/액션 통신.
- **표준 계약 인터페이스 ([store_interfaces](file:///home/ms-04/store_ws/src/store_interfaces/))**:
  - Action: `ExecuteRobotTask.action`
  - Service: `ScanWorkspace.srv`, `VerifyRemoteKey.srv`
  - Message: `DetectedProduct.msg`, `ContainerPose.msg`, `NodeHealth.msg`
- **컨테이너 & 브링업 분리**:
  - GPU 추론 컨테이너: YOLO ([docker-compose.yaml](file:///home/ms-04/store_ws/docker/docker-compose.yaml)), GraspNet/Open3D ([docker-compose.graspnet.yaml](file:///home/ms-04/store_ws/docker/docker-compose.graspnet.yaml)).
  - 호스트 런치 ([store_bringup](file:///home/ms-04/store_ws/src/store_bringup/launch/)): `store_bot.launch.py`, `executor.launch.py`, `vision.launch.py`, `mock_robot.launch.py`, `remote.launch.py`, `web_ui.launch.py`.
- **테스트 & E2E 자동화**: `pytest` 단위·통합 테스트 스위트 + 실기 E2E 통합 루프 스크립트([scan3d_test.sh](file:///home/ms-04/store_ws/scripts/scan3d_test.sh)).
