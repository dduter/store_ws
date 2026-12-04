# 형광조끼(Vest) 인식 시스템 구성 및 타 PC 적용 · 트러블슈팅 가이드

이 `vest` 브랜치는 `origin/main`을 기반으로 **형광조끼 인식 전체 파이프라인**과 **다른 PC에서 조끼 인식이 안 될 때의 수정 사항 및 우회 실행 도구**를 정리한 브랜치입니다.

---

## 1. 전체 동작 흐름 (Architecture)

```text
[USB 웹캠]
   │  (V4L2: /dev/v4l/by-id 또는 /dev/video*)
   ▼
[webcam_node]  (src/store_vision/store_vision/nodes/webcam_node.py)
   │  토픽: /webcam/image_raw (sensor_msgs/Image, bgr8)
   ▼
[yolo_docker_node]  (docker/vision_ws/.../yolo_docker_node.py, 모델: config/weights/vest.pt)
   │  또는 Docker 미사용 시 [vest_host_node.py] (scripts/vest_host_node.py)
   │  토픽: /store/vision/vest_detected (std_msgs/String JSON)
   │  페이로드: {"detected": true, "confidence": 0.91, "source": "vision",
   │             "boxes": [{"class_name": "vest", "conf": 0.91, "bbox_px": [x1,y1,x2,y2]}]}
   ├─────────────────────────────────────────┐
   ▼                                         ▼
[orchestrator + ModeFSM]               [web_ui_node + StateStore + app.js]
(store_llm_agent)                      (store_web_ui)
- 연속 5프레임 & conf >= 0.70 확인     - /stream/webcam 영상 위 바운딩박스 오버레이
- CUSTOMER → EMPLOYEE 자동 전환        - "형광조끼: 감지됨" 배지 및 관리자 화면 자동 오픈
- /store/mode/state 발행
```

---

## 2. 조끼 인식 관련 파일 전체 목록

| 분류 | 파일 경로 | 역할 |
|---|---|---|
| **YOLO 가중치** | [`config/weights/vest.pt`](config/weights/vest.pt) | YOLOv8 형광조끼 학습 모델 (클래스 `{0: 'vest'}`) |
| **Git 추적 예외** | [`.gitignore`](.gitignore) | `*.pt` 무시 규칙 중 `!config/weights/vest.pt` 예외 허용 |
| **웹캠 캡처 노드** | [`src/store_vision/store_vision/nodes/webcam_node.py`](src/store_vision/store_vision/nodes/webcam_node.py) | USB 웹캠 자동 탐색(RealSense·IPU6·metadata 제외) 및 `/webcam/image_raw` 발행 |
| **이미지 변환 유틸** | [`src/store_vision/store_vision/nodes/image_utils.py`](src/store_vision/store_vision/nodes/image_utils.py) | NumPy ↔ ROS `sensor_msgs/Image` 변환 |
| **Docker 추론 노드** | [`docker/vision_ws/store_yolo_docker/store_yolo_docker/yolo_docker_node.py`](docker/vision_ws/store_yolo_docker/store_yolo_docker/yolo_docker_node.py) | `/webcam/image_raw` 구독 → `vest.pt` 추론 → `/store/vision/vest_detected` 발행 |
| **Docker 빌드/실행** | [`docker/Dockerfile`](docker/Dockerfile), [`docker/docker-compose.yaml`](docker/docker-compose.yaml), [`docker/docker-compose.cpu.yaml`](docker/docker-compose.cpu.yaml) | GPU / CPU 환경별 `yolo-detection` 컨테이너 설정 (`ROS_DOMAIN_ID=40`, CycloneDDS) |
| **DDS 통신 설정** | [`config/cyclonedds.xml`](config/cyclonedds.xml) | 호스트 ↔ Docker 간 ROS 2 토픽 통신 설정 (`lo` / `127.0.0.1` 기본) |
| **런치 파일** | [`src/store_bringup/launch/vision.launch.py`](src/store_bringup/launch/vision.launch.py), [`src/store_bringup/launch/store_bot.launch.py`](src/store_bringup/launch/store_bot.launch.py) | `webcam_node`, `yolo-detection` Docker, `orchestrator` 기동 |
| **모드 전환 FSM** | [`src/store_llm_agent/store_llm_agent/core/mode_fsm.py`](src/store_llm_agent/store_llm_agent/core/mode_fsm.py) | 연속 5프레임 · `conf >= 0.70` 디바운스 후 `EMPLOYEE` 전환 및 타임아웃 관리 |
| **오케스트레이터** | [`src/store_llm_agent/store_llm_agent/nodes/orchestrator.py`](src/store_llm_agent/store_llm_agent/nodes/orchestrator.py) | `/store/vision/vest_detected` 구독 → 모드 전환 및 TTS 안내 |
| **상품/3D 필터링** | [`src/store_vision/store_vision/nodes/perception_node.py`](src/store_vision/store_vision/nodes/perception_node.py), [`src/store_llm_agent/store_llm_agent/core/kg_manager.py`](src/store_llm_agent/store_llm_agent/core/kg_manager.py), [`src/store_llm_agent/store_llm_agent/core/action_domain.py`](src/store_llm_agent/store_llm_agent/core/action_domain.py) | `vest` / `fluorescent_vest`가 상품 파지·재고 목록에 섞이지 않도록 제외 |
| **웹 UI 연동** | [`src/store_web_ui/store_web_ui/core/state_store.py`](src/store_web_ui/store_web_ui/core/state_store.py), [`src/store_web_ui/store_web_ui/web_ui_node.py`](src/store_web_ui/store_web_ui/web_ui_node.py), [`src/store_web_ui/store_web_ui/server.py`](src/store_web_ui/store_web_ui/server.py), [`src/store_web_ui/store_web_ui/static/app.js`](src/store_web_ui/store_web_ui/static/app.js), [`src/store_web_ui/store_web_ui/static/index.html`](src/store_web_ui/store_web_ui/static/index.html) | 조끼 상태 배지(`#vest-status`), 박스 오버레이(`/stream/webcam`), 관리자 게이트 자동 해제 |
| **진단 · 호스트 실행 스크립트** | [`scripts/view_vest_webcam.py`](scripts/view_vest_webcam.py), [`scripts/vest_host_node.py`](scripts/vest_host_node.py), [`scripts/view_vest_topic.py`](scripts/view_vest_topic.py), [`scripts/view_vest_ros.py`](scripts/view_vest_ros.py) | ROS/Docker 없이 단독 테스트(`view_vest_webcam.py`), Docker 없이 호스트 ROS 2 추론(`vest_host_node.py`), 토픽 오버레이 뷰어 |

---

## 3. 다른 PC에 그대로 적용하는 방법

### 방법 A. `vest` 브랜치를 바로 체크아웃해서 실행하기 (가장 간단)

```bash
cd ~/store_ws
git fetch origin
git checkout -b vest origin/vest
```

### 방법 B. 다른 PC의 기존 작업 브랜치에 조끼 인식 관련 파일만 가져오기

기존에 수정 중인 브랜치를 유지하면서 조끼 인식 부분만 덮어써 적용하려면 아래 명령을 실행하세요.

```bash
cd ~/store_ws
git fetch origin

# 핵심 조끼 인식 파일 + 설정 + 스크립트 가져오기
git checkout origin/vest -- \
  .gitignore \
  VEST_GUIDE.md \
  config/weights/vest.pt \
  config/cyclonedds.xml \
  docker/Dockerfile \
  docker/docker-compose.yaml \
  docker/docker-compose.cpu.yaml \
  docker/vision_ws/store_yolo_docker \
  src/store_vision/store_vision/nodes/webcam_node.py \
  src/store_vision/store_vision/nodes/image_utils.py \
  src/store_llm_agent/store_llm_agent/core/mode_fsm.py \
  src/store_llm_agent/store_llm_agent/nodes/orchestrator.py \
  src/store_web_ui/store_web_ui/core/state_store.py \
  src/store_web_ui/store_web_ui/web_ui_node.py \
  src/store_web_ui/store_web_ui/static/app.js \
  src/store_web_ui/store_web_ui/static/index.html \
  scripts/view_vest_webcam.py \
  scripts/vest_host_node.py \
  scripts/view_vest_topic.py \
  scripts/view_vest_ros.py
```

적용 후 워크스페이스 빌드 및 Docker 이미지 재빌드:

```bash
cd ~/store_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select store_vision store_llm_agent store_web_ui store_bringup
source install/local_setup.bash

# GPU가 있는 PC
docker compose -f docker/docker-compose.yaml up -d --build

# NVIDIA GPU가 없거나 nvidia-container-toolkit 오류가 나는 PC
docker compose -f docker/docker-compose.yaml -f docker/docker-compose.cpu.yaml up -d --build
```

---

## 4. 다른 PC에서 조끼 인식이 안 될 때 점검 순서 (핵심 원인 6가지)

증상을 빠르게 분리하려면 **1단계(카메라+모델) → 2단계(ROS 토픽/DDS) → 3단계(웹 UI/오케스트레이터)** 순서로 확인하세요.

### 1단계: 웹캠과 `vest.pt` 모델 자체는 정상 동작하는가? (ROS·Docker 제외 단독 테스트)

```bash
cd ~/store_ws
python3 scripts/view_vest_webcam.py
```
*(특정 카메라 번호나 CPU를 강제하려면 `python3 scripts/view_vest_webcam.py --camera 2 --device cpu --conf 0.50`)*

- **이 창에서조차 조끼 박스가 안 뜬다면**:
  1. **다른 카메라가 열림**: 노트북 내장 캠이나 RealSense가 잡혔을 수 있습니다. 연결된 카메라를 확인 후 `--camera`를 지정하세요.
     ```bash
     ls -l /dev/v4l/by-id/
     v4l2-ctl --list-devices   # 없으면: sudo apt install v4l-utils
     ```
  2. **신뢰도(`conf`)가 0.70 미만**: `view_vest_webcam.py`는 기본 `--conf 0.50`으로 표시하며, `0.70` 이상이면 초록색, `0.50~0.69`이면 노란색으로 표시합니다. 조명이 어둡거나 각도가 다르면 신뢰도가 `0.55~0.68`로 나와 `yolo_docker_node`(기본 `0.70`)에서 `detected: false`가 됩니다.
     - 해결: 조명/카메라 각도를 조정하거나 `vest_conf_threshold`를 낮춰 테스트하세요(아래 4번 참고).

---

### 2단계: Docker 컨테이너와 호스트 ROS 2 간 통신(DDS)이 연결되는가?

**가장 흔한 실패 원인**입니다. 웹 UI에서 `형광조끼: 미연결`로 뜨거나 `/store/vision/vest_detected`가 비어 있다면 거의 100% 아래 문제입니다.

1. **호스트 터미널의 ROS 2 환경변수가 Docker와 일치해야 합니다.**
   `docker/docker-compose.yaml`은 다음 값을 고정 사용합니다:
   - `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`
   - `ROS_DOMAIN_ID=40`
   - `CYCLONEDDS_URI=file:///config/cyclonedds.xml`

   따라서 **호스트에서 `webcam_node`, `web_ui_node`, `orchestrator`, `ros2 topic echo`를 실행하는 모든 터미널**에 반드시 아래를 먼저 설정하세요:
   ```bash
   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   export ROS_DOMAIN_ID=40
   export CYCLONEDDS_URI=file://$HOME/store_ws/config/cyclonedds.xml
   ```
   *(필요 시 `sudo apt install ros-jazzy-rmw-cyclonedds-cpp` 설치)*

2. **기존 `config/cyclonedds.xml`의 고정 IP / 멀티캐스트 문제**
   - 이전 `origin/main`의 `config/cyclonedds.xml`에는 `172.24.1.204`, `172.24.2.132`가 적혀 있어 다른 네트워크 환경의 PC에서 `ddsi_udp_conn_write ... failed with retcode -1` 오류가 발생하거나 탐색이 막혔습니다.
   - 이 `vest` 브랜치의 [`config/cyclonedds.xml`](config/cyclonedds.xml)은 단일 PC(호스트 + Docker)에서 무조건 동작하도록 `lo` + `127.0.0.1` 설정으로 수정되어 있습니다. *(여러 PC 간 분산 통신이 필요할 때만 파일 내 주석 안내대로 `AllowMulticast=true` 및 실제 IP를 복원하세요.)*

3. **토픽 발행 확인**:
   ```bash
   # 위 환경변수 export 후 실행
   ros2 topic hz /webcam/image_raw
   ros2 topic echo /store/vision/vest_detected
   ```
   또는 화면으로 직접 확인:
   ```bash
   python3 scripts/view_vest_topic.py
   ```

---

### 3단계: Docker가 실행되지 않거나 구버전 이미지가 돌고 있는가?

1. **`vision.launch.py`는 `--build` 없이 `up -d`만 실행합니다.**
   다른 PC에 예전 `yolo-detection` 이미지가 남아 있으면 `vest.pt`나 `on_webcam_image`가 없는 옛날 코드가 실행됩니다. 반드시 `--build`로 다시 빌드하세요:
   ```bash
   docker compose -f docker/docker-compose.yaml up -d --build
   docker logs yolo-detection --tail 30
   ```
   정상 로그 예시:
   ```text
   [INFO] ... [yolo_docker_node]: 조끼 YOLO 모델을 로드했습니다 (/config/weights/vest.pt, cuda:0, {0: 'vest'}).
   ```

2. **GPU가 없는 PC (`libnvidia-ml.so.1` 오류)**
   - 이전 `docker/docker-compose.cpu.yaml`에 `/home/yongsoo/.config/cyclonedds/cyclonedds.xml` 하드코딩 버그가 있어 다른 PC에서 실패했습니다.
   - **이 `vest` 브랜치에서 `../config/cyclonedds.xml`로 수정 완료**했으므로 이제 아래 명령으로 CPU 실행이 가능합니다:
     ```bash
     docker compose -f docker/docker-compose.yaml -f docker/docker-compose.cpu.yaml up -d --build
     ```

3. **Docker를 아예 쓰기 어려운 PC라면 (호스트 직접 실행 우회법)**
   `yolo-detection` 컨테이너를 중지하고 호스트 Python 환경에서 직접 ROS 2 조끼 노드를 실행할 수 있습니다:
   ```bash
   docker stop yolo-detection 2>/dev/null || true

   # 터미널 1: 웹캠 발행
   ros2 run store_vision webcam_node

   # 터미널 2: 호스트에서 vest.pt 추론 노드 실행 (GPU/CPU 자동 선택)
   python3 scripts/vest_host_node.py --ros-args -p vest_conf_threshold:=0.65
   ```

---

### 4단계: 웹캠 장치 지정 및 Launch 인자 주의사항

1. `webcam_node`가 잘못된 카메라(`/dev/video0` 등)를 잡을 때:
   ```bash
   ros2 run store_vision webcam_node --ros-args -p device_path:=/dev/video2
   # 또는 Logitech C270 등이 /dev/v4l/by-id 에 있다면 자동 선택되지만, 직접 지정도 가능:
   ros2 run store_vision webcam_node --ros-args -p device_path:=/dev/v4l/by-id/usb-...-video-index0
   ```
2. `vision.launch.py` 실행 시 `use_webcam_as_camera:=true`를 주면 `webcam_node`가 꺼지고 웹캠이 D435i 대용(`realsense_node`)으로 점유되므로 **조끼 인식이 동작하지 않습니다**. 반드시 `enable_webcam:=true use_webcam_as_camera:=false` 상태여야 합니다.
3. `vest_conf_threshold` 조정:
   - 기본값은 `0.70`입니다 (`yolo_docker_node.py`, `vest_host_node.py`, `mode_fsm.py` 모두 `0.70`).
   - 조끼 인식 감도가 부족하면 Docker/호스트 노드와 `ModeFSM` 기준을 함께 맞춰서(예: `0.55`) 테스트하세요.
   - `orchestrator`는 `source == "vision"`일 때 **연속 5프레임**(`required_vest_frames=5`) `>= 0.70`이 들어와야 `CUSTOMER → EMPLOYEE`로 전환합니다.

---

## 5. 빠른 단위 테스트 (수정 후 검증)

```bash
cd ~/store_ws
python3 -m pytest -q src/store_vision/tests/test_vision_core.py -k "vest"
python3 -m pytest -q src/store_web_ui/tests/test_web_ui.py -k "vest"
python3 -m pytest -q src/store_llm_agent/tests/test_mode_fsm.py src/store_llm_agent/tests/test_checkpoint_rules.py -k "vest"
```
