# 재난 현장 자율 정찰 및 조난자 탐색 4족 로봇 프로젝트 (Handoff & Blueprint)

> **문서 목적:** 본 문서는 다른 PC의 Antigravity(또는 팀원)가 별도 설명 없이도 즉시 맥락을 100% 파악하고, 바로 코드 스켈레톤 생성·환경 세팅·개발·통합을 이어갈 수 있도록 작성된 **단일 마스터 설계서(Single Source of Truth)**입니다.

---

## 0. 다른 PC의 Antigravity를 위한 즉시 실행 가이드 (Agent Handoff)

다른 PC에서 이 레포지토리를 열고 작업을 이어갈 때, Antigravity는 아래 순서대로 확인하고 작업을 진행하세요.

1. **현재 워크스페이스 확인:**
   - 워크스페이스 루트: `/home/rokey/cobot3_ws` (다른 PC에서는 clone 경로에 맞게 확인)
   - Git 원격 저장소: `https://github.com/qownsdud/rokey_cobot3.git` (`main` 브랜치)
   - ROS 2 배포판: **ROS 2 Jazzy** (`/opt/ros/jazzy`)
   - `.gitignore` 주의: `*.usd`, `*.pt`, `*.pth`, `*.onnx`, `Collected_*/`, `build/`, `install/`, `log/`는 Git에서 무시되므로 대용량 에셋/모델은 별도 공유 경로로 관리한다.
2. **작업 착수 전 사용자에게 확인할 2가지 환경 정보:**
   - PC 1, PC 2(RTX 5080 랩탑)에 설치된 **Isaac Sim 정확한 버전**과 **Isaac Lab 버전** (ROS 2 Jazzy Bridge 호환성 확인용)
   - 5대 PC가 연결된 **공유 네트워크 환경** (동일 유선/무선 LAN 여부, `ROS_DOMAIN_ID=42` 통신 테스트 가능 여부)
3. **다음 구현 단계(사용자 승인 후 실행):**
   - Step 1: `src/rescue_interfaces` 패키지 생성 및 커스텀 `.msg`/`.srv` 빌드 (`colcon build`)
   - Step 2: `src/rescue_sim/rescue_sim/mock_sensor_pub.py` 생성 (Isaac Sim 없이도 나머지 PC 3대가 즉시 개발할 수 있도록 더미 `/scan`, `/odom`, `/camera/rgb`, `/camera/seg`, `/camera/depth`, `/camera/camera_info`, `/tf` 발행)
   - Step 3: `rescue_perception`, `rescue_navigation`, `rescue_mission_ui`, `rescue_bringup` 스켈레톤 생성 및 Mock 데이터 기반 End-to-End 파이프라인 1차 구동
   - Step 4: `isaac_lab_rescue` 커스텀 지형/보상 학습 스크립트 및 `rescue_sim/run_disaster_sim.py` 연결

---

## 1. 프로젝트 개요 및 제약 조건

* **소속/목표:** 두산로키부트캠프(Doosan Rokey Bootcamp) 팀 프로젝트 — 부트캠프 평가 기준에서 **아키텍처의 명료함, 기술적 깊이(RL+비전+제어+ROS2), 정량적 검증 데이터, 시연 임팩트** 모두 최상위 수준으로 평가받을 수 있는 완성도 목표.
* **인원 및 기간:** **5인 / 5일 (하루 약 10시간, 총 50시간)**
* **보유 장비:** **RTX 5080 랩탑 2대** + 일반 PC 3대 (5대 모두 ROS 2 네트워크로 연결해 분산 실행 가능)
* **핵심 컨셉:**
  > **"연기·붕괴 재난 현장 자율 정찰 및 조난자 탐색 4족 로봇 시스템"**
  > 짙은 연기로 일반 RGB 카메라 시야가 차단되고 붕괴 잔해와 화재 구역이 산재한 건물 내부에서, **Unitree Go2**가 **Isaac Lab 강화학습(PPO)**으로 익힌 험지 보행 능력으로 잔해를 주파하고, **인공 포텐셜 필드(APF)**로 화재 고온 구역과 장애물을 회피하며, **가상 열화상 센서**로 쓰러진 조난자를 찾아 **PyQt5 소방 관제 대시보드**에 실시간 보고하는 시스템.

---

## 2. 확정된 핵심 기술 결정 사항

| 항목 | 확정 선택 | 선정 이유 및 설계 의도 |
| :--- | :--- | :--- |
| **로봇 플랫폼** | **Unitree Go2** (4족 보행) | 바퀴 로봇이 넘기 힘든 붕괴 잔해·경사를 극복하는 시각적 임팩트가 크며, Isaac Lab 공식 예제(`Isaac-Velocity-Rough-Unitree-Go2-v0`)가 가장 안정적임. |
| **강화학습(RL) 범위** | **보행 특화형 계층 제어** (Isaac Lab PPO) | 다리 보행(12관절)은 RL로 험지·잔해 적응 학습을 수행하고, 상위 경로/화재 회피는 APF+FSM으로 분리하여 5일 내 성공률과 모듈 명료도를 극대화함. |
| **열감지/화재 인식** | **가상 열화상(`Seg + Depth`) + 거리 기반 가상 온도 센서** | Isaac Sim은 물리적 LWIR 열화상 카메라를 기본 제공하지 않음. `Semantic Segmentation` 마스크를 온도로 매핑해 **연기를 투과하는 열화상**을 구현하면 RGB 대비 극적인 데모 효과를 얻을 수 있음. |
| **탐지 방식** | **온도 임계값 + OpenCV 컨투어 + Depth 역투영(TF2)** | 5일 일정 내 100% 안정적인 추론 속도와 정확도를 확보하면서, 2D 이미지 탐지를 3D 월드 좌표(`odom`)로 변환하는 로보틱스 핵심 파이프라인을 구현함. |
| **관제 UI** | **PyQt5 커스텀 소방 관제 대시보드** | ROS 2 `rclpy`와 Python 단일 환경에서 바로 연동되며, RGB vs 열화상 비교 화면, 온도 게이지, 미니맵, 비상 정지 버튼을 직관적으로 보여줄 수 있음. |

---

## 3. 5인 균등 기술 경험치 역할 분담

모든 팀원이 특정 작업(예: UI만 제작, 3D 맵 배치만 수행)에 갇히지 않고 **① ROS 2 노드(Pub/Sub/Service) 직접 개발, ② 핵심 로보틱스/AI 알고리즘 구현, ③ 정량 평가 참여**를 모두 경험하도록 수직 분담합니다.

### 공통 필수 활동: Day 1 오후 "5인 공동 RL 스프린트" (3시간)
* 5명 전원이 RTX 5080 #1, #2를 활용해 **각자 보상 함수 가중치 또는 지형/마찰 파라미터를 1세트씩 변경하여 Isaac Lab PPO 학습을 직접 실행**하고 결과를 공유합니다.
* 이를 통해 5명 모두가 포트폴리오·면접·발표에서 강화학습 파이프라인과 실험 설계를 직접 설명할 수 있습니다.

### 개인별 역할 및 책임 상세

| 팀원 | 담당 패키지 / 주 실행 PC | 담당 ROS 2 노드 & 핵심 구현 | 습득 기술 경험치 | 완료 기준 (DoD) |
| :--- | :--- | :--- | :--- | :--- |
| **팀원 1** | `rescue_sim`<br>`isaac_lab_rescue` (지형)<br>**[PC 1: RTX 5080 #1]** | · Isaac Sim 재난 씬 USD 구축(잔해·연기·화재·조난자)<br>· Go2 센서(LiDAR, RGB/Seg/Depth) 및 TF 발행<br>· **Isaac Lab 커스텀 재난 지형(`TerrainCfg`)** 작성<br>· 초기 병렬 개발용 `mock_sensor_pub.py` & `rosbag` 제작 | Isaac Sim USD, ROS 2 Bridge, TF2 트리, Isaac Lab 지형 설계 | Mock 퍼블리셔 배포(Day 1), 재난 씬 센서 20Hz 안정 발행, 실제 Go2 보행 연동 |
| **팀원 2** | `isaac_lab_rescue`<br>`rescue_sim` (추론기)<br>**[PC 2: RTX 5080 #2 → PC 1 배포]** | · Go2 험지·잔해 보행 PPO 학습(보상 튜닝·도메인 랜덤화)<br>· 학습된 `.pt`/`.onnx` 정책으로 **`/cmd_vel`을 받아 Go2 12관절을 구동하는 추론기(`go2_policy_runner.py`)** 구현<br>· 평지 vs 험지 보행 정량 비교 | Isaac Lab PPO, 도메인 랜덤화, PyTorch/ONNX 실시간 제어 추론 | 잔해 지형에서 전복 없이 `/cmd_vel` 추종 성공, 비교 실험 그래프 산출 |
| **팀원 3** | `rescue_perception`<br>**[PC 3: 일반 PC]** | · `thermal_camera_node.py`: Seg+Depth→가상 열화상(`/thermal/image`) 변환<br>· `victim_detector_node.py`: OpenCV 컨투어로 조난자·화재 탐지 + Depth 역투영 + TF2 변환으로 `/victim/detected`, `/hazard/poses` 발행 | ROS 2 `cv_bridge`, OpenCV 영상처리, 3D 핀홀 역투영, TF2 좌표 변환 | 연기 속 RGB와 대비되는 열화상 실시간 15Hz 송출, 3D 위치 오차 $\le 0.3\text{m}$ |
| **팀원 4** | `rescue_navigation`<br>**[PC 4: 일반 PC]** | · `temp_sensor_node.py`: 3방향 가상 온도(`/sensor/temp`) 계산<br>· `apf_planner_node.py`: LiDAR+온도 척력+웨이포인트 인력 기반 APF 제어(`/nav/cmd_vel`) 및 Local Minima 탈출<br>· 일반 회피 vs 온도 척력 APF 비교 | 모바일 로봇 경로계획(APF), LiDAR 센서 처리, 가상 센서 모델링, ROS 2 타이머 제어 | 장애물 및 $60^\circ\text{C}$ 이상 화재 구역을 피해 조난자 앞까지 무충돌 주행 |
| **팀원 5** | `rescue_mission_ui`<br>`rescue_bringup`<br>**[PC 5: 일반 PC]** | · `mission_fsm_node.py`: 임무 상태 머신 + `/cmd_vel` 게이팅 + `/mission/override` 서비스<br>· `fire_dashboard_node.py`: PyQt5 비동기 관제 UI<br>· `metrics_logger_node.py`: CSV 정량 지표 자동 로거<br>· 전체 분산/단일 실행 Launch 관리 | ROS 2 Service/FSM 설계, PyQt5+`rclpy` 멀티스레드(`QThread`), 시스템 통합/검증 | UI 프리징 없는 실시간 모니터링, 비상 정지 0.2초 내 반영, 실험 CSV 자동 저장 |

---

## 4. 5대 PC ROS 2 분산 통신 아키텍처

5대 PC가 동일한 공유기/스위치 망에 접속하여 **실시간 분산 ROS 2 통신**으로 동작합니다.

```text
[PC 1: RTX 5080 #1] Isaac Sim + Go2 + RL 보행 추론 + ROS 2 Bridge
  ├─ Pub: /scan (20Hz), /odom (50Hz), /tf,
  │       /camera/rgb (15Hz), /camera/seg (15Hz), /camera/depth (15Hz), /camera/camera_info (15Hz)
  └─ Sub: /cmd_vel ──▶ go2_policy_runner.py ──▶ Go2 12개 관절 타겟 구동 (50Hz)
         │
         ▼  (LAN / ROS_DOMAIN_ID=42)
[PC 3: 일반 PC] rescue_perception
  ├─ Sub: /camera/seg, /camera/depth, /camera/camera_info, /tf
  └─ Pub: /thermal/image (15Hz), /victim/detected (15Hz), /hazard/poses (10Hz)
         │
[PC 4: 일반 PC] rescue_navigation
  ├─ Sub: /scan, /odom, /hazard/poses, /victim/detected, /mission/state
  └─ Pub: /sensor/temp (20Hz), /nav/cmd_vel (20Hz)
         │
[PC 5: 일반 PC] rescue_mission_ui
  ├─ Sub: /camera/rgb, /thermal/image, /odom, /scan, /sensor/temp, /victim/detected, /hazard/poses, /nav/cmd_vel
  ├─ Pub: /cmd_vel (20Hz, FSM 게이팅 적용), /mission/state (10Hz)
  └─ Srv: /mission/override (Rescue/Pause/Resume/Reset/EmergencyStop)

[PC 2: RTX 5080 #2] Isaac Lab 병렬 학습 워크스테이션
  └─ 수천 개 병렬 Go2 환경 PPO 학습 & 도메인 랜덤화 튜닝 ──▶ 최적 .pt/.onnx 파일 PC 1로 전달
```

### 네트워크 및 QoS 운영 규칙 (필수 준수)
1. **환경 변수 통일 (5대 PC `~/.bashrc`):**
   ```bash
   export ROS_DOMAIN_ID=42
   export ROS_LOCALHOST_ONLY=0
   # 권장: 5대 PC 모두 CycloneDDS 설치 후 동일 RMW 사용
   # sudo apt install ros-jazzy-rmw-cyclonedds-cpp
   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   ```
2. **대역폭 최적화:**
   - 모든 카메라 이미지 해상도는 **`320x240` @ `15Hz`**로 제한해 무선/유선 LAN 지연 및 프레임 드롭을 방지한다.
   - 이미지/LiDAR 토픽은 `BestEffort` + `KeepLast(1)` QoS를 사용하여 지연 누적(Lag)을 막는다.
3. **단일 PC 백업 모드 (발표 현장 안전장치):**
   - 발표장 네트워크 이슈 발생 시, PC 1 한 대에서 전체 노드를 띄울 수 있도록 `rescue_bringup/launch/all_in_one.launch.py`를 반드시 유지한다.

---

## 5. 워크스페이스 및 패키지 디렉토리 구조

```text
/home/rokey/cobot3_ws/
├── .gitignore                         # *.usd, *.pt, *.onnx, build/, install/, log/ 제외
├── docs/
│   ├── RESCUE_PROJECT_HANDOFF.md      # 본 문서 (마스터 설계서)
│   └── EXPERIMENT_RESULTS.md          # Day 4~5 정량 실험 결과 및 그래프 정리용
├── isaac_lab_rescue/                  # [팀원 1, 2] Isaac Lab 전용 (colcon 빌드 제외)
│   ├── COLCON_IGNORE                  # colcon build가 이 폴더를 무시하도록 빈 파일 생성
│   ├── configs/
│   │   ├── rubble_terrain_cfg.py      # 붕괴 잔해/경사 지형 정의
│   │   └── go2_rescue_env_cfg.py      # Go2 보상 함수, 도메인 랜덤화 설정
│   ├── train_go2_rubble.py            # 학습 실행 스크립트
│   └── export_policy.py               # 학습 완료 모델 .pt / .onnx 내보내기
└── src/
    ├── rescue_interfaces/             # [공통 - ament_cmake] 커스텀 메시지/서비스
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── msg/
    │   │   ├── VictimInfo.msg
    │   │   ├── HazardInfo.msg
    │   │   ├── HazardArray.msg
    │   │   └── ThermalStats.msg
    │   └── srv/
    │       └── MissionCommand.srv
    ├── rescue_sim/                    # [팀원 1, 2 - ament_python] 시뮬레이션 & 정책 추론 & Mock
    │   ├── package.xml
    │   ├── setup.py
    │   ├── config/
    │   │   └── disaster_scene.yaml    # 화재 위치, 조난자 위치, 연기 농도, 스폰 좌표
    │   └── rescue_sim/
    │       ├── __init__.py
    │       ├── run_disaster_sim.py    # Isaac Sim 씬 로드 + ROS 2 Bridge + Go2 RL 제어 루프
    │       ├── go2_policy_runner.py   # .pt/.onnx 추론 클래스
    │       └── mock_sensor_pub.py     # Isaac Sim 없이 다른 PC에서 테스트할 가짜 센서 퍼블리셔
    ├── rescue_perception/             # [팀원 3 - ament_python] 가상 열화상 & 3D 탐지
    │   ├── package.xml
    │   ├── setup.py
    │   └── rescue_perception/
    │       ├── __init__.py
    │       ├── thermal_camera_node.py # /camera/seg + /camera/depth → /thermal/image
    │       └── victim_detector_node.py# 컨투어 + 역투영 + TF2 → /victim/detected, /hazard/poses
    ├── rescue_navigation/             # [팀원 4 - ament_python] 가상 온도 + APF 주행
    │   ├── package.xml
    │   ├── setup.py
    │   └── rescue_navigation/
    │       ├── __init__.py
    │       ├── temp_sensor_node.py    # 화재 좌표/로봇 오돔 기반 3방향 온도 → /sensor/temp
    │       └── apf_planner_node.py    # LiDAR + 온도 척력 + 웨이포인트 인력 → /nav/cmd_vel
    ├── rescue_mission_ui/             # [팀원 5 - ament_python] FSM + PyQt5 UI + 로거
    │   ├── package.xml
    │   ├── setup.py
    │   └── rescue_mission_ui/
    │       ├── __init__.py
    │       ├── mission_fsm_node.py    # 상태 머신 + /cmd_vel 게이팅 + /mission/override
    │       ├── fire_dashboard_node.py # PyQt5 GUI + QThread ROS2 스핀
    │       └── metrics_logger_node.py # CSV 실험 지표 자동 로거
    └── rescue_bringup/                # [팀원 4, 5 - ament_python] 통합 런치 & 파라미터
        ├── package.xml
        ├── setup.py
        ├── config/
        │   └── rescue_params.yaml     # APF 게인, 온도 임계값, 웨이포인트 등 중앙 설정
        └── launch/
            ├── pc3_perception.launch.py
            ├── pc4_navigation.launch.py
            ├── pc5_ui_mission.launch.py
            └── all_in_one.launch.py
```

---

## 6. ROS 2 인터페이스 상세 명세 (Contract)

> **규칙:** 인터페이스 변경이 필요할 경우 팀원 전체 합의 후 `rescue_interfaces`와 본 문서를 먼저 업데이트한다.

### 6.1 커스텀 메시지 및 서비스 (`rescue_interfaces`)

#### `msg/VictimInfo.msg`
```text
std_msgs/Header header          # frame_id = "odom"
bool detected                   # 이번 프레임/필터에서 조난자 유효 감지 여부
uint32 victim_id                # 추적 ID (기본 1)
geometry_msgs/Point position    # odom 좌표계 기준 조난자 3D 위치 (x, y, z)
float32 distance                # 로봇(base_link)으로부터의 직선 거리 (m)
float32 max_temp                # 감지 영역 내 최고 온도 (℃, 약 36.5)
float32 confidence              # 0.0 ~ 1.0 신뢰도 (면적/온도 기반)
```

#### `msg/HazardInfo.msg`
```text
uint32 hazard_id
geometry_msgs/Point position    # odom 좌표계 기준 화재 중심 위치 (x, y, z)
float32 radius                  # 추정 위험 반경 (m)
float32 peak_temp               # 최고 온도 (℃)
```

#### `msg/HazardArray.msg`
```text
std_msgs/Header header          # frame_id = "odom"
rescue_interfaces/HazardInfo[] hazards
```

#### `msg/ThermalStats.msg`
```text
std_msgs/Header header          # frame_id = "base_link"
float32 front_temp              # 로봇 전방 0.5m 프로브 온도 (℃)
float32 left_temp               # 로봇 좌전방(+45도) 0.5m 프로브 온도 (℃)
float32 right_temp              # 로봇 우전방(-45도) 0.5m 프로브 온도 (℃)
float32 max_temp                # 세 방향 중 최댓값 (℃)
bool danger_zone                # max_temp >= 60.0 일 때 true
```

#### `srv/MissionCommand.srv`
```text
string command                  # "START", "PAUSE", "RESUME", "RESET", "EMERGENCY_STOP"
---
bool success
string current_state
string message
```

### 6.2 토픽 목록 및 QoS 프로파일

| 토픽명 | 메시지 타입 | 주기 | QoS (Rel / Dur / Depth) | Frame ID | Pub → Sub |
| :--- | :--- | :---: | :--- | :--- | :--- |
| `/scan` | `sensor_msgs/LaserScan` | 20Hz | BestEffort / Volatile / 5 | `lidar_link` | PC1 → PC4, PC5 |
| `/odom` | `nav_msgs/Odometry` | 50Hz | Reliable / Volatile / 10 | `odom` (`child: base_link`) | PC1 → PC3, PC4, PC5 |
| `/tf` | `tf2_msgs/TFMessage` | 50Hz | Reliable / Volatile / 10 | - | PC1 → 전체 |
| `/tf_static` | `tf2_msgs/TFMessage` | Static | Reliable / TransientLocal / 1 | - | PC1 → 전체 |
| `/camera/rgb` | `sensor_msgs/Image` | 15Hz | BestEffort / Volatile / 1 | `camera_optical_frame` | PC1 → PC5 |
| `/camera/seg` | `sensor_msgs/Image` | 15Hz | BestEffort / Volatile / 1 | `camera_optical_frame` | PC1 → PC3 |
| `/camera/depth` | `sensor_msgs/Image` | 15Hz | BestEffort / Volatile / 1 | `camera_optical_frame` | PC1 → PC3 |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | 15Hz | BestEffort / Volatile / 1 | `camera_optical_frame` | PC1 → PC3 |
| `/thermal/image` | `sensor_msgs/Image` | 15Hz | BestEffort / Volatile / 1 | `camera_optical_frame` | PC3 → PC5 |
| `/victim/detected` | `rescue_interfaces/VictimInfo` | 15Hz | Reliable / Volatile / 5 | `odom` | PC3 → PC4, PC5 |
| `/hazard/poses` | `rescue_interfaces/HazardArray` | 10Hz | Reliable / Volatile / 5 | `odom` | PC3 → PC4, PC5 |
| `/sensor/temp` | `rescue_interfaces/ThermalStats` | 20Hz | Reliable / Volatile / 5 | `base_link` | PC4 → PC5 |
| `/nav/cmd_vel` | `geometry_msgs/Twist` | 20Hz | Reliable / Volatile / 5 | `base_link` | PC4 → PC5 |
| `/cmd_vel` | `geometry_msgs/Twist` | 20Hz | Reliable / Volatile / 5 | `base_link` | PC5 → PC1 |
| `/mission/state` | `std_msgs/String` | 10Hz | Reliable / Volatile / 5 | - | PC5 → PC4, PC5 |

### 6.3 TF2 고정 변환 규격 (`base_link` 기준)
* `base_link` → `lidar_link`: `translation=(+0.20, 0.0, +0.15)`, `rotation=(0, 0, 0)` (RPY)
* `base_link` → `camera_link`: `translation=(+0.30, 0.0, +0.10)`, `rotation=(0, +0.10, 0)` (살짝 아래 5.7° 숙여 바닥의 쓰러진 조난자 시야 확보)
* `camera_link` → `camera_optical_frame`: ROS 표준 광학 좌표계 변환 (`RPY=(-pi/2, 0, -pi/2)` — Z 전방, X 우측, Y 하단)

---

## 7. 모듈별 상세 구현 스펙

### 7.1 `rescue_sim` (시뮬레이션 & Mock & 정책 실행기)
1. **재난 씬 규격 (`disaster_scene.yaml` 예시 기준):**
   * 공간 크기: $16\text{m} \times 12\text{m}$ 실내 복도 및 2개 구역(시작 구역 → 잔해 복도 → 화재 분기점 → 조난자 방).
   * **붕괴 잔해:** 높이 $0.05\text{m}\sim 0.12\text{m}$의 불규칙 박스/슬래브 다수 배치, 경사판($12^\circ\sim 16^\circ$) 1~2개 배치. (바퀴형은 못 지나가고, 평지 보행 RL은 쉽게 흔들리나 험지 보행 RL은 주파하는 난이도로 튜닝)
   * **화재 구역 (2~3개소):** 시각적 불꽃 메쉬/발광 + 위험 반경 $1.5\text{m}$. (`disaster_scene.yaml`에 좌표 기록해 가상 온도 센서 및 정량 로거가 참조)
   * **연기(Fog):** Omniverse Exponential Fog 적용으로 `/camera/rgb`의 가시거리를 $2.5\text{m}$ 내외로 제한 (조난자 육안 식별 곤란).
   * **조난자 (1~2명):** Human 에셋을 바닥에 눕힌 자세로 배치.
2. **Semantic Label 매핑 규약 (고정):**
   * `1`: 벽, 바닥, 잔해(`wall`, `floor`, `debris`) → Background
   * `2`: 조난자(`victim`)
   * `3`: 화재(`fire`)
   * `/camera/seg`는 `mono8` 이미지로 픽셀값이 정확히 `0`(하늘/무배경), `1`, `2`, `3`이 되도록 발행한다.
3. **`go2_policy_runner.py` 설계:**
   * 입력: Isaac Lab 학습 시 사용한 관측 벡터와 **정확히 동일한 순서 및 스케일** (`base_lin_vel`, `base_ang_vel`, `projected_gravity`, `velocity_commands [vx, vy, wz]`, `joint_pos_rel`, `joint_vel_rel`, `last_actions`, `height_scan` 등 — 사용 환경 설정에 정확히 일치시킬 것).
   * 출력: 12개 관절(FR/FL/RR/RL × Hip/Thigh/Calf)의 목표 각도 오프셋 → `default_joint_pos + action * action_scale`을 50Hz로 Isaac Sim Articulation에 인가.
4. **`mock_sensor_pub.py` 설계 (Day 1 최우선 구현):**
   * Isaac Sim 없이도 PC 3, 4, 5가 개발·테스트할 수 있도록 2D 시뮬레이션 기반의 가짜 데이터를 발행한다.
   * `/cmd_vel`을 구독해 내부 2D 로봇 위치 $(x, y, \theta)$를 적분 업데이트하고, `/odom`, `/tf`, `/scan`(고정 장애물 레이캐스팅), `/camera/rgb`(회색 안개 이미지), `/camera/seg`(화재·조난자 사각형 마스크), `/camera/depth`(거리 이미지), `/camera/camera_info`를 실제 규격과 동일하게 퍼블리시한다.

### 7.2 `isaac_lab_rescue` (Go2 험지 보행 강화학습)
1. **기반 환경:** `Isaac-Velocity-Rough-Unitree-Go2-v0` (Isaac Lab 내장 태스크) 복제 후 커스터마이징.
2. **커스텀 수정 포인트 (`configs/`):**
   * **지형 (`rubble_terrain_cfg.py`):** 평지(`flat`) 10% + 거친 불규칙 지형(`random_uniform`) 35% + 계단/단차(`pyramid_stairs` / `stepping_stones`) 35% + 경사(`pyramid_sloped`) 20%로 재난 잔해 비중 확대.
   * **도메인 랜덤화 (`go2_rescue_env_cfg.py`):**
     - 바닥 마찰계수: `[0.4, 1.2]` 균등 샘플링
     - 몸체 추가 질량: `[0.0, 2.0]` kg (센서 모듈 탑재 고려)
     - 외력 푸시(Push Robot): 10~15초마다 무작위 수평 충격($0.5\text{m/s}$ 수준) 부여
   * **보상 함수 핵심 항목:**
     - `track_lin_vel_xy_exp`: `/cmd_vel` $(v_x, v_y)$ 추종 보상 (+)
     - `track_ang_vel_z_exp`: 각속도 $\omega_z$ 추종 보상 (+)
     - `lin_vel_z_l2`, `ang_vel_xy_l2`, `flat_orientation_l2`: 수직 흔들림 및 몸체 기울기 억제 (-)
     - `dof_torques_l2`, `action_rate_l2`: 부드럽고 에너지 효율적인 걸음 유도 (-)
     - `feet_air_time`: 잔해에 걸리지 않도록 적절한 발 들기 유도 (+)
   * **비교 실험용 체크포인트 저장:**
     - Baseline: 평지(`Flat`) 환경에서만 학습한 Go2 정책 (`go2_flat_baseline.pt`)
     - Proposed: 재난 잔해 + 도메인 랜덤화 학습 Go2 정책 (`go2_rubble_dr.pt`)

### 7.3 `rescue_perception` (가상 열화상 & 3D 탐지)
1. **`thermal_camera_node.py` 처리 파이프라인:**
   ```python
   # 1. Semantic ID -> 온도 배열 (float32, 320x240)
   # ID 0,1 -> 24.0℃ / ID 2(victim) -> 36.5℃ / ID 3(fire) -> 380.0℃
   # 2. Depth 기반 미세 거리 감쇠 적용 (원거리 10m 이상 시 배경과 온도차 소폭 감소)
   # 3. cv2.GaussianBlur(temp_map, (7, 7), sigmaX=1.5)  # 열 번짐 모사
   # 4. np.random.normal(0, 0.4, temp_map.shape)        # 센서 열 노이즈
   # 5. 시각화용 정규화: clip(temp_map, 20.0, 120.0) -> 0~255 -> cv2.COLORMAP_INFERNO
   ```
   * 조난자와 화재의 바운딩 박스, 추정 온도(`36.5°C VICTIM`, `380°C FIRE`)를 열화상 이미지 위에 그려 `/thermal/image`로 발행한다.
2. **`victim_detector_node.py` 처리 파이프라인:**
   * **조난자 마스크:** `33.0 <= temp_map <= 42.0` 조건 이진화 → 모폴로지 열기/닫기(노이즈 제거) → `cv2.findContours` → 픽셀 면적 $\ge 80\text{px}$ 필터링.
   * **화재 마스크:** `temp_map >= 100.0` 조건 이진화 → 컨투어 추출.
   * **3D 위치 복원 (Pin-hole Deprojection):**
     - 컨투어 중심 $(u, v)$ 주변 $3\times 3$ 영역의 Depth 중앙값 $Z$ 추출 ($0.3\text{m} \le Z \le 12.0\text{m}$ 유효).
     - `camera_info`의 $f_x, f_y, c_x, c_y$로 카메라 좌표 $(X_c, Y_c, Z_c)$ 계산:
       $$X_c = \frac{(u - c_x) \cdot Z}{f_x}, \quad Y_c = \frac{(v - c_y) \cdot Z}{f_y}, \quad Z_c = Z$$
     - `tf2_ros.Buffer.transform(point_stamped, "odom")`으로 월드 좌표 변환.
   * **오탐 방지 필터:** 최근 5프레임 중 3프레임 이상 연속 탐지 시 `detected=True` 확정 및 지수이동평균(EMA, $\alpha=0.3$)으로 좌표 스무딩.

### 7.4 `rescue_navigation` (가상 온도 센서 & APF 회피 주행)
1. **`temp_sensor_node.py`:**
   * `/odom`에서 로봇 위치 $(x_r, y_r, \theta_r)$를 받고, `disaster_scene.yaml`의 실제 화재 중심점들(또는 `/hazard/poses`)과의 거리를 이용해 로봇 기준 전방($0^\circ$), 좌($+45^\circ$), 우($-45^\circ$) $0.5\text{m}$ 지점의 온도를 계산한다.
   * 열 방출 모델: $T(p) = 25.0 + \sum_{i} \frac{180.0}{\|p - p_{\text{fire},i}\|^2 + 0.35} + \mathcal{N}(0, 0.3)$
   * `max_temp >= 60.0`이면 `danger_zone = True`로 `/sensor/temp` 발행.
2. **`apf_planner_node.py` (Artificial Potential Field):**
   * **인력 ($\vec{F}_{\text{att}}$):** 현재 목표(순찰 웨이포인트 또는 탐지된 조난자 앞 $1.5\text{m}$ 지점) 방향 단위 벡터 $\times k_{\text{att}}$.
   * **장애물 척력 ($\vec{F}_{\text{rep,obs}}$):** `/scan` 데이터를 24개 섹터($15^\circ$ 간격)로 최소값 다운샘플링 후, 영향 거리 $d_0 = 1.2\text{m}$ 이내 장애물에 대해:
     $$\vec{F}_{\text{rep,obs}} = \sum_{j: d_j < d_0} k_{\text{obs}} \left(\frac{1}{d_j} - \frac{1}{d_0}\right) \frac{1}{d_j^2} (-\hat{u}_j)$$
   * **화재 고온 척력 ($\vec{F}_{\text{rep,fire}}$):**
     - `/sensor/temp`의 전/좌/우 온도가 $45^\circ\text{C}$ 이상이거나 `/hazard/poses` 거리가 $2.2\text{m}$ 이내이면, 열원 반대 방향으로 강한 척력 생성 ($k_{\text{fire}} > k_{\text{obs}}$로 설정해 벽보다 불을 더 멀리 우회).
   * **Local Minima 탈출:** 최근 $3.0\text{s}$간 로봇 이동 변위가 $0.15\text{m}$ 미만인데 목표 미도달 상태면, $2.0\text{s}$ 동안 왼쪽(또는 열린 공간 쪽)으로 $\omega_z = 0.6\text{rad/s}$ 접선 회피 모드를 발동한다.
   * **속도 변환 및 클리핑 (Go2 보행 안정화 필수):**
     - 합력 $\vec{F}_{\text{total}}$의 각도 오차 $\Delta\theta = \text{atan2}(F_y, F_x) - \theta_{\text{robot}}$ 계산.
     - $\omega_z = \text{clip}(k_\omega \Delta\theta, -0.8, 0.8)\text{ rad/s}$
     - $v_x = \text{clip}(v_{\max} \cos(\Delta\theta), 0.0, 0.5)\text{ m/s}$ (각도 오차가 크면 제자리 회전 위주)
     - 좁은 회피 시 보조 횡이동 $v_y \in [-0.2, 0.2]\text{ m/s}$

### 7.5 `rescue_mission_ui` (임무 FSM · PyQt5 관제 UI · 정량 로거)
1. **`mission_fsm_node.py` 상태 전이표:**

| 현재 상태 | 전이 조건 (Trigger) | 다음 상태 | `/cmd_vel` 출력 규칙 |
| :--- | :--- | :--- | :--- |
| `IDLE` | `/mission/override` (`START`) 수신 | `EXPLORE` | `(0, 0, 0)` 정지 |
| `EXPLORE` | `/sensor/temp.danger_zone == True` (≥60℃) | `AVOID_HAZARD` | `/nav/cmd_vel` 그대로 전달 |
| `EXPLORE` | `/victim/detected.detected == True` | `APPROACH_VICTIM` | `/nav/cmd_vel` 그대로 전달 |
| `AVOID_HAZARD` | `max_temp < 50.0` (안전거리 이탈) | `EXPLORE` (또는 `APPROACH_VICTIM`) | `/nav/cmd_vel` 속도 0.7배 감속 제한 |
| `APPROACH_VICTIM` | `victim.distance <= 1.8m` 도달 | `REPORT_RESCUE` | 접근 속도 감속 (`vx <= 0.35`) |
| `REPORT_RESCUE` | 리셋(`RESET`) 명령 수신 시 | `IDLE` | `(0, 0, 0)` 완전 정지 & 구조 알람 |
| **모든 상태** | `/mission/override` (`EMERGENCY_STOP`) | `MANUAL_STOP` | 즉시 `(0, 0, 0)` 강제 정지 |

2. **`fire_dashboard_node.py` (PyQt5 UI 구성):**
   * **스레딩 구조:** `RosWorker(QThread)` 내부에서 `rclpy.spin()` 수행 → `pyqtSignal(QImage, ...)`으로 메인 GUI 스레드에만 전달 (UI 프리징 원천 차단).
   * **레이아웃 (4패널 + 상단 상태바):**
     - 상단 바: 현재 미션 상태 배지(색상 구분: 초록/주황/빨강), 경과 시간, `[탐색 시작]` `[일시정지]` `[비상 정지]` `[리셋]` 버튼 (클릭 시 `/mission/override` 서비스 호출)
     - 좌상단: **일반 RGB 카메라** (`연기 차단 상태`)
     - 우상단: **가상 열화상 카메라** (`연기 투과 + 탐지 박스 + 온도 텍스트`)
     - 좌하단: **2D Top-Down 전술 미니맵** (QPainter/Matplotlib — 로봇 위치·방향 화살표, 이동 궤적, LiDAR 점군, 감지된 화재 원, 조난자 핀)
     - 우하단: 전/좌/우 **실시간 온도 프로그레스 바** (`>60℃` 시 적색 경고), 최근 조난자 발견 좌표 로그 리스트
3. **`metrics_logger_node.py`:**
   * `EXPLORE` 시작 시 측정 개시 → `REPORT_RESCUE` 도달 또는 `TIMEOUT(180s)`/전복 감지(`odom` Roll/Pitch $> 55^\circ$) 시 종료 후 아래 컬럼을 `logs/rescue_metrics_YYYYMMDD_HHMMSS.csv`에 1행 저장:
     - `run_id`, `rl_policy_type`, `planner_mode`, `success(0/1)`, `time_to_rescue_sec`, `path_length_m`, `min_fire_dist_m`, `high_temp_exposure_sec`, `collision_count`, `fallen_count`

---

## 8. 5일(50시간) 상세 실행 타임라인 & Git 규칙

### Git 브랜치 & 협업 규칙
* `main`: 항상 `colcon build`가 통과하는 코드만 유지 (직접 push 금지, PR 머지)
* 작업 브랜치:
  - 팀원 1: `feat/sim-scene`
  - 팀원 2: `feat/rl-locomotion`
  - 팀원 3: `feat/thermal-perception`
  - 팀원 4: `feat/apf-navigation`
  - 팀원 5: `feat/fsm-ui-logger`
* **매일 17:00 통합 싱크:** 각자 브랜치에서 `rescue_interfaces` 변경 여부 점검 → PR 머지 → 전원 `git pull origin main`.
* **대용량 파일(`.usd`, `.pt`, `.onnx`, `.bag`) 공유:** Git에 올라가지 않으므로 공유 드라이브(Google Drive/NAS)에 `assets_v1/`, `models_v1/` 폴더로 버전 태깅하여 공유한다.

### 일일 마일스톤
* **Day 1 (기반 구축 & 5인 공동 RL 스프린트):**
  * 오전(5h): 5대 PC ROS 2 Jazzy 네트워크(`ROS_DOMAIN_ID=42`) ping/토픽 테스트, `rescue_interfaces` 작성 및 빌드, `mock_sensor_pub.py` 배포
  * 오후(5h): **5인 공동 Isaac Lab RL 스프린트(3h)** + 각자 패키지 스켈레톤 및 단위 노드 개발 착수
* **Day 2 (모듈별 단독 구현 & 검증):**
  * PC1: 재난 씬(잔해/연기/화재/조난자) 완성, Go2 센서 토픽 발행, 테스트용 `rosbag` 녹화 공유
  * PC2: Go2 잔해 지형 1차 PPO 학습 완료 및 `.pt` 추출 → `go2_policy_runner.py` 검증
  * PC3/4/5: Mock 및 `rosbag`으로 열화상 변환, APF 주행, FSM, PyQt5 대시보드 단독 테스트 100% 통과
* **Day 3 (1차 5대 PC 분산 통합):**
  * 5대 PC를 LAN에 연결하여 `PC1(Sim) ↔ PC3(Perception) ↔ PC4(APF) ↔ PC5(FSM/UI)` 실시간 End-to-End 1회 완주 성공
  * PC2의 도메인 랜덤화 2차 RL 모델을 PC1에 교체 투입해 잔해 통과 테스트
* **Day 4 (고도화 & 정량 비교 실험 3종 수행):**
  * 시나리오 변형(화재 위치·조난자 위치·잔해 배치 변경 3종) 반복 주행 및 CSV 로깅
  * 아래 3가지 정량 실험 데이터 수집 완료 → `docs/EXPERIMENT_RESULTS.md` 및 그래프 생성
* **Day 5 (안정화 & 발표 준비):**
  * 단일 PC 백업 런치(`all_in_one.launch.py`) 검증
  * 시연 영상 녹화(라이브 데모 실패 대비 백업 영상), 발표 슬라이드 및 Q&A 예상 질문 정리

---

## 9. 부트캠프 평가 어필용 정량 비교 실험 3종

| 실험 번호 | 비교 대상 (Control vs Proposed) | 측정 지표 (CSV 기반) | 어필 포인트 |
| :--- | :--- | :--- | :--- |
| **실험 1 (RL 보행)** | 평지 학습 Go2 (`go2_flat_baseline.pt`) vs **잔해+도메인 랜덤화 Go2 (`go2_rubble_dr.pt`)** | 붕괴 잔해 구간 돌파 성공률(%), 전복 횟수, 목표 속도 추종 오차 | Isaac Lab 험지 커리큘럼 및 도메인 랜덤화(마찰/하중/외력)의 효과를 수치로 입증 |
| **실험 2 (비전 인식)** | 연기(Fog) 환경 일반 RGB 탐지 vs **가상 열화상(`Seg+Depth`) 탐지** | 조난자 탐지율(Recall), 최초 발견 거리(m), 오탐률 | 재난 특수 환경(농연)에서 열화상 센서 융합의 필요성과 3D 위치 추정 정확도 입증 |
| **실험 3 (자율 주행)** | 일반 장애물 회피(LiDAR-only APF) vs **온도 척력 포함 APF** | 고온 구역($\ge 60^\circ\text{C}$) 누적 노출 시간(s), 최소 화재 이격 거리(m), 완주율 | 물리적 충돌 회피를 넘어 열원(재난 위험)을 인지하고 우회하는 안전 제어 입증 |

---

## 10. 예상 리스크 및 트러블슈팅 체크리스트

1. **Isaac Sim ↔ ROS 2 Jazzy 브릿지 호환성 이슈:**
   * 만약 PC 1의 Isaac Sim 버전이 ROS 2 Humble 기본 브릿지만 내장하고 Jazzy와 충돌할 경우, Isaac Sim 공식 문서에 따라 `ROS2 Bridge`의 Jazzy 라이브러리 경로 설정 또는 ROS 2 Humble Docker 컨테이너 중계(`domain_id=42` 공유)로 즉시 우회한다.
2. **Go2가 잔해 위에서 발이 걸리거나 폭주(진동)할 때:**
   * `/cmd_vel`의 $v_x$ 상한을 `0.4~0.5 m/s`로 낮추고, `apf_planner_node.py` 출력에 이동평균(LPF)을 적용해 급격한 속도 명령 변화를 완화한다.
   * `go2_policy_runner.py`의 관측 벡터 순서·단위(라디안, m/s, 중력벡터 방향)가 Isaac Lab 학습 시와 100% 일치하는지 먼저 점검한다.
3. **5대 PC 분산 통신 시 카메라 영상 끊김/지연:**
   * 해상도를 `320x240`, 주기를 `10~15Hz`로 낮추고, `BestEffort` + `depth=1` QoS를 확인한다. 그래도 Wi-Fi가 불안정하면 `/camera/rgb`와 `/thermal/image`를 `image_transport`(compressed)로 전환하거나 유선 스위치 허브를 사용한다.
4. **APF Local Minima (로봇이 좁은 잔해·화재 사이에서 제자리 떨림):**
   * `apf_planner_node.py`의 정체 감지 타이머(`3.0초간 변위 < 0.15m`) 임계값을 조정하고, 탈출 기동 시 일시적으로 인력을 끄고 한쪽 벽/열린 공간으로 회전하도록 강제한다.
