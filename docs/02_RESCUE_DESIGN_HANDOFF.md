# 재난 현장 자율 정찰 및 조난자 탐색 4족 로봇 프로젝트 (Handoff & Blueprint)

> **문서 목적:** 본 문서는 다른 PC의 Antigravity(또는 팀원)가 별도 설명 없이도 즉시 맥락을 100% 파악하고, 바로 코드 스켈레톤 생성·환경 세팅·개발·통합을 이어갈 수 있도록 작성된 **단일 마스터 설계서(Single Source of Truth)**입니다.

---

## 0. 다른 PC의 Antigravity를 위한 즉시 실행 가이드 (Agent Handoff)

다른 PC에서 이 레포지토리를 열고 작업을 이어갈 때, Antigravity는 아래 순서대로 확인하고 작업을 진행하세요.

1. **현재 워크스페이스 및 재현성 원칙 확인:**
   - 워크스페이스 루트: 각 PC의 clone 경로 (예: `~/cobot3_ws`). **코드 내 절대 경로(`/home/...`) 사용을 전면 금지**하고 `ament_index_python` 등 패키지 상대 경로만 사용한다 (`git clone` 후 어느 PC에서든 실행 가능해야 함).
   - Git 원격 저장소: `https://github.com/qownsdud/rokey_cobot3.git` (`main` 브랜치)
   - ROS 2 배포판: **ROS 2 Jazzy** (`/opt/ros/jazzy`)
   - `.gitignore` 및 대용량 에셋 주의: `*.usd`, `*.pt`, `*.pth`, `*.onnx`, `Collected_*/`, `build/`, `install/`, `log/`는 Git에서 무시되므로 `scripts/download_assets.sh`(또는 Git LFS)로 원클릭 내려받기를 지원한다.
2. **작업 착수 전 환경 자동 세팅 및 확인:**
   - 신규 PC에서는 먼저 `./scripts/setup_pc.sh`를 1회 실행해 CycloneDDS 설치 및 기본 로컬 격리(`ROS_LOCALHOST_ONLY=1`)를 자동 설정한다.
   - PC 1, PC 2(RTX 5080 랩탑)에 설치된 **Isaac Sim / Isaac Lab 정확한 버전**과 **5대 PC 동일 LAN 연결** 여부를 확인한다.
3. **다음 구현 단계(사용자 승인 후 실행):**
   - Step 1: `scripts/setup_pc.sh`, `scripts/run_team.sh`, `scripts/download_assets.sh` 생성 및 `src/rescue_interfaces` 빌드 (`colcon build --symlink-install`)
   - Step 2: `src/rescue_sim/rescue_sim/mock_sensor_pub.py` 생성 (Isaac Sim 없이도 즉시 테스트할 수 있도록 Go2·보조 Go2 더미 `/scan`, `/odom`, `/camera/*`, `/tf` 발행)
   - Step 3: `rescue_perception`, `rescue_navigation`, `rescue_mission_ui`, `rescue_bringup` 스켈레톤 생성 및 **Day 1 내 5대 PC Walking Skeleton 1회 관통**
   - Step 4: `isaac_lab_rescue` 커스텀 지형/보상 학습 스크립트 및 `rescue_sim/run_disaster_sim.py`(랜덤 스폰 + 2대 로봇 연동) 연결

---

## 1. 프로젝트 개요 및 제약 조건

* **소속/목표:** 두산로키부트캠프(Doosan Rokey Bootcamp) 팀 프로젝트 — 노션 평가 지표(110점) 및 V-Model(DLC) 기준에 맞춰 **다중 로봇 조율, 동적 랜덤 스폰 대응, 정량 검증 데이터, `git clone` 재현성**을 최상위 수준으로 구현.
* **인원 및 기간:** **5인 / 개발·시연 5일(하루 약 10시간, 총 50시간) + Day 6~7(영상 편집 · 발표 자료 · 챌린지 리포트 마무리)**
* **보유 장비:** **RTX 5080 랩탑 2대** + 일반 PC 3대 (5대 모두 ROS 2 네트워크로 연결해 분산 실행 가능)
* **핵심 컨셉:**
  > **"연기·붕괴 재난 현장 자율 정찰 및 다중 로봇 협업 구조 시스템"**
  > 짙은 연기로 일반 RGB 카메라 시야가 차단되고 붕괴 잔해와 화재 구역이 랜덤하게 배치된 건물 내부에서, **선발 정찰 로봇 Unitree Go2**가 **Isaac Lab 강화학습(PPO)** 험지 보행과 **온도 척력 APF**로 화재를 회피하며 **가상 열화상 센서**로 쓰러진 조난자를 탐색한다. 조난자 위치가 확정되면 **후발 보조 Go2(2호기)**가 안전 경로로 출동해 구조 물자를 전달하고 복귀하며, 전 과정은 **PyQt5 소방 관제 대시보드**에 실시간 보고·기록된다.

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

## 3. 2-2-1 협업 구조 및 전원 공동 경험 운영 방식

코드는 패키지·모듈별로 깔끔하게 분리하되, **사람(담당자)을 특정 영역에 고정하지 않고 전원 공동 경험**을 목표로 운영합니다.

### 운영 편성: GPU PC 2대(2인 1조 × 2) + 순회 매니저(1인)
* **PC 1조 (2인 1조 / RTX 5080 #1):** Isaac Sim 재난 씬(랜덤 스폰·연기·화재·조난자), Go2 + 보조 Go2 연동, ROS 2 Bridge, Golden Rosbag 배포를 중심으로 구동하며, 일반 PC용 Perception(`rescue_perception`) 모듈과 연계 개발을 함께 진행합니다.
* **PC 2조 (2인 1조 / RTX 5080 #2):** Isaac Lab 험지 지형·도메인 랜덤화 PPO 학습 및 `go2_policy_runner.py` 추론기 구현을 중심으로 구동하며, Navigation(`rescue_navigation`) APF·다중 로봇 경로 조율 모듈과 연계 개발을 함께 진행합니다.
* **매니저 / 통합 리드 (1인):** 5대 PC를 순회하며 **전체 아키텍처·인터페이스(`rescue_interfaces`) 관리, Git `main` 브랜치 PR 머지·충돌 해소, 일반 PC(PC 3/4/5) 통합·FSM/UI/CSV 로거·V-Model 문서(워크시트 1~2) 지원, 병목 트러블슈팅**을 전담 지원합니다.

### 사일로 방지 & 공동 경험 3대 원칙
1. **Day 1 오후 "5인 공동 RL 스프린트" (3시간):** 5명 전원이 RTX 5080 #1, #2에서 각자 보상 함수·지형 파라미터를 1세트씩 변경해 Isaac Lab PPO 학습을 직접 실행하고 비교합니다.
2. **Pull-Based 기능 카드 & 조 간 교차(스왑) 체험:** 할 일을 반나절 단위 기능 카드(예: `열화상 컬러맵`, `3D 역투영`, `APF 탈출`, `랜덤 스폰`)로 쪼개고, Day 2~3 사이에 PC 1조·PC 2조 간 페어 교차 또는 모브(Mob) 세션을 통해 전원이 RL·Sim·비전·제어·UI를 두루 경험합니다.
3. **보일러플레이트는 AI 위임, 핵심 알고리즘에 시간 집중:** `.msg/.srv`, `mock_sensor_pub.py`, Launch/스크립트, UI 기본 틀 등 반복 코드는 Antigravity로 빠르게 생성하고, 팀원은 핵심 로보틱스 파라미터 튜닝과 검증에 집중합니다.

---

## 4. 5대 PC ROS 2 분산 통신 아키텍처

5대 PC가 동일한 공유기/스위치 망에 접속하여 **실시간 분산 ROS 2 통신**으로 동작합니다.

```text
[PC 1: RTX 5080 #1] Isaac Sim + Go2(선발 정찰) + 보조 Go2(후발 구조) + ROS 2 Bridge
  ├─ Pub: /clock, /scan (20Hz), /odom (50Hz), /support/odom (20Hz), /tf, /tf_static,
  │       /camera/rgb (15Hz), /camera/seg (15Hz), /camera/depth (15Hz), /camera/camera_info (15Hz)
  └─ Sub: /cmd_vel ──▶ go2_policy_runner.py ──▶ Go2 12관절 구동 (50Hz)
          /support/cmd_vel ──▶ 보조 Go2 4족 보행 (20Hz)
         │
         ▼  (LAN / run_team.sh 실행 시 자동 ROS_DOMAIN_ID=42)
[PC 3: 일반 PC] rescue_perception
  ├─ Sub: /camera/seg, /camera/depth, /camera/camera_info, /tf
  └─ Pub: /thermal/image (15Hz), /victim/detected (15Hz), /hazard/poses (10Hz)
         │
[PC 4: 일반 PC] rescue_navigation
  ├─ Sub: /scan, /odom, /support/odom, /hazard/poses, /victim/detected, /mission/state
  └─ Pub: /sensor/temp (20Hz), /nav/cmd_vel (20Hz), /support/nav_cmd_vel (20Hz)
         │
[PC 5: 일반 PC] rescue_mission_ui
  ├─ Sub: /camera/rgb, /thermal/image, /odom, /support/odom, /scan, /sensor/temp, /victim/detected, /hazard/poses
  ├─ Pub: /cmd_vel (20Hz, FSM 게이팅), /support/cmd_vel (20Hz, FSM 게이팅), /mission/state (10Hz)
  └─ Srv: /mission/override (START/PAUSE/RESUME/RESET/EMERGENCY_STOP)

[PC 2: RTX 5080 #2] Isaac Lab 병렬 학습 워크스테이션
  └─ 수천 개 병렬 Go2 환경 PPO 학습 & 도메인 랜덤화 튜닝 ──▶ 최적 .pt/.onnx 파일 PC 1로 전달
```

### 네트워크 및 QoS 자동화 규칙 (개인 수동 설정 제거)
1. **기본 로컬 격리 + 통합 스크립트 자동 전환:**
   * `scripts/setup_pc.sh`를 최초 1회만 실행하면 `~/.bashrc`에 **`ROS_LOCALHOST_ONLY=1`**과 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`가 자동 등록된다. 평소 단독 개발/Mock 테스트 시 옆 PC와 토픽이 절대 섞이지 않는다.
   * 다중 PC 통합 테스트 시에는 `./scripts/run_team.sh <pc3|pc4|pc5|all>`만 실행하면 해당 프로세스 내부에서만 `ROS_LOCALHOST_ONLY=0`, `ROS_DOMAIN_ID=42`로 자동 전환된다. (개인이 `ROS_DOMAIN_ID`를 기억하거나 수동 export할 필요 없음)
2. **대역폭 최적화:**
   * 모든 카메라 이미지 해상도는 **`320x240` @ `15Hz`**로 제한해 LAN 지연 및 프레임 드롭을 방지한다.
   * 이미지/LiDAR 토픽은 `BestEffort` + `KeepLast(1)` QoS를 사용하여 지연 누적(Lag)을 막는다.
3. **단일 PC 백업 모드 (시연 현장 안전장치):**
   * 네트워크 이슈 발생 시 PC 1 한 대에서 전체 노드를 띄울 수 있도록 `rescue_bringup/launch/all_in_one.launch.py`를 반드시 유지한다.

---

## 5. 워크스페이스 및 패키지 디렉토리 구조

```text
~/cobot3_ws/                           # 절대 경로 금지: 패키지 상대 경로(ament_index_python)만 사용
├── .gitignore                         # *.usd, *.pt, *.onnx, build/, install/, log/ 제외
├── README.md                          # git clone 후 3줄 이내 실행 재현 가이드
├── scripts/                           # [공통] 환경 자동화 및 에셋 관리
│   ├── setup_pc.sh                    # 최초 1회 실행: CycloneDDS 설치, ROS_LOCALHOST_ONLY=1 기본 격리
│   ├── run_team.sh                    # 다중 PC 통합 실행 래퍼 (자동 ROS_DOMAIN_ID=42 & LOCALHOST=0)
│   └── download_assets.sh             # .usd, .pt 등 대용량 에셋/모델 원클릭 내려받기
├── docs/
│   ├── 01_RESCUE_REQUIREMENTS.md      # Business/System Requirements(FR/NFR) 및 검증 매핑표
│   ├── 02_RESCUE_DESIGN_HANDOFF.md    # 본 문서 (마스터 설계서 / SSOT)
│   └── EXPERIMENT_RESULTS.md          # Day 4~5 정량 실험 결과, 실패 원인·한계 분석 및 그래프
├── isaac_lab_rescue/                  # [PC 2조 중심, 전원 체험] Isaac Lab 전용 (colcon 제외)
│   ├── COLCON_IGNORE
│   ├── configs/
│   │   ├── rubble_terrain_cfg.py      # 붕괴 잔해/경사 지형 정의
│   │   └── go2_rescue_env_cfg.py      # Go2 보상 함수, 도메인 랜덤화 설정
│   ├── train_go2_rubble.py
│   └── export_policy.py
└── src/
    ├── rescue_interfaces/             # [매니저 관리 - ament_cmake] 커스텀 메시지/서비스
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── msg/
    │   │   ├── VictimInfo.msg
    │   │   ├── HazardInfo.msg
    │   │   ├── HazardArray.msg
    │   │   └── ThermalStats.msg
    │   └── srv/
    │       └── MissionCommand.srv
    ├── rescue_sim/                    # [PC 1조 + PC 2조] 시뮬레이션 & 정책 추론 & Mock
    │   ├── package.xml
    │   ├── setup.py
    │   ├── config/
    │   │   └── disaster_scene.yaml    # 화재·조난자 랜덤 스폰 범위, 연기 농도, 스폰 좌표
    │   └── rescue_sim/
    │       ├── __init__.py
    │       ├── run_disaster_sim.py    # Isaac Sim 씬(Go2 + 보조 Go2 + 랜덤 스폰) + ROS 2 Bridge
    │       ├── go2_policy_runner.py   # .pt/.onnx 추론 클래스
    │       └── mock_sensor_pub.py     # Go2 + 보조 Go2 가짜 센서 퍼블리셔
    ├── rescue_perception/             # [Pull-based 공동 구현] 가상 열화상 & 3D 탐지
    │   ├── package.xml
    │   ├── setup.py
    │   └── rescue_perception/
    │       ├── __init__.py
    │       ├── thermal_camera_node.py # /camera/seg + /camera/depth → /thermal/image
    │       └── victim_detector_node.py# 컨투어 + 역투영 + TF2 → /victim/detected, /hazard/poses
    ├── rescue_navigation/             # [Pull-based 공동 구현] 가상 온도 + APF 주행
    │   ├── package.xml
    │   ├── setup.py
    │   └── rescue_navigation/
    │       ├── __init__.py
    │       ├── temp_sensor_node.py    # 화재 좌표/로봇 오돔 기반 3방향 온도 → /sensor/temp
    │       └── apf_planner_node.py    # Go2 + 보조 Go2 APF 경로 계획 → /nav/cmd_vel, /support/nav_cmd_vel
    ├── rescue_mission_ui/             # [매니저 지원 + 공동] 다중 로봇 FSM + PyQt5 UI + 로거
    │   ├── package.xml
    │   ├── setup.py
    │   └── rescue_mission_ui/
    │       ├── __init__.py
    │       ├── mission_fsm_node.py    # Go2·보조 Go2 상태 머신 + /cmd_vel 게이팅 + /mission/override
    │       ├── fire_dashboard_node.py # PyQt5 GUI + QThread ROS2 스핀
    │       └── metrics_logger_node.py # CSV 실험 지표 자동 로거
    └── rescue_bringup/                # [매니저 관리] 통합 런치 & 파라미터
        ├── package.xml
        ├── setup.py
        ├── config/
        │   └── rescue_params.yaml     # APF 게인, 온도 임계값, 실험 모드 등 중앙 설정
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
| `/clock` | `rosgraph_msgs/Clock` | Sim | Reliable / Volatile / 10 | - | PC1 → 전체 |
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
| `/support/odom` | `nav_msgs/Odometry` | 50Hz | Reliable / Volatile / 5 | `odom` (`child: support_base_link`) | PC1 → PC4, PC5 |
| `/support/nav_cmd_vel` | `geometry_msgs/Twist` | 20Hz | Reliable / Volatile / 5 | `support_base_link` | PC4 → PC5 |
| `/support/cmd_vel` | `geometry_msgs/Twist` | 20Hz | Reliable / Volatile / 5 | `support_base_link` | PC5 → PC1 |
| `/mission/state` | `std_msgs/String` | 10Hz | Reliable / Volatile / 5 | - | PC5 → PC4, PC5 |

### 6.3 TF2 고정 변환 규격 (`base_link` 기준)
* `base_link` → `lidar_link`: `translation=(+0.20, 0.0, +0.15)`, `rotation=(0, 0, 0)` (RPY)
* `base_link` → `camera_link`: `translation=(+0.30, 0.0, +0.10)`, `rotation=(0, +0.10, 0)` (살짝 아래 5.7° 숙여 바닥의 쓰러진 조난자 시야 확보)
* `camera_link` → `camera_optical_frame`: ROS 표준 광학 좌표계 변환 (`RPY=(-pi/2, 0, -pi/2)` — Z 전방, X 우측, Y 하단)

---

## 7. 모듈별 상세 구현 스펙

### 7.1 `rescue_sim` (시뮬레이션 & Mock & 정책 실행기)
1. **재난 씬 규격 (`disaster_scene.yaml` 예시 기준 — 랜덤 스폰 & 다중 로봇 지원):**
   * 공간 크기: $16\text{m} \times 12\text{m}$ 실내 복도 및 2개 구역(시작 구역 → 잔해 복도 → 화재 분기점 → 조난자 방).
   * **붕괴 잔해:** 높이 $0.05\text{m}\sim 0.12\text{m}$의 불규칙 박스/슬래브 다수 배치, 경사판($12^\circ\sim 16^\circ$) 1~2개 배치.
   * **동적 랜덤 스폰 (Play/Stop 재현성 포함):** 매 에피소드/리셋 시 지정된 후보 영역 내에서 **화재(2~3개소)와 조난자(1~2명) 위치가 랜덤 스폰**되며, 시드(seed) 고정 시 동일 초기 상태가 100% 재현된다.
   * **다중 로봇 배치:** 선발 정찰 **Unitree Go2** + 후발 구조 물자 운반용 **보조 Go2(2호기, 4족 보행)**를 시작 구역에 스폰한다. Go2가 잔해를 돌파해 조난자를 확정하면, 보조 Go2가 화재와 Go2를 회피하며 안전 경로로 합류한다.
   * **연기(Fog):** Omniverse Exponential Fog 적용으로 `/camera/rgb`의 가시거리를 $2.5\text{m}$ 내외로 제한 (조난자 육안 식별 곤란).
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

| 현재 상태 | 전이 조건 (Trigger) | 다음 상태 | `/cmd_vel` · `/support/cmd_vel` 출력 규칙 |
| :--- | :--- | :--- | :--- |
| `IDLE` | `/mission/override` (`START`) 수신 | `EXPLORE` | Go2-1·Go2-2 모두 `(0, 0, 0)` 정지 |
| `EXPLORE` | `/sensor/temp.danger_zone == True` (≥60℃) | `AVOID_HAZARD` | Go2: `/nav/cmd_vel`, 보조 Go2: 대기 정지 |
| `EXPLORE` | `/victim/detected.detected == True` | `APPROACH_VICTIM` | Go2: `/nav/cmd_vel`, 보조 Go2: 대기 정지 |
| `AVOID_HAZARD` | `max_temp < 50.0` (안전거리 이탈) | `EXPLORE` (또는 `APPROACH_VICTIM`) | Go2: `/nav/cmd_vel` 속도 0.7배 감속 제한 |
| `APPROACH_VICTIM` | `victim.distance <= 1.8m` 도달 | `DISPATCH_SUPPORT` | Go2 정지 후 위치 유지, 보조 Go2 출동 개시(`/support/nav_cmd_vel` 전달) |
| `DISPATCH_SUPPORT` | 보조 Go2 조난자 안전 이격지점(`2.0m` 이내) 도착 | `REPORT_RESCUE` | Go2-1·Go2-2 정지 & 구조 물자 전달 완료 알람 |
| `REPORT_RESCUE` | 리셋(`RESET`) 명령 수신 시 | `IDLE` | 모두 `(0, 0, 0)` 정지 및 시뮬레이션 초기 리셋 |
| **모든 상태** | `/mission/override` (`EMERGENCY_STOP`) | `MANUAL_STOP` | 즉시 Go2-1·Go2-2 모두 `(0, 0, 0)` 강제 정지 |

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

## 8. V-Model 기반 5일(개발·시연) + Day 6~7(마무리) 실행 타임라인 & Git 규칙

### Git 브랜치 & 일일 2회 싱크 규칙
* `main`: 항상 `colcon build --symlink-install`이 통과하는 코드만 유지 (직접 push 금지, 매니저 리뷰 후 머지).
* **기능 카드 기반 짧은 브랜치:** 사람 고정 브랜치 대신 작업 카드 1개당 짧은 브랜치(`feat/thermal-map`, `feat/random-spawn`, `feat/support-dispatch` 등)를 생성해 당일 `main` 머지 후 삭제한다.
* **일일 2회 짧은 싱크:**
  * **13:30 (15분):** `rescue_interfaces` 변경 여부 및 노드 연결 상태 중간 점검.
  * **17:30 (30분):** 당일 구현 브랜치 PR 머지 및 전체 빌드/런치 통합 확인.
* **대용량 파일(`.usd`, `.pt`, `.onnx`, `.mcap`) 공유:** Git에 올리지 않으므로 `scripts/download_assets.sh`(또는 Git LFS)로 어느 PC에서든 한 번에 내려받을 수 있게 관리한다.

### 일일 마일스톤 (V-Model 매핑)
* **Day 1 — 요구사항(V-Left 상단) · 환경 자동화 · Walking Skeleton 관통:**
  * 오전(5h): `01_RESCUE_REQUIREMENTS.md`(Business/System Req, FR/NFR) 확정, 5대 PC `./scripts/setup_pc.sh` 실행, `rescue_interfaces` 빌드, AI 위임으로 `mock_sensor_pub.py`·스켈레톤·Launch 생성.
  * 오후(5h): **5인 공동 Isaac Lab RL 스프린트(3h)** + **5대 PC Walking Skeleton 1회 관통(1.5h)** (`run_team.sh`로 더미 통신·TF·QoS·서비스 호출 사전 검증 완료).
* **Day 2 — 상세 구현(V-Bottom) · Golden Rosbag · 페어 교대:**
  * 오전(5h): PC 1조(재난 씬 + 랜덤 스폰 + 보조 Go2 + **Golden `rosbag2` 녹화 배포**), PC 2조(Go2 험지 PPO 학습 + 추론기), 매니저(FSM 다중 로봇 조율·UI·로거 골격 및 일반 PC 연계 지원).
  * 오후(5h): **조 간 페어 교대/모브 세션** — `rosbag2` 리플레이 기반 `rescue_perception`(열화상+3D 역투영) & `rescue_navigation`(온도 척력 APF + 보조 Go2 경로) 구현 및 단위 테스트 통과.
* **Day 3 — 5대 PC 분산 통합(V-Right 하단) · 동적 랜덤 스폰 검증:**
  * 오전(5h): `run_team.sh` 기반 **5대 PC 실시간 분산 통합** (Go2 험지 주행 → 열화상 탐지 → 보조 Go2 출동 → PyQt5 UI 모니터링 End-to-End 완주).
  * 오후(5h): 조난자·화재 위치 **랜덤 스폰** 반복 테스트 및 Play/Stop 재현성 검증, 정량 비교 실험 3종 CSV 로깅 1차 구동.
* **Day 4 — 정량 비교 실험 3종 완료 · Feature Freeze · 안정화:**
  * 오전(5h): YAML/런치 인자 스위칭으로 정량 비교 실험 3종(각 5~10회 반복) 데이터 수집 → `docs/EXPERIMENT_RESULTS.md` 및 실패 원인·한계 분석 정리.
  * 오후(5h): **17:00 Feature Freeze(신규 기능 추가 중단)** 선언, `all_in_one.launch.py` 백업 모드 및 `git clone` 클린 환경 재현성 검증 완료.
* **Day 5 — 최종 통합 점검 · 현장 시연 · 원본 영상 녹화:**
  * 오전(5h): 시연 시나리오(랜덤 스폰 + Go2-1·Go2-2 협업 + 비상 정지/리셋) 리허설 및 최종 버그 픽스.
  * 오후(5h): **공식 시연 진행** 및 발표용 고화질 원본 영상 녹화(정상 완주, 실험 3종 비교 분할 화면, PyQt5 대시보드 클로즈업, README 최종 점검).
* **Day 6~7 — 영상 편집 · 발표 자료 · 챌린지 리포트 마무리:**
  * 시연 영상 편집(자막·지표 오버레이·배속 처리로 기능 직관성 강조).
  * 발표 PPT(문제 정의, V-Model 검증 결과, Flowchart, 시스템 아키텍처, 기술 스택, 정량 비교 그래프) 및 **챌린지 기술 리포트** 작성·최종 리허설.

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

---

## 11. 노션 평가 지표(110점 + 개인 조직역량) 대응 매트릭스

| 평가 영역 (배점) | 핵심 채점 기준 | 프로젝트 대응 구현 및 산출물 |
| :--- | :--- | :--- |
| **시스템 통합 및 동적 대응 (35점)** | 다중 PC 통신, **2대 이상 조율**, **랜덤 스폰**, 정량 검증·실패 분석 | `run_team.sh` 분산 실행, Go2(정찰)+보조 Go2(구조) 순차 조율 FSM, 랜덤 스폰 씬, CSV 3종 비교 및 `EXPERIMENT_RESULTS.md` 한계 분석 |
| **개별 로봇 제어 (25점)** | 제어 완수, 파라미터 튜닝 근거, 설계-구현 일치 | Isaac Lab Go2 험지 보행 + APF(인력/장애물/화재 척력) 수식·게인 튜닝 근거 문서화 |
| **디지털 트윈 설계·납품 (20점)** | 문제 정의·현실 반영도, **`git clone` 재현성**, 절대경로 제거 | `01_RESCUE_REQUIREMENTS.md`, `download_assets.sh` + 상대경로 강제, `README.md` 원클릭 재현 |
| **시뮬레이션 환경 (10점)** | 물리 속성, ROS 2 연동(`clock`, `tf`, 이미지), Play/Stop 재현 | Isaac Sim 물리/Fog/Seg 설정, `tf_static` 규격, 시드 고정 Play/Stop 재현성 검증 |
| **AI 비전 인식·활용 (10점)** | 인식 안정성, 개선 과정, 처리 효율(주기 제한) | `320x240 @ 15Hz` 제한, 모폴로지+3/5프레임 필터+EMA 스무딩 개선, 3D 역투영→제어 반영 |
| **발표·시연(5점) + 챌린지(5점)** | 시연(Day 5) + 영상 편집/PPT/기술 리포트(Day 6~7) | Day 5 현장 시연·고화질 원본 녹화, Day 6~7 편집 영상·V-Model PPT·RL/APF 챌린지 리포트 |
| **조직 역량 (개인별 15점)** | 시간/일정 준수, 소통·협업 태도, 문제 해결·피드백 반영 | 일일 2회 싱크(13:30/17:30), 2-2-1 순회 지원 및 페어 교차, 칸반 보드 투명 공유 |
