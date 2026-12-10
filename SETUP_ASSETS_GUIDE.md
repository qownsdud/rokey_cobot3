# `cobot3_ws` 환경 구축 및 Git 미포함 파일 준비 가이드

이 문서는 GitHub 저장소(`qownsdud/rokey_cobot3`, `cobot3_ws` 브랜치)에 `.gitignore`로 인해 올라가지 않은 파일들을 다른 PC에서 동일하게 준비하고, 작업 환경을 세팅하기 위한 가이드입니다.

---

## 1. 기준 PC 환경 사양

새 PC에서도 아래 버전을 맞추는 것을 권장합니다.

| 항목 | 버전 / 경로 | 비고 |
| :--- | :--- | :--- |
| **OS** | Linux (Ubuntu 24.04 권장) | ROS 2 Jazzy 지원 환경 |
| **ROS 2** | **Jazzy** (`/opt/ros/jazzy`) | `rmw_fastrtps_cpp` 사용 |
| **Isaac Sim** | **5.1.0-rc.19** (`~/isaacsim`) | `5.1.0-rc.19+release.26219.9c81211b.gl` |
| **Python** | Isaac Sim 내장 Python 3.11 (`~/isaacsim/python.sh`) | `go2_*.py` 실행 시 사용 |
| **워크스페이스 경로** | `/home/rokey/cobot3_ws` | 일부 스크립트에 절대 경로 하드코딩됨 |

> [!IMPORTANT]
> `isaacpjt/Go2/go2_*.py` 파일들은 `POLICY_PATH = Path("/home/rokey/cobot3_ws/isaacpjt/Go2/policies/...")` 형태로 절대 경로를 사용합니다. 새 PC의 사용자 계정이 `rokey`가 아니라면 경로를 동일하게 맞추거나 각 `.py` 파일의 `POLICY_PATH`를 수정해야 합니다.

---

## 2. Git에 올라가지 않은 파일 전체 목록

`.gitignore`에 의해 제외된 파일들은 성격에 따라 크게 4가지로 나뉩니다.

### A. Go2 강화학습 정책 모델 (`*.pt`, 총 약 14.6 MB)
실행 스크립트에서 직접 로드하는 PyTorch 정책 체크포인트입니다.

| 파일 경로 | 크기 | 사용하는 스크립트 | 준비 방법 |
| :--- | :---: | :--- | :--- |
| `isaacpjt/Go2/policies/flat/model_500.pt` | 4.4 MB | `go2_walk_run.py`, `go2_rough_avoid.py` | 원본 PC 복사 또는 Isaac Lab 학습 |
| `isaacpjt/Go2/policies/rough/policy.pt` | 1.2 MB | `go2_real_rough.py`, `go2_rough_raycast.py` | 원본 PC 복사 또는 Isaac Lab 학습 |
| `isaacpjt/Go2/policies/parkour/model_11000.pt` | 9.0 MB | Parkour 정책용 | 원본 PC 복사 또는 Isaac Lab 학습 |

### B. M0609 로봇 · 센서 · 씬 USD 에셋 (`*.usd`, 총 약 23.5 MB)
GitHub에는 URDF, Xacro, 메시(`.dae`, `.stl`), 텍스처(`.png`)만 올라가 있으며, `.usd` 파일은 제외되어 있습니다.

1. **M0609 로봇 USD (`isaacpjt/M0609/robot/`)**
   * `m0609/urdf/m0609/m0609.usd` (1.5 KB)
   * `m0609/urdf/m0609/configuration/m0609_{base,physics,robot,sensor}.usd` (총 ~4.1 MB)
   * `m0609_rg2/m0609_rg2.usd` (1.5 KB)
   * `m0609_rg2/configuration/m0609_rg2_{base,physics,robot,sensor}.usd` (총 ~15 MB)
   * `m0609_rg2/assignment1.usd` (4.4 KB)
   * `m0609_rg2_d455.usd` (7.3 KB) — `m0609_rg2` + `rsd455` 조합 모델
   * `rsd455.usd` (3.4 KB) & `rsd455/rsd455.usd` (4.3 MB) — Intel RealSense D455 센서 (Isaac Sim 5.1 기본 에셋에서 Collect됨)

2. **프롭(블록) USD (`isaacpjt/M0609/props/red_block/`)**
   * `basic_block.usd` (19 KB)
   * `red_block.usd` (4.7 KB)
   * `Materials/Materials.usd` (3.8 KB)
   * `Materials/.thumbs/Materials.thumb.usd` (3.0 KB)

3. **작업 씬 USD (`isaacpjt/M0609/scenes/`)**
   * `pick_place_cube.usd` (7.3 KB)
   * `pick_place_cube_ros.usd` (13 KB)

### C. ROS 2 Colcon 빌드 산출물 (`build/`, `install/`, `log/`)
* `colcon build` 실행 시 자동 생성되는 디렉토리입니다. Git에 올리지 않고 새 PC에서 직접 빌드하여 생성합니다.

### D. Python 캐시 및 IDE 설정 (`__pycache__/`, `*.pyc`, `.vscode/`, `.claude/`)
* `isaacpjt/Go2/__pycache__/go2_walk_run.cpython-311.pyc` 등 — Python/Isaac Sim 실행 시 자동 생성되므로 별도 복사가 필요 없습니다.

---

## 3. 새 PC 세팅 절차 (단계별 가이드)

### Step 1. 필수 소프트웨어 설치
1. **ROS 2 Jazzy**를 `/opt/ros/jazzy`에 설치합니다.
2. **NVIDIA Isaac Sim 5.1.0**을 `~/isaacsim` 경로에 설치합니다.
3. *(Go2 스크립트 실행 시)* Isaac Sim 실행 중 `get_assets_root_path()`로 NVIDIA S3(`omniverse-content-production.s3-us-west-2.amazonaws.com`)에서 `go2.usd`, `default_environment.usd`, `pallet.usd` 등을 불러오므로 **인터넷 연결**이 필요합니다.

### Step 2. 쉘 환경변수 설정 (`~/.bashrc`)
기준 PC의 `~/.bashrc` 하단 설정과 동일하게 추가합니다.

```bash
export ROS_DOMAIN_ID=101
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/.ros/fastdds_whitelist.xml

# ---------- ROS2 소싱 (필요할 때만 실행) ----------
alias ros_set='source /opt/ros/jazzy/setup.bash'

# ---------- Isaac Sim ----------
alias isaac='"$HOME/isaacsim/isaac-sim.sh"'
alias isaac_python='"$HOME/isaacsim/python.sh"'

# ---------- Isaac Sim ROS2 Bridge 경로 ----------
isaac_ros() {
    ISAAC_ROS_LIB="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib"

    if [[ ":$LD_LIBRARY_PATH:" == *":$ISAAC_ROS_LIB:"* ]]; then
        echo "이미 등록됨: $ISAAC_ROS_LIB"
    else
        export LD_LIBRARY_PATH="$LD_LIBRARY_PATH:$ISAAC_ROS_LIB"
        echo "등록 완료: $ISAAC_ROS_LIB"
    fi
}
```

적용:
```bash
source ~/.bashrc
```

> [!NOTE]
> `FASTRTPS_DEFAULT_PROFILES_FILE`을 사용하는 경우 `~/.ros/fastdds_whitelist.xml` 파일도 필요에 따라 함께 복사하거나, 사용하지 않는다면 해당 `export` 줄을 주석 처리하세요.

### Step 3. GitHub 저장소 클론
```bash
git clone -b cobot3_ws https://github.com/qownsdud/rokey_cobot3.git ~/cobot3_ws
cd ~/cobot3_ws
```

### Step 4. Git 미포함 에셋(`.pt`, `.usd`) 배치

#### 방법 1: 기존 PC에서 에셋만 추출해 복사하기 (권장, 약 38 MB)
기존 PC에서 아래 명령으로 Git에 없는 `.pt` / `.usd` 파일만 정확히 묶을 수 있습니다.

```bash
# [기존 PC에서 실행]
cd ~/cobot3_ws
tar -czvf ~/cobot3_ws_missing_assets.tar.gz \
  isaacpjt/Go2/policies/flat/model_500.pt \
  isaacpjt/Go2/policies/rough/policy.pt \
  isaacpjt/Go2/policies/parkour/model_11000.pt \
  $(find isaacpjt/M0609 -name "*.usd")
```

생성된 `cobot3_ws_missing_assets.tar.gz`를 USB, `scp`, Google Drive 등으로 새 PC에 옮긴 뒤 워크스페이스 루트에서 압축을 해제합니다.

```bash
# [새 PC에서 실행]
cd ~/cobot3_ws
tar -xzvf ~/cobot3_ws_missing_assets.tar.gz
```

#### 방법 2: 파일이 없을 때 직접 재생성하기
기존 PC에 접근할 수 없는 경우, 아래 방법으로 대체/재생성해야 합니다.
1. **M0609 USD 재생성**: Isaac Sim 실행 → `File > Import`로 Git에 포함된 URDF를 임포트하여 저장
   * `isaacpjt/M0609/robot/m0609/urdf/m0609.urdf` → `m0609.usd`
   * `isaacpjt/M0609/robot/m0609_rg2.urdf` → `m0609_rg2.usd`
2. **RealSense D455 USD**: Isaac Sim Content Browser에서 `Isaac/Sensors/Intel/RealSense/rsd455.usd`를 `isaacpjt/M0609/robot/rsd455/`로 Collect/저장
3. **Go2 `.pt` 정책 파일**: Isaac Lab 환경에서 `flat`, `rough`, `parkour` 태스크를 학습한 체크포인트를 해당 경로에 배치

### Step 5. ROS 2 워크스페이스 빌드 및 동작 확인

```bash
cd ~/cobot3_ws
ros_set
colcon build
```

정상 배치 여부를 확인하려면 아래 스크립트로 테스트합니다.

```bash
# Go2 보행 테스트
isaac_python ~/cobot3_ws/isaacpjt/Go2/go2_walk_run.py

# M0609 기본 실행 테스트
isaac_python ~/cobot3_ws/isaacpjt/M0609/basic/L0_standalone_basic.py
```
