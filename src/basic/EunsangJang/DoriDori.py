"""[L4 예제] M0609 로봇 불러오기와 관절 제어

실행: isaac_python L4_robot_joints.py
"""

from pathlib import Path

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 2. Isaac 모듈 import (앱을 켠 뒤에)
# ============================================================
import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

script_dir = Path(__file__).resolve().parent
ROBOT_USD_CANDIDATES = (
    Path(__file__).resolve().parents[4]
    / "isaacpjt" / "M0609" / "robot" / "m0609_rg2_d455.usd",
    script_dir / "robot" / "m0609_rg2_d455.usd",
    script_dir.parent / "robot" / "m0609_rg2_d455.usd",
    script_dir.parents[2] / "robot" / "m0609_rg2_d455.usd",
    Path.home() / "cobot3_ws" / "isaacpjt" / "M0609" / "robot" / "m0609_rg2_d455.usd",
)
ROBOT_USD = next((path for path in ROBOT_USD_CANDIDATES if path.is_file()), None)
if ROBOT_USD is None:
    raise FileNotFoundError(
        "m0609_rg2_d455.usd was not found. Copy it to the course robot folder, "
        "for example ~/cobot3_ws/isaacpjt/M0609/robot/"
    )

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
# 조명: 화면 위 Lighting 메뉴에서 "Default" 를 고른 것과 같다
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

# (가) 로봇 USD 참조: 파일의 기본 prim(로봇)을 /World/m0609_rg2_d455 에 넣는다
add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
robot = world.scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
world.reset()  # reset 후에 관절 정보를 읽을 수 있다

# (나) 관절 정보
print("관절 개수:", robot.num_dof)
for index, name in enumerate(robot.dof_names):
    print(f"  {index:2d} {name}")
arm = [robot.get_dof_index(f"joint_{i}") for i in range(1, 7)]
finger = robot.get_dof_index("finger_joint")
print("arm (팔 관절 6개가 관절 배열의 몇 번째인지):", arm)
print("finger (그리퍼가 관절 배열의 몇 번째인지):", finger)

# (다) 순간이동: joint_1 45 deg, 그리퍼 열기
start = np.zeros(robot.num_dof)
start[arm] = np.radians([45, 0, 90, 0, 90, 0])  # 팔
start[finger] = 0.0                             # 그리퍼 열기 (0.0 rad)
print("순간이동 명령 start (관절 12개, rad):", np.round(start, 3).tolist())
robot.set_joint_positions(start)
q = robot.get_joint_positions()
print(f"순간이동 후 | joint_1 {np.degrees(q[arm[0]]):6.1f} deg | 그리퍼 {abs(q[finger]):.2f} rad")


# ============================================================
# 3. 메인 루프 (창이 열려 있는 동안 한 프레임씩 진행)
# ============================================================
MOVE_FRAME = 100  # 이 프레임부터 움직인다 (그 전까지는 순간이동한 자세 그대로)
MOVE_DURATION_FRAMES = 120  # 목표 자세까지 걸리는 최소 프레임 수 (60 FPS 기준 약 2초)

frame = 0
waiting_for_arrival = False
arrival_tolerance_deg = 2.0
current_target_deg = -45.0
motion_start = None
motion_target = None
motion_start_frame = None

while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    if frame == MOVE_FRAME:  # (라) 모터 목표: joint_1 -45 deg, 그리퍼 닫기
        target = start.copy()
        target[arm] = np.radians([-45, 0, 90, 0, 90, 0])  # 팔
        target[finger] = 0.9                              # 그리퍼 닫기 (0.9 rad)
        print("모터 목표 명령 target (관절 12개, rad):", np.round(target, 3).tolist())
        motion_start = robot.get_joint_positions().copy()
        motion_target = target
        motion_start_frame = frame
        waiting_for_arrival = True

    if MOVE_FRAME <= frame:
        if waiting_for_arrival:
            progress = min((frame - motion_start_frame + 1) / MOVE_DURATION_FRAMES, 1.0)
            commanded_positions = motion_start + (motion_target - motion_start) * progress
            robot.apply_action(ArticulationAction(joint_positions=commanded_positions))

        q = robot.get_joint_positions()
        joint_1_deg = np.degrees(q[arm[0]])

        if (
            waiting_for_arrival
            and progress >= 1.0
            and abs(joint_1_deg - current_target_deg) <= arrival_tolerance_deg
        ):
            print(f"{frame} 프레임 | joint_1 {joint_1_deg:6.1f} deg, {int(current_target_deg)} deg 도착")

            # 한쪽에 도착한 뒤에만 반대쪽 모터 목표를 보낸다.
            current_target_deg = 45.0 if current_target_deg == -45.0 else -45.0
            target = start.copy()
            target[arm] = np.radians([current_target_deg, 0, 90, 0, 90, 0])
            target[finger] = 0.0 if current_target_deg == 45.0 else 0.9
            motion_start = q.copy()
            motion_target = target
            motion_start_frame = frame

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
