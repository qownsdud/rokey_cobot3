"""[L4 예제] M0609 로봇 불러오기와 관절 제어

실행: isaac_python L4_robot_joints.py
"""

import sys
from pathlib import Path

# ============================================================
# 0. 로봇 USD 경로 확인 (앱을 켜기 전에: 없으면 오래 로딩한 뒤 꺼지는 대신 바로 알려준다)
#    사용법: isaac_python L4_robot_joint.py [로봇 USD 경로]
# ============================================================
DEFAULT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"  # isaacpjt/M0609/robot
ROBOT_USD = Path(sys.argv[1]).expanduser().resolve() if len(sys.argv) > 1 else DEFAULT_USD
if not ROBOT_USD.is_file():
    print(f"[ERROR] 로봇 USD 파일이 없습니다: {ROBOT_USD}")
    print("        m0609_rg2_d455.usd 위치를 인자로 주세요. 예) isaac_python L4_robot_joint.py ~/isaacpjt/M0609/robot/m0609_rg2_d455.usd")
    sys.exit(1)
print("로봇 USD:", ROBOT_USD)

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
from isaacsim.core.api.objects import GroundPlane
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

world = World(stage_units_in_meters=1.0)
# 로딩 단축: add_default_ground_plane() 은 Isaac 에셋 서버에서 바닥 USD 를 받아 오느라 느리다.
# GroundPlane 은 에셋 없이 바로 평면을 만든다.
world.scene.add(GroundPlane(prim_path="/World/GroundPlane", size=10.0, color=np.array([0.5, 0.5, 0.5])))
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
# ===========================================================
# =
MOVE_FRAME = 100  # 이 프레임에 모터 목표를 보낸다 (그 전까지는 순간이동한 자세 그대로)
END_FRAME = 150  # 이 프레임까지 출력한다 (joint_1 이 -45 deg 에 도착하는 데 약 37 프레임 걸림)

frame = 0
while simulation_app.is_running():
    world.step(render=True)
    frame += 1
    if frame == MOVE_FRAME:  # (라) 모터 목표: joint_1 -45 deg, 그리퍼 닫기
        target = start.copy()
        target[arm] = np.radians([-45, 0, 90, 0, 90, 0])  # 팔
        target[finger] = 0.9                              # 그리퍼 닫기 (0.9 rad)
        print("모터 목표 명령 target (관절 12개, rad):", np.round(target, 3).tolist())
        robot.apply_action(ArticulationAction(joint_positions=target))
    if MOVE_FRAME <= frame <= END_FRAME:  # 목표를 보낸 뒤 매 프레임 출력
        q = robot.get_joint_positions()
        print(f"{frame} 프레임 | joint_1 {np.degrees(q[arm[0]]):6.1f} deg | 그리퍼 {abs(q[finger]):.2f} rad")

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
