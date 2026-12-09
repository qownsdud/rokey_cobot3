"""[L4 연습 문제] 고개 젓는 로봇

로봇이 홈 자세에서 출발해, 바닥 회전 관절(joint_1)로 좌우 45 deg 를 계속 오가게 만든다.
- 왼쪽(-45 deg)으로 갈 때는 그리퍼를 닫고, 오른쪽(45 deg)으로 갈 때는 연다
- 한쪽에 도착한 것을 확인한 뒤에 반대쪽으로 출발한다
- 도착할 때마다 몇 번째 프레임에 도착했는지 출력한다

실행: isaac_python L4_practice_shake_head.py   (창을 닫으면 종료)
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

ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"  # L4 예제와 같은 경로

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
robot = world.scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
world.reset()  # reset 후에 관절 정보를 읽을 수 있다

arm = [robot.get_dof_index(f"joint_{i}") for i in range(1, 7)]
finger = robot.get_dof_index("finger_joint")

# ------------------------------------------------------------
# 설정값
# ------------------------------------------------------------
HOME_ARM_DEG = [0, 0, 90, 0, 90, 0]   # 홈 자세 (joint_1 = 0 deg)
GRIPPER_OPEN = 0.0                    # 그리퍼 열기 [rad]
GRIPPER_CLOSE = 0.9                   # 그리퍼 닫기 [rad]

# 목표 두 개: (이름, joint_1 각도 deg, 그리퍼 값)
GOALS = [
    ("왼쪽", -45.0, GRIPPER_CLOSE),   # 왼쪽으로 갈 때는 닫는다
    ("오른쪽", 45.0, GRIPPER_OPEN),   # 오른쪽으로 갈 때는 연다
]

POS_TOL_DEG = 0.5      # 목표 각도와 이 값보다 가까우면 도착 후보
VEL_TOL_DEG = 1.0      # joint_1 속도가 이 값[deg/s]보다 작아야 도착으로 인정 (지나쳤다 돌아오는 경우 방지)

# 홈 자세로 순간이동 (그리퍼 열림)
home = np.zeros(robot.num_dof)
home[arm] = np.radians(HOME_ARM_DEG)
home[finger] = GRIPPER_OPEN
robot.set_joint_positions(home)
print("홈 자세에서 출발합니다.")


def send_goal(goal_index):
    """goal_index 번째 목표(joint_1 각도 + 그리퍼)를 모터 목표로 보낸다."""
    name, joint1_deg, gripper = GOALS[goal_index]
    target = home.copy()
    target[arm[0]] = np.radians(joint1_deg)
    target[finger] = gripper
    robot.apply_action(ArticulationAction(joint_positions=target))
    state = "닫기" if gripper == GRIPPER_CLOSE else "열기"
    print(f"→ {name}({joint1_deg:+.0f} deg)으로 출발, 그리퍼 {state}")


def arrived(goal_index):
    """joint_1 이 목표 각도에 가깝고, 거의 멈춰 있으면 도착으로 본다."""
    _, joint1_deg, _ = GOALS[goal_index]
    q = robot.get_joint_positions()
    dq = robot.get_joint_velocities()
    pos_err = abs(np.degrees(q[arm[0]]) - joint1_deg)
    speed = abs(np.degrees(dq[arm[0]]))
    return pos_err < POS_TOL_DEG and speed < VEL_TOL_DEG


# ============================================================
# 3. 메인 루프 (창이 열려 있는 동안 한 프레임씩 진행)
# ============================================================
goal_index = 0         # 처음에는 왼쪽부터
arrive_count = 0
send_goal(goal_index)

frame = 0
while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    if not world.is_playing():   # 창에서 Stop/Pause 를 누른 경우에는 판단하지 않는다
        continue

    if arrived(goal_index):
        arrive_count += 1
        name, joint1_deg, _ = GOALS[goal_index]
        q = robot.get_joint_positions()
        print(
            f"[도착 {arrive_count}회] {frame} 프레임 | {name}({joint1_deg:+.0f} deg) | "
            f"joint_1 {np.degrees(q[arm[0]]):6.1f} deg | 그리퍼 {abs(q[finger]):.2f} rad"
        )
        goal_index = 1 - goal_index  # 0 ↔ 1 반대쪽으로
        send_goal(goal_index)

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
