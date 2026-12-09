"""[간단 테스트] 외부 파일 없이 내장 로봇으로 게인 및 30도 왕복 움직임 테스트

실행: isaac_python test_quick_robot.py
"""

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 2. Isaac 모듈 import (앱을 켠 뒤에)
# ============================================================
import math
import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.prims import Articulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.storage.native import get_assets_root_path

RENDERING_DT = 1.0 / 60.0

# 월드 및 시간 설정 (L2 예제와 동일 구조)
world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 120.0, rendering_dt=RENDERING_DT)
world.scene.add_default_ground_plane()
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

# Isaac Sim 기본 내장 로봇(Franka) 경로 가져오기 (별도 파일 수정 불필요)
assets_root_path = get_assets_root_path()
robot_usd_path = assets_root_path + "/Isaac/Robots/FrankaRobotics/FrankaPanda/franka.usd"

# 장면에 로봇 불러오기 및 등록
add_reference_to_stage(usd_path=robot_usd_path, prim_path="/World/Franka")
robot = world.scene.add(Articulation(prim_path="/World/Franka", name="franka_robot"))

world.reset()

# 초기 게인(Stiffness, Damping) 확인
kps, kds = robot.get_gains()
print("적용된 Stiffness:", np.round(kps[:7], 1))
print("적용된 Damping  :", np.round(kds[:7], 2))

# ============================================================
# 3. 메인 루프 (0~3초간 30도 왕복 운동 -> 이후 정지)
# ============================================================
frame = 0
target_amp = math.radians(30.0)  # 30도

while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    # 180프레임(3초)까지는 0도~30도 왕복, 이후 0도 정지
    if frame <= 180:
        target_angle = target_amp * abs(math.sin(frame * 0.05))
    else:
        target_angle = 0.0

    # 로봇 팔 관절(앞 7개)에 목표 각도 명령 전달
    target_positions = np.zeros(robot.num_dof)
    target_positions[:7] = target_angle
    robot.apply_action(ArticulationAction(joint_positions=target_positions))

    # 30프레임(0.5초)마다 상태 출력
    if frame % 30 == 0 and frame <= 240:
        curr_deg = np.degrees(robot.get_joint_positions()[0])  # 1번 관절 각도
        curr_vel = robot.get_joint_velocities()[0]             # 1번 관절 속도
        print(
            f"프레임 {frame:3d} ({frame * RENDERING_DT:.1f}초) | "
            f"목표: {math.degrees(target_angle):4.1f}° | "
            f"1번관절 각도: {curr_deg:5.1f}° | 속도: {curr_vel:5.2f}"
        )

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()