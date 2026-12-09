"""[L6 연습 문제] 큐브를 바라보는 로봇

로봇이 joint_1 을 돌려 큐브가 있는 쪽을 바라본다.
예제(L6_task_controller.py)의 메인 루프 구조는 그대로 두고 Task 와 Controller 만 바꾼다.
- Task: 파란 큐브를 (0.45, 0.2) 바닥 위에 한 변 0.0515 m 로 추가한다 (중심 높이 0.026 m)
- Task: 큐브 위치를 관측값에 넣는다
- Controller: 로봇(원점)에서 본 큐브 방향 각도로 joint_1 만 돌린다 (나머지 관절은 홈 자세)
- 60 프레임마다 큐브 위치(x, y)와 joint_1 각도를 출력한다

출력 예)  60 프레임 | 큐브 x  0.45 y  0.20 m | joint_1   24.0 deg

실행 (GPU PC):  isaac_python L6_practice_look_at_cube.py [로봇 USD 경로]
실행 (CPU PC):  python3 run_cpu_L6.py L6_practice_look_at_cube.py
"""

import sys
from pathlib import Path

# ============================================================
# 0. 로봇 USD 경로 확인 (앱을 켜기 전에: 없으면 오래 로딩한 뒤 꺼지는 대신 바로 알려준다)
# ============================================================
DEFAULT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"
ROBOT_USD = Path(sys.argv[1]).expanduser().resolve() if len(sys.argv) > 1 else DEFAULT_USD
if not ROBOT_USD.is_file():
    print(f"[ERROR] 로봇 USD 파일이 없습니다: {ROBOT_USD}")
    print("        m0609_rg2_d455.usd 위치를 인자로 주세요. 예) isaac_python L6_practice_look_at_cube.py ~/isaacpjt/M0609/robot/m0609_rg2_d455.usd")
    sys.exit(1)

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
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.api.objects import DynamicCuboid, GroundPlane
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_DEG = [0, 0, 90, 0, 90, 0]

CUBE_XY = (0.45, 0.2)           # 큐브 위치 (x, y) [m]
CUBE_SIZE = 0.0515              # 큐브 한 변 [m]
PRINT_EVERY = 60                # 몇 프레임마다 출력할지


# ------------------------------------------------------------
# (가) Task: 장면(바닥 + M0609 + 파란 큐브) + 시작 자세 + 관측값(관절 각도, 큐브 위치)
# ------------------------------------------------------------
class LookAtCubeTask(BaseTask):

    # 언제: 첫 world.reset() 때 한 번 / 할 일: 장면에 물체 추가
    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        # 로딩 단축: 에셋 서버에서 바닥을 받아 오지 않고 바로 평면을 만든다
        scene.add(GroundPlane(prim_path="/World/GroundPlane", size=10.0, color=np.array([0.5, 0.5, 0.5])))
        add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
        self._robot = scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
        self._cube = scene.add(DynamicCuboid(
            prim_path="/World/BlueCube",
            name="blue_cube",
            position=np.array([CUBE_XY[0], CUBE_XY[1], CUBE_SIZE / 2]),   # 중심 높이 0.026 m → 바닥 위
            scale=np.array([CUBE_SIZE, CUBE_SIZE, CUBE_SIZE]),
            color=np.array([0.0, 0.0, 1.0]),
        ))
        self._task_objects[self._robot.name] = self._robot
        self._task_objects[self._cube.name] = self._cube

    # 언제: 매 world.reset() 끝에 / 할 일: 홈 자세로 순간이동
    def post_reset(self):
        home = np.zeros(self._robot.num_dof)
        for name, angle in zip(ARM_JOINTS, np.radians(HOME_DEG)):
            home[self._robot.get_dof_index(name)] = angle
        self._robot.set_joint_positions(home)

    # 언제: world.get_observations() 를 부를 때 / 돌려줄 값: 관절 각도 + 큐브 위치
    def get_observations(self):
        cube_position, _ = self._cube.get_world_pose()
        return {
            self._robot.name: {"joint_positions": self._robot.get_joint_positions()},
            self._cube.name: {"position": cube_position},
        }

    def get_params(self):
        return {
            "robot_name": {"value": self._robot.name},
            "cube_name": {"value": self._cube.name},
        }


# ------------------------------------------------------------
# (나) Controller: 큐브 위치를 받아 joint_1 이 큐브 쪽을 보도록 명령을 계산한다
# ------------------------------------------------------------
class LookAtController(BaseController):
    """로봇(원점)에서 본 큐브 방향 각도 atan2(y, x) 로 joint_1 만 돌린다. 나머지 관절은 홈 자세"""

    def __init__(self, name, arm_indices):
        super().__init__(name)
        self._arm_indices = arm_indices
        self.reset()

    def reset(self):
        self.goal_deg = 0.0     # 지금 바라보려는 joint_1 각도 (deg)

    # 받는 값: 큐브 위치 (x, y, z) [m] / 돌려줄 값: ArticulationAction
    def forward(self, cube_position):
        x, y = float(cube_position[0]), float(cube_position[1])
        self.goal_deg = float(np.degrees(np.arctan2(y, x)))    # (0.45, 0.2) → 24.0 deg
        goal_arm = np.radians(HOME_DEG)
        goal_arm[0] = np.radians(self.goal_deg)
        return ArticulationAction(joint_positions=goal_arm, joint_indices=self._arm_indices)


# ------------------------------------------------------------
# (다) 등록과 준비
# ------------------------------------------------------------
world = World(stage_units_in_meters=1.0)
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
task = LookAtCubeTask(name="look_at_cube")
world.add_task(task)
world.reset()

params = task.get_params()
robot_name = params["robot_name"]["value"]
cube_name = params["cube_name"]["value"]
robot = world.scene.get_object(robot_name)
arm = [robot.get_dof_index(name) for name in ARM_JOINTS]
controller = LookAtController("look_at_controller", arm_indices=arm)

# ============================================================
# 3. 메인 루프 (예제와 같은 구조: 관측 → 계산 → 명령)
# ============================================================
reset_needed = False
frame = 0
while simulation_app.is_running():
    world.step(render=True)

    # 1) Stop 을 감지해 둔다
    if world.is_stopped() and not reset_needed:
        reset_needed = True
    if world.is_playing():
        # 2) Stop 다음 첫 Play 프레임: 장면과 컨트롤러를 함께 처음으로
        if reset_needed:
            world.reset()
            controller.reset()
            reset_needed = False
            frame = 0
            print("reset 완료: 처음부터 다시 시작")
        frame += 1
        # 3) 관측 (Task)
        observations = world.get_observations()
        current_arm = observations[robot_name]["joint_positions"][arm]
        cube_position = observations[cube_name]["position"]
        # 4) 계산 (Controller)
        action = controller.forward(cube_position)
        # 5) 명령
        robot.apply_action(action)

        if frame % PRINT_EVERY == 0:
            print(f"{frame} 프레임 | 큐브 x {cube_position[0]:5.2f} y {cube_position[1]:5.2f} m | "
                  f"joint_1 {np.degrees(current_arm[0]):6.1f} deg")

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
