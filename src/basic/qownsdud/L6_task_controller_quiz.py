"""[L6 연습] Task 에 큐브 추가 & 큐브 방향(atan2)으로 joint_1 회전"""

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
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.api.objects import DynamicCuboid
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ROBOT_USD = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_DEG = [0, 0, 90, 0, 90, 0]

CUBE_INIT_POS = np.array([0.42, 0.2, 0.026])
CUBE_SIZE = 0.0515


# ------------------------------------------------------------
# (가) Task: 바닥 + M0609 + 큐브 생성, 시작 자세, 관측값 반환
# ------------------------------------------------------------
class RobotEnvTask(BaseTask):
    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        scene.add_default_ground_plane()

        # 로봇 추가
        add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
        self._robot = scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
        self._task_objects[self._robot.name] = self._robot

        # 1. 요구사항 1: (0.42, 0.2, 0.026) 위치에 한 변 0.0515m 큐브 추가
        self._cube = scene.add(
            DynamicCuboid(
                prim_path="/World/TargetCube",
                name="target_cube",
                position=CUBE_INIT_POS,
                size=CUBE_SIZE,
                color=np.array([1.0, 0.2, 0.2]),
            )
        )
        self._task_objects[self._cube.name] = self._cube

    def post_reset(self):
        # 로봇 홈 자세 초기화
        home = np.zeros(self._robot.num_dof)
        for name, angle in zip(ARM_JOINTS, np.radians(HOME_DEG)):
            home[self._robot.get_dof_index(name)] = angle
        self._robot.set_joint_positions(home)

        # Stop -> Play 재시작 시 큐브도 원래 자리 및 속도 0으로 초기화
        self._cube.set_world_pose(position=CUBE_INIT_POS)
        self._cube.set_linear_velocity(np.zeros(3))
        self._cube.set_angular_velocity(np.zeros(3))

    # 2. 요구사항 2: 큐브 위치를 관측값에 추가
    def get_observations(self):
        cube_pos, _ = self._cube.get_world_pose()
        return {
            self._robot.name: {"joint_positions": self._robot.get_joint_positions()},
            self._cube.name: {"position": cube_pos},
        }

    def get_params(self):
        return {
            "robot_name": {"value": self._robot.name},
            "cube_name": {"value": self._cube.name},
        }


# ------------------------------------------------------------
# (나) Controller: 원점(0,0)에서 본 큐브 방향 각도로 joint_1만 회전
# ------------------------------------------------------------
class LookAtCubeController(BaseController):
    def __init__(self, name, arm_indices):
        super().__init__(name)
        self._arm_indices = arm_indices
        self.reset()

    def reset(self):
        self.goal_deg = 0.0

    # 3. 요구사항 3: atan2(y, x)로 목표 각도 계산 후 joint_1만 변경
    def forward(self, cube_position):
        target_rad = np.arctan2(cube_position[1], cube_position[0])
        self.goal_deg = np.degrees(target_rad)

        goal_arm = np.radians(HOME_DEG).copy()
        goal_arm[0] = target_rad
        return ArticulationAction(joint_positions=goal_arm, joint_indices=self._arm_indices)


# ------------------------------------------------------------
# (다) 등록과 준비
# ------------------------------------------------------------
world = World(stage_units_in_meters=1.0)
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

task = RobotEnvTask(name="robot_env")
world.add_task(task)
world.reset()

params = task.get_params()
robot_name = params["robot_name"]["value"]
cube_name = params["cube_name"]["value"]

robot = world.scene.get_object(robot_name)
arm = [robot.get_dof_index(name) for name in ARM_JOINTS]
controller = LookAtCubeController("look_at_cube_controller", arm_indices=arm)

# ============================================================
# 3. 메인 루프
# ============================================================
reset_needed = False
frame_count = 0

while simulation_app.is_running():
    world.step(render=True)

    if world.is_stopped() and not reset_needed:
        reset_needed = True

    if world.is_playing():
        if reset_needed:
            world.reset()
            controller.reset()
            frame_count = 0
            reset_needed = False
            print("reset 완료: 처음부터 다시 시작")

        frame_count += 1

        # 관측
        observations = world.get_observations()
        current_arm = observations[robot_name]["joint_positions"][arm]
        cube_pos = observations[cube_name]["position"]

        # 계산 및 명령
        action = controller.forward(cube_pos)
        robot.apply_action(action)

        # 4. 요구사항 4: 60프레임마다 큐브 위치(x, y)와 joint_1 각도 출력
        if frame_count % 60 == 0:
            joint_1_deg = np.degrees(current_arm[0])
            print(f"{frame_count} 프레임 | 큐브 x {cube_pos[0]:6.2f} y {cube_pos[1]:6.2f} m | joint_1 {joint_1_deg:6.1f} deg")

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()