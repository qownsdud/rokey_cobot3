
    
  
"""L6 연습: M0609의 첫 번째 관절을 큐브 방향으로 돌린다."""
import argparse
import sys
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--robot-usd", type=Path,
                    default=(Path(__file__).resolve().parents[4]
                             / "isaacpjt" / "M0609" / "robot"
                             / "m0609_rg2_d455.usd"))
args, kit_args = parser.parse_known_args()
sys.argv[1:] = kit_args
ROBOT_USD = args.robot_usd.expanduser().resolve()
if not ROBOT_USD.is_file():
    parser.error(f"USD 파일을 확인하세요: {ROBOT_USD}")

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.api.objects import DynamicCuboid
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ARM_JOINTS = [f"joint_{i}" for i in range(1, 7)]
HOME_RAD = np.radians([0, 0, 90, 0, 90, 0])


class RobotEnvTask(BaseTask):
    """World가 호출하는 장면 생성, 홈 자세 복원, 관측 함수."""

    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        scene.add_default_ground_plane()
        prim_path = "/World/m0609_rg2_d455"
        add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path=prim_path)
        self._robot = scene.add(SingleArticulation(prim_path=prim_path, name="m0609"))
        self._cube = scene.add(DynamicCuboid(
            prim_path="/World/Cube", name="cube", size=0.0515,
            position=np.array([0.45, 0.20, 0.026]), color=np.array([0., 0., 1.]),
        ))
        for obj in (self._robot, self._cube):
            self._task_objects[obj.name] = obj

    def post_reset(self):
        home = np.zeros(self._robot.num_dof)
        for name, angle in zip(ARM_JOINTS, HOME_RAD):
            home[self._robot.get_dof_index(name)] = angle
        self._robot.set_joint_positions(home)

    def get_observations(self):
        position, _ = self._cube.get_world_pose()
        return {
            self._robot.name: {"joint_positions": self._robot.get_joint_positions()},
            self._cube.name: {"position": position},
        }

    def get_params(self):
        return {"robot_name": {"value": self._robot.name},
                "cube_name": {"value": self._cube.name}}


class LookAtCubeController(BaseController):
    def __init__(self, name, arm_indices):
        super().__init__(name)
        self._arm_indices = arm_indices

    def forward(self, cube_position):
        # 로봇 베이스가 원점이고 정면이 +X이므로 XY 방향각을 그대로 사용한다.
        target = HOME_RAD.copy()
        target[0] = np.arctan2(cube_position[1], cube_position[0])
        return ArticulationAction(joint_positions=target, joint_indices=self._arm_indices)

    def reset(self):
        """매 프레임 현재 큐브 위치로 계산하므로 초기화할 내부 상태가 없다."""


def main():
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
    controller = LookAtCubeController("look_at_cube", arm)
    reset_needed = False
    frame = 0

    while simulation_app.is_running():
        world.step(render=True)
        if world.is_stopped():
            reset_needed = True
        if not world.is_playing():
            continue
        if reset_needed:
            world.reset()
            controller.reset()
            frame = 0
            reset_needed = False
            print("reset 완료: 처음부터 다시 시작")
            continue

        observations = world.get_observations()
        position = observations[cube_name]["position"]
        robot.apply_action(controller.forward(position))
        frame += 1
        if frame % 60 == 0:
            joint_deg = np.degrees(observations[robot_name]["joint_positions"][arm[0]])
            print(f"{frame} 프레임 | 큐브 x {position[0]:5.2f} y {position[1]:5.2f} m "
                  f"| joint_1 {joint_deg:6.1f} deg")


try:
    main()
finally:
    simulation_app.close()

