"""L6 파일들을 GPU·Isaac Sim·로봇 없이 CPU 에서 실행한다

isaacsim / omni 모듈을 가짜(fake)로 바꿔 끼우고 L6 파일을 그대로 실행한다.
가짜 World 는 Task 등록 → reset 때 set_up_scene/post_reset 호출 → get_observations 흐름을 흉내 내고,
가짜 로봇은 스프링-댐퍼 모델로 목표 각도를 따라간다. (화면 없음, 로그만 출력)

실행:
    cd src/basic/baeksewoong
    python3 run_cpu_L6.py                                   # L6 예제, 실제 속도(60Hz)로 계속 (Ctrl+C 로 종료)
    python3 run_cpu_L6.py --fast 1200                       # 기다림 없이 1200 프레임만 빠르게
    python3 run_cpu_L6.py L6_practice_look_at_cube.py       # 연습 문제 (큐브 바라보기)
    python3 run_cpu_L6.py L6_practice_look_at_cube.py --fast 600
"""

import runpy
import sys
import tempfile
import time
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DEFAULT_SCRIPT = HERE / "L6_task_controller.py"
DT = 1.0 / 60.0

# --fast N: 기다림 없이 N 프레임만 실행 (None 이면 실제 속도로 끝없이)
FAST_FRAMES = None

# M0609 + RG2 를 흉내 낸 12개 관절
DOF_NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6",
             "finger_joint", "left_inner_knuckle_joint", "right_inner_knuckle_joint",
             "right_outer_knuckle_joint", "left_inner_finger_joint", "right_inner_finger_joint"]


# ============================================================
# 가짜 Isaac Sim
# ============================================================
class ArticulationAction:
    def __init__(self, joint_positions=None, joint_velocities=None, joint_efforts=None, joint_indices=None):
        self.joint_positions = joint_positions
        self.joint_indices = joint_indices


class FakeRobot:
    """목표 위치로 끌려가는 스프링-댐퍼 관절."""

    KP = (2 * np.pi * 1.0) ** 2          # 고유 진동수 1 Hz
    KD = 2 * 0.7 * (2 * np.pi * 1.0)     # 감쇠비 0.7

    def __init__(self, prim_path, name):
        self.name = name
        self.dof_names = list(DOF_NAMES)
        self.num_dof = len(DOF_NAMES)
        self.q = np.zeros(self.num_dof)
        self.dq = np.zeros(self.num_dof)
        self.target = self.q.copy()

    def get_dof_index(self, name):
        return self.dof_names.index(name)

    def set_joint_positions(self, q):
        self.q = np.array(q, dtype=float)
        self.dq = np.zeros(self.num_dof)
        self.target = self.q.copy()

    def get_joint_positions(self):
        return self.q.copy()

    def get_joint_velocities(self):
        return self.dq.copy()

    def apply_action(self, action):
        values = np.asarray(action.joint_positions, dtype=float)
        if action.joint_indices is None:
            self.target = values.copy()
        else:                                    # joint_indices 에 적힌 관절만 바꾸고 나머지는 그대로
            self.target[list(action.joint_indices)] = values

    def physics_step(self):
        acc = self.KP * (self.target - self.q) - self.KD * self.dq
        self.dq = self.dq + acc * DT
        self.q = self.q + self.dq * DT


class FakeCuboid:
    """제자리에 놓여 있는 큐브 (위치만 돌려준다)."""

    def __init__(self, prim_path, name="cube", position=None, scale=None, color=None, **kwargs):
        self.name = name
        self.position = np.zeros(3) if position is None else np.array(position, dtype=float)

    def get_world_pose(self):
        return self.position.copy(), np.array([1.0, 0.0, 0.0, 0.0])


class FakeGroundPlane:
    def __init__(self, prim_path, name="ground_plane", **kwargs):
        self.name = name


class FakeScene:
    def __init__(self):
        self._objects = {}

    def add(self, obj):
        self._objects[getattr(obj, "name", id(obj))] = obj
        return obj

    def get_object(self, name):
        return self._objects[name]

    def add_default_ground_plane(self):
        pass


class BaseTask:
    def __init__(self, name, offset=None):
        self._name = name
        self._scene = None
        self._task_objects = {}

    @property
    def name(self):
        return self._name

    def set_up_scene(self, scene):
        self._scene = scene

    def post_reset(self):
        pass

    def get_observations(self):
        return {}

    def get_params(self):
        return {}


class BaseController:
    def __init__(self, name):
        self._name = name

    def forward(self, *args, **kwargs):
        raise NotImplementedError

    def reset(self):
        pass


class FakeWorld:
    def __init__(self, *args, **kwargs):
        self.scene = FakeScene()
        self._tasks = []
        self._scene_ready = False
        self.current_time = 0.0

    def add_task(self, task):
        self._tasks.append(task)

    def reset(self):
        if not self._scene_ready:                # 첫 reset: 장면 만들기
            for task in self._tasks:
                task.set_up_scene(self.scene)
            self._scene_ready = True
        self.current_time = 0.0
        for task in self._tasks:                 # 매 reset: 시작 자세
            task.post_reset()

    def get_observations(self):
        obs = {}
        for task in self._tasks:
            obs.update(task.get_observations())
        return obs

    def is_playing(self):
        return True

    def is_stopped(self):
        return False

    def step(self, render=True):
        for obj in self.scene._objects.values():
            if isinstance(obj, FakeRobot):
                obj.physics_step()
        self.current_time += DT
        if FAST_FRAMES is None:
            time.sleep(DT)


class FakeSimulationApp:
    def __init__(self, config):
        self.frames = 0

    def is_running(self):
        self.frames += 1
        return FAST_FRAMES is None or self.frames <= FAST_FRAMES

    def update(self):
        pass

    def close(self):
        pass


def install_fake_modules():
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m

    isaacsim = mod("isaacsim", SimulationApp=FakeSimulationApp)
    core = mod("isaacsim.core")
    api = mod("isaacsim.core.api", World=FakeWorld)
    controllers = mod("isaacsim.core.api.controllers", BaseController=BaseController)
    objects = mod("isaacsim.core.api.objects", DynamicCuboid=FakeCuboid, FixedCuboid=FakeCuboid,
                  GroundPlane=FakeGroundPlane)
    tasks = mod("isaacsim.core.api.tasks", BaseTask=BaseTask)
    prims = mod("isaacsim.core.prims", SingleArticulation=FakeRobot)
    utils = mod("isaacsim.core.utils")
    stage = mod("isaacsim.core.utils.stage", add_reference_to_stage=lambda **k: None)
    utypes = mod("isaacsim.core.utils.types", ArticulationAction=ArticulationAction)
    isaacsim.core, core.api, core.prims, core.utils = core, api, prims, utils
    api.controllers, api.tasks, api.objects = controllers, tasks, objects
    utils.stage, utils.types = stage, utypes

    omni = mod("omni")
    kit = mod("omni.kit")
    commands = mod("omni.kit.commands", execute=lambda *a, **k: None)
    omni.kit, kit.commands = kit, commands


def run_script(script, fast_frames=None):
    """가짜 모듈을 깔고 script 를 실행한 뒤, 그 파일의 전역 변수들을 돌려준다."""
    global FAST_FRAMES
    FAST_FRAMES = fast_frames
    install_fake_modules()
    with tempfile.NamedTemporaryFile(suffix=".usd") as fake_usd:   # USD 검사를 통과시키기 위한 빈 파일
        sys.argv = [str(script), fake_usd.name]
        return runpy.run_path(str(script), run_name="__main__")


if __name__ == "__main__":
    args = sys.argv[1:]
    fast = None
    if "--fast" in args:
        i = args.index("--fast")
        fast = int(args[i + 1])
        del args[i:i + 2]
    script = (HERE / args[0]) if args else DEFAULT_SCRIPT

    mode = f"{fast} 프레임만 빠르게" if fast else "실제 속도로 계속 (Ctrl+C 로 종료)"
    print(f"[CPU] 가짜 로봇으로 {script.name} 실행: {mode}")
    try:
        run_script(script, fast)
    except KeyboardInterrupt:
        print("\n[CPU] 종료")
