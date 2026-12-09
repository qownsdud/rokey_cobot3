"""L4_practice_shake_head.py 를 Isaac Sim·로봇 없이 테스트한다 (GPU 없는 PC 용)

isaacsim / omni 모듈을 가짜(fake)로 바꿔 끼우고 연습 문제 파일을 그대로 실행한다.
가짜 로봇은 스프링-댐퍼 모델로 목표 각도를 향해 움직이며, 일부러 목표를 살짝 지나쳤다가 돌아오게 만들었다.
(위치만 보고 도착을 판단하면 테스트에 걸리도록)

실행:
    cd src/basic/baeksewoong
    python3 -m pytest -v test_L4_practice_shake_head.py   # 자동 테스트 (로그는 화면에 안 나옴)
    python3 test_L4_practice_shake_head.py                # 데모: 가짜 로봇으로 로그를 계속 출력 (Ctrl+C 로 종료)
"""

import re
import runpy
import subprocess
import sys
import time
import types
from pathlib import Path

import numpy as np
import pytest

SCRIPT = Path(__file__).resolve().parent / "L4_practice_shake_head.py"
MAX_FRAMES = 1200          # 60Hz 기준 20초 동안 시뮬레이션
DT = 1.0 / 60.0

# M0609 + RG2 관절 배열을 흉내 낸 12개 관절 (순서는 일부러 섞어서 인덱스 계산을 검증)
DOF_NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6",
             "finger_joint", "left_inner_knuckle_joint", "right_inner_knuckle_joint",
             "right_outer_knuckle_joint", "left_inner_finger_joint", "right_inner_finger_joint"]


# ============================================================
# 가짜 Isaac Sim
# ============================================================
class FakeRobot:
    """목표 위치로 끌려가는 스프링-댐퍼 관절 (감쇠가 작아서 목표를 약간 지나친다)."""

    KP = (2 * np.pi * 1.0) ** 2          # 고유 진동수 1 Hz
    KD = 2 * 0.4 * (2 * np.pi * 1.0)     # 감쇠비 0.4 → 약 25% 오버슈트

    def __init__(self, prim_path, name):
        self.dof_names = list(DOF_NAMES)
        self.num_dof = len(DOF_NAMES)
        self.q = np.zeros(self.num_dof)
        self.dq = np.zeros(self.num_dof)
        self.target = None
        self.actions = []                # (frame, target, 보낼 때의 q, 보낼 때의 dq)
        self.frame = 0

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
        self.target = np.array(action.joint_positions, dtype=float)
        self.actions.append((self.frame, self.target.copy(), self.q.copy(), self.dq.copy()))

    def physics_step(self):
        acc = self.KP * (self.target - self.q) - self.KD * self.dq
        self.dq = self.dq + acc * DT
        self.q = self.q + self.dq * DT
        self.frame += 1


class FakeWorld:
    instance = None
    realtime = False     # 데모 모드에서 True: 한 스텝마다 1/60초씩 기다려 실제 속도로 진행

    def __init__(self, *args, **kwargs):
        self.robots = []
        self.scene = types.SimpleNamespace(add=self._add)
        FakeWorld.instance = self

    def _add(self, obj):
        if isinstance(obj, FakeRobot):
            self.robots.append(obj)
        return obj

    def reset(self):
        pass

    def is_playing(self):
        return True

    def step(self, render=True):
        for robot in self.robots:
            robot.physics_step()
        if FakeWorld.realtime:
            time.sleep(DT)


class FakeSimulationApp:
    max_frames = MAX_FRAMES   # 데모 모드에서 None: 끝없이 실행

    def __init__(self, config):
        self.calls = 0

    def is_running(self):
        self.calls += 1
        return self.max_frames is None or self.calls <= self.max_frames

    def update(self):
        pass

    def close(self):
        pass


def install_fake_modules(monkeypatch):
    def mod(name, **attrs):
        m = types.ModuleType(name)
        for k, v in attrs.items():
            setattr(m, k, v)
        monkeypatch.setitem(sys.modules, name, m)
        return m

    isaacsim = mod("isaacsim", SimulationApp=FakeSimulationApp)
    core = mod("isaacsim.core")
    api = mod("isaacsim.core.api", World=FakeWorld)
    objects = mod("isaacsim.core.api.objects", GroundPlane=lambda *a, **k: object())
    prims = mod("isaacsim.core.prims", SingleArticulation=FakeRobot)
    utils = mod("isaacsim.core.utils")
    stage = mod("isaacsim.core.utils.stage", add_reference_to_stage=lambda **k: None)
    utypes = mod("isaacsim.core.utils.types",
                 ArticulationAction=lambda joint_positions: types.SimpleNamespace(joint_positions=joint_positions))
    isaacsim.core, core.api, core.prims, core.utils = core, api, prims, utils
    api.objects, utils.stage, utils.types = objects, stage, utypes

    omni = mod("omni")
    kit = mod("omni.kit")
    commands = mod("omni.kit.commands", execute=lambda *a, **k: None)
    omni.kit, kit.commands = kit, commands


@pytest.fixture
def run(monkeypatch, tmp_path, capsys):
    """가짜 모듈로 연습 문제 파일을 실행하고 (로봇, 출력) 을 돌려준다."""
    install_fake_modules(monkeypatch)
    fake_usd = tmp_path / "m0609_rg2_d455.usd"
    fake_usd.write_text("#usda 1.0\n")
    monkeypatch.setattr(sys, "argv", [str(SCRIPT), str(fake_usd)])
    script_globals = runpy.run_path(str(SCRIPT), run_name="__main__")
    robot = FakeWorld.instance.robots[0]
    # 도착 기준(허용 오차)은 연습 문제 파일의 설정값을 그대로 쓴다
    tol = (script_globals["POS_TOL_DEG"], script_globals["VEL_TOL_DEG"])
    return robot, capsys.readouterr().out, tol


# ============================================================
# 테스트
# ============================================================
J1 = DOF_NAMES.index("joint_1")
FINGER = DOF_NAMES.index("finger_joint")


ARRIVE_LINE = re.compile(r"^(\d+) 프레임 \| joint_1 +(-?\d+\.\d) deg, (-?45) deg 도착$", re.MULTILINE)


def test_홈_자세에서_출발(run):
    robot, _, _ = run
    first_frame, _, q_at_send, _ = robot.actions[0]
    assert first_frame == 0
    assert np.degrees(q_at_send[J1]) == pytest.approx(0.0)       # joint_1 = 0 deg 에서 출발
    assert q_at_send[FINGER] == pytest.approx(0.0)                # 그리퍼 열린 상태


def test_왼쪽은_닫고_오른쪽은_열며_번갈아_간다(run):
    robot, _, _ = run
    assert len(robot.actions) >= 4, "20초 동안 왕복을 두 번 이상 해야 한다"
    for i, (_, target, _, _) in enumerate(robot.actions):
        if i % 2 == 0:   # 0, 2, 4... 왼쪽
            assert np.degrees(target[J1]) == pytest.approx(-45.0)
            assert target[FINGER] == pytest.approx(0.9)
        else:            # 1, 3, 5... 오른쪽
            assert np.degrees(target[J1]) == pytest.approx(45.0)
            assert target[FINGER] == pytest.approx(0.0)


def test_도착을_확인한_뒤에만_반대쪽으로_출발(run):
    robot, _, (pos_tol, vel_tol) = run
    assert pos_tol <= 2.0 and vel_tol <= 10.0, "도착 기준이 너무 느슨하면 도착 확인이라고 볼 수 없다"
    # 두 번째 명령부터는 "이전 목표에 도착해서 거의 멈춘 상태"에서 보내져야 한다
    for (_, prev_target, _, _), (_, _, q, dq) in zip(robot.actions, robot.actions[1:]):
        assert abs(np.degrees(q[J1] - prev_target[J1])) < pos_tol
        assert abs(np.degrees(dq[J1])) < vel_tol


def test_도착할_때마다_예시_형식으로_출력한다(run):
    robot, out, (pos_tol, _) = run
    lines = ARRIVE_LINE.findall(out)
    assert lines, f"'118 프레임 | joint_1  -44.2 deg, -45 deg 도착' 형식의 출력이 없다:\n{out}"

    frames = [int(f) for f, _, _ in lines]
    sent = [frame for frame, _, _, _ in robot.actions[1:]]   # 도착한 프레임에 바로 다음 목표를 보낸다
    assert frames == sent
    assert frames == sorted(frames)

    targets = [int(t) for _, _, t in lines]
    assert targets == [(-45, 45)[i % 2] for i in range(len(targets))]   # -45, 45, -45, 45 ...
    for _, actual, target in lines:   # 출력은 소수 첫째 자리로 반올림되므로 0.05 여유
        assert abs(float(actual) - int(target)) <= pos_tol + 0.05


def test_USD_파일이_없으면_바로_알려주고_종료(tmp_path):
    result = subprocess.run(
        [sys.executable, str(SCRIPT), str(tmp_path / "없는파일.usd")],
        capture_output=True, text=True, timeout=30,
    )
    assert result.returncode == 1
    assert "로봇 USD 파일이 없습니다" in result.stdout


# ============================================================
# 데모 모드: python3 test_L4_practice_shake_head.py
# 가짜 로봇으로 연습 문제를 실제 속도(60Hz)로 끝없이 실행해 로그가 계속 찍히는 것을 본다
# ============================================================
if __name__ == "__main__":
    import tempfile

    class _SetItem:   # pytest 의 monkeypatch 대신 sys.modules 에 바로 넣는다
        @staticmethod
        def setitem(d, k, v):
            d[k] = v

    install_fake_modules(_SetItem())
    FakeWorld.realtime = True
    FakeSimulationApp.max_frames = None
    with tempfile.NamedTemporaryFile(suffix=".usd") as fake_usd:
        sys.argv = [str(SCRIPT), fake_usd.name]
        print("[데모] 가짜 로봇으로 실행합니다. Ctrl+C 로 종료")
        try:
            runpy.run_path(str(SCRIPT), run_name="__main__")
        except KeyboardInterrupt:
            print("\n[데모] 종료")
