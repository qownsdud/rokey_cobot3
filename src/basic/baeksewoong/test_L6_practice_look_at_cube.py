"""L6_practice_look_at_cube.py 를 GPU·Isaac Sim 없이 자동 테스트한다

run_cpu_L6.py 의 가짜 모듈로 연습 문제 파일을 그대로 실행하고 결과를 검사한다.

실행: cd src/basic/baeksewoong && python3 -m pytest -v test_L6_practice_look_at_cube.py
"""

import re
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import run_cpu_L6  # noqa: E402

SCRIPT = HERE / "L6_practice_look_at_cube.py"
FRAMES = 600   # 10초 분량

LINE = re.compile(r"^(\d+) 프레임 \| 큐브 x +(-?\d+\.\d\d) y +(-?\d+\.\d\d) m \| joint_1 +(-?\d+\.\d) deg$", re.MULTILINE)


@pytest.fixture(scope="module")
def result():
    saved = {k: v for k, v in sys.modules.items() if k == "isaacsim" or k.startswith(("isaacsim.", "omni"))}
    import io
    import contextlib
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        g = run_cpu_L6.run_script(SCRIPT, fast_frames=FRAMES)
    # 다른 테스트 파일에 영향을 주지 않도록 가짜 모듈 정리
    for k in [k for k in sys.modules if k == "isaacsim" or k.startswith(("isaacsim.", "omni"))]:
        del sys.modules[k]
    sys.modules.update(saved)
    return g, buf.getvalue()


def test_큐브를_바닥_위_0_45_0_2에_한변_0_0515로_둔다(result):
    g, _ = result
    cube = g["world"].scene.get_object(g["cube_name"])
    assert cube.position == pytest.approx([0.45, 0.2, 0.0515 / 2])
    assert g["CUBE_SIZE"] == pytest.approx(0.0515)


def test_관측값에_큐브_위치가_들어있다(result):
    g, _ = result
    obs = g["world"].get_observations()
    assert obs[g["cube_name"]]["position"][:2] == pytest.approx([0.45, 0.2])


def test_joint_1만_큐브_방향_24도로_돌리고_나머지는_홈자세(result):
    g, _ = result
    robot = g["robot"]
    arm = g["arm"]
    assert g["controller"].goal_deg == pytest.approx(np.degrees(np.arctan2(0.2, 0.45)))   # 23.96 deg
    assert np.degrees(robot.target[arm]) == pytest.approx([23.96, 0, 90, 0, 90, 0], abs=0.01)
    assert np.degrees(robot.get_joint_positions()[arm[0]]) == pytest.approx(24.0, abs=0.1)


def test_60프레임마다_예시_형식으로_출력한다(result):
    _, out = result
    lines = LINE.findall(out)
    assert lines, f"'60 프레임 | 큐브 x  0.45 y  0.20 m | joint_1   24.0 deg' 형식의 출력이 없다:\n{out}"
    assert [int(f) for f, *_ in lines] == list(range(60, FRAMES + 1, 60))
    for _, x, y, _ in lines:
        assert (x, y) == ("0.45", "0.20")
    assert lines[-1][3] == "24.0"     # 충분히 지난 뒤에는 24.0 deg
