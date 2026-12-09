"""[L0 테스트 버전] 파란 큐브가 떨어져 바닥에 안착하는지 자동으로 확인

실행:
    isaac_python L0_test.py              # 창을 띄워서 확인
    isaac_python L0_test.py --headless   # 창 없이 빠르게 확인

정해진 스텝만큼 시뮬레이션한 뒤 큐브 높이를 검사하고 PASS/FAIL을 출력합니다.
창 모드는 판정 후에도 창을 닫을 때까지 계속 실행되고, --headless 는 판정 후 바로 종료합니다.
"""

import sys

from isaacsim import SimulationApp

HEADLESS = "--headless" in sys.argv
simulation_app = SimulationApp({"headless": HEADLESS})     # 1. Application

import numpy as np
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCuboid

# ---------------- 테스트 설정 ----------------
START_Z = 0.5                 # 큐브 시작 높이 [m]
CUBE_SIZE = 0.15              # 큐브 한 변 [m]
EXPECTED_Z = CUBE_SIZE / 2    # 바닥에 놓였을 때 큐브 중심 높이 = 0.075 m
TOLERANCE = 0.01              # 허용 오차 [m]
TOTAL_STEPS = 300             # 기본 60Hz 기준 약 5초
PRINT_EVERY = 30              # 몇 스텝마다 높이를 출력할지

world = World(stage_units_in_meters=1.0)                   # 2. World
stage = omni.usd.get_context().get_stage()                 # 3. Stage

cube = DynamicCuboid(                                      # 4. Prim
    prim_path="/World/BlueCube",
    name="blue_cube",
    position=np.array([0.0, 0.0, START_Z]),
    scale=np.array([CUBE_SIZE, CUBE_SIZE, CUBE_SIZE]),
    color=np.array([0.0, 0.0, 1.0]),
)

world.scene.add_default_ground_plane()                     # 5. Scene
world.scene.add(cube)

world.reset()

# ---------------- 6. Simulation + 측정 ----------------
pos, _ = cube.get_world_pose()
print(f"[TEST] 시작 높이 z = {pos[2]:.4f} m")

for step in range(1, TOTAL_STEPS + 1):
    if not simulation_app.is_running():   # 도중에 창을 닫은 경우
        break
    world.step(render=not HEADLESS)
    if step % PRINT_EVERY == 0:
        pos, _ = cube.get_world_pose()
        print(f"[TEST] step {step:4d}  z = {pos[2]:.4f} m")

# ---------------- 검증 ----------------
final_pos, _ = cube.get_world_pose()
final_z = float(final_pos[2])
error = abs(final_z - EXPECTED_Z)

print("=" * 50)
print(f"[TEST] 최종 높이 z = {final_z:.4f} m (기대값 {EXPECTED_Z:.4f} ± {TOLERANCE} m)")
if error <= TOLERANCE:
    print("[TEST] PASS ✅ 큐브가 떨어져서 바닥에 안착했습니다.")
    exit_code = 0
else:
    print(f"[TEST] FAIL ❌ 기대값과 {error:.4f} m 차이가 납니다.")
    exit_code = 1
print("=" * 50)

<<<<<<< HEAD
=======
<<<<<<< HEAD
>>>>>>> 7a7c0c7 (.)
# ---------------- 판정 후에도 창 유지 ----------------
# 창 모드에서는 사용자가 창을 닫을 때까지 시뮬레이션을 계속 진행
# (headless 모드는 닫을 창이 없으므로 바로 종료)
if not HEADLESS:
    print("[TEST] 창을 닫으면 종료됩니다.")
<<<<<<< HEAD
=======
=======각 기술별 단위 테스트를 통한 사용 가능성 검증

if not HEADLESS:
>>>>>>> bfa9d8c (자동종료 취소설정)
>>>>>>> 7a7c0c7 (.)
    while simulation_app.is_running():
        world.step(render=True)

simulation_app.close()
sys.exit(exit_code)
