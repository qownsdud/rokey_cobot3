import argparse
import sys
from pathlib import Path

from isaacsim import SimulationApp

parser = argparse.ArgumentParser(description="M0609 L5 메인 루프 연습")
parser.add_argument("--reproduce-stop-error", action="store_true")
parser.add_argument(
    "--robot-usd", type=Path,
    default=(
        Path(__file__).resolve().parents[4]
        / "isaacpjt" / "M0609" / "robot" / "m0609_rg2_d455.usd"
    ),
)
args, kit_args = parser.parse_known_args()
sys.argv[1:] = kit_args

robot_usd = args.robot_usd.expanduser().resolve()
if not robot_usd.is_file():
    parser.error(f"로봇 USD를 찾을 수 없습니다: {robot_usd} (--robot-usd로 경로 지정 가능)")

simulation_app = SimulationApp({"headless": False})

try:
    import numpy as np
    import omni.kit.commands
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.core.utils.types import ArticulationAction

    home_deg = [0, 0, 90, 0, 90, 0]
    first_goal_deg = -45.0
    tolerance_deg = 1.0
    prim_path = "/World/m0609_rg2_d455"

    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
    add_reference_to_stage(usd_path=str(robot_usd), prim_path=prim_path)
    robot = world.scene.add(SingleArticulation(prim_path=prim_path, name="m0609"))
    world.reset()

    arm = [robot.get_dof_index(f"joint_{i}") for i in range(1, 7)]
    finger = robot.get_dof_index("finger_joint")
    home = np.zeros(robot.num_dof)
    home[arm] = np.radians(home_deg)
    robot.set_joints_default_state(positions=home)
    robot.set_joint_positions(home)

    def send_goal(goal_deg):
        """joint_1 목표를 보내고, 음수 쪽에서 그리퍼를 닫는다."""
        target = home.copy()
        target[arm[0]] = np.radians(goal_deg)
        target[finger] = 0.9 if goal_deg < 0 else 0.0
        robot.apply_action(ArticulationAction(joint_positions=target))

    goal_deg = first_goal_deg
    send_goal(goal_deg)
    reset_needed = False

    while simulation_app.is_running():
        world.step(render=True)

        if world.is_stopped() and not reset_needed:
            reset_needed = True
            print("Stop 감지: 다음 Play에서 상태를 확인합니다")

        if not world.is_playing():
            continue

        if reset_needed:
            if args.reproduce_stop_error:
                print("재현 모드: world.reset() 없이 관절 위치를 읽습니다", flush=True)
            else:
                world.reset()
                goal_deg = first_goal_deg
                send_goal(goal_deg)
                print("reset 완료: 홈 자세에서 처음부터 다시 시작")
            reset_needed = False

        joint_positions = robot.get_joint_positions()
        if joint_positions is None:
            print("진단: robot.get_joint_positions()가 None을 반환했습니다.", flush=True)
        joint_1_deg = np.degrees(joint_positions[arm[0]])

        if abs(joint_1_deg - goal_deg) < tolerance_deg:
            print(
                f"시각 {world.current_time:5.2f} s | joint_1 {joint_1_deg:6.1f} deg, "
                f"{goal_deg:.0f} deg 도착"
            )
            goal_deg = -goal_deg
            send_goal(goal_deg)
finally:
    simulation_app.close()

