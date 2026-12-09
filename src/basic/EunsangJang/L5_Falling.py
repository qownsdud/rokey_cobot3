"""L5 큐브 예제. 실행: isaac_python L5_main_loop.py."""

from pathlib import Path

robot_usd = (
    Path(__file__).resolve().parents[4]
    / "isaacpjt" / "M0609" / "robot" / "m0609_rg2_d455.usd"
)
if not robot_usd.is_file():
    raise FileNotFoundError(f"로봇 USD를 찾을 수 없습니다: {robot_usd}")

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

try:
    import numpy as np
    import omni.kit.commands
    from isaacsim.core.api import World
    from isaacsim.core.api.objects import DynamicCuboid
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.stage import add_reference_to_stage

    start_position = np.array([0.0, 0.0, 1.0])
    low_height = 0.15

    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
    prim_path = "/World/m0609_rg2_d455"
    add_reference_to_stage(usd_path=str(robot_usd), prim_path=prim_path)
    world.scene.add(SingleArticulation(prim_path=prim_path, name="m0609"))
    cube = world.scene.add(
        DynamicCuboid(
            prim_path="/World/Cube", name="cube",
            position=start_position, size=0.1, color=np.array([0.0, 0.0, 1.0]),
        )
    )
    world.reset()

    drop_count = 0
    reset_needed = False

    while simulation_app.is_running():
        world.step(render=True)

        if world.is_stopped() and not reset_needed:
            reset_needed = True
            print("Stop 감지: 다음 Play 때 reset 한다")

        if not world.is_playing():
            continue  # Stop 또는 Pause 동안에는 제어하지 않는다.

        if reset_needed:
            world.reset()
            drop_count = 0
            reset_needed = False
            print("reset 완료: 처음부터 다시 시작")

        position, _ = cube.get_world_pose()
        if position[2] < low_height:
            drop_count += 1
            print(f"시각 {world.current_time:5.2f} s | {drop_count} 번째 떨어짐 -> 다시 위로")
            cube.set_world_pose(position=start_position)
            cube.set_linear_velocity(np.zeros(3))
finally:
    simulation_app.close()

