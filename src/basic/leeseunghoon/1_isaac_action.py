"""[M0609 색상 분류 미션] FSM 기반 Pick & Place + ROS 2 색상 감지 연동 (PC A)

실행:
    isaac_ros
    cd ~/cobot3_ws/isaacpjt/M0609/color_sorting
    isaac_python pick_place_color.py

통신 구조 (PC A <-> PC B):
    - 발행 (/rgb, sensor_msgs/Image): pick_place_cube_ros.usd 내 camera_graph가 Wrist Camera 영상 발행
    - 구독 (/color_id, std_msgs/Int32): PC B(m0609_color_detector)가 판별한 색상 ID (1=파랑, 2=초록)
"""

from __future__ import annotations

import random
from enum import Enum, auto
from pathlib import Path

# ============================================================
# 1. Isaac Sim 앱 시작 (다른 Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 2. Isaac Sim & ROS 2 모듈 import
# ============================================================
import numpy as np
import omni.kit.commands
import omni.replicator.core as rep
import omni.usd
from pxr import Gf, UsdGeom
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCuboid, VisualCuboid
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.robot.manipulators.grippers import ParallelGripper
from isaacsim.robot.manipulators.manipulators import SingleManipulator

enable_extension("isaacsim.ros2.bridge")

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32

# ============================================================
# 3. 상수 및 경로 설정
# ============================================================
_DEFAULT_ROBOT = Path("/home/rokey/cobot3_ws/isaacpjt/M0609/robot/m0609_rg2_d455.usd")
_REL_ROBOT = Path(__file__).resolve().parents[1] / "robot" / "m0609_rg2_d455.usd"
ROBOT_USD = _DEFAULT_ROBOT if _DEFAULT_ROBOT.exists() else _REL_ROBOT

ROBOT_PRIM_PATH = "/World/m0609_rg2_d455"
EE_PRIM_PATH = f"{ROBOT_PRIM_PATH}/gripper_body"
WRIST_CAMERA_PRIM_PATH = f"{ROBOT_PRIM_PATH}/angle_bracket/WristCamera"
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_DEG = np.array([0.0, 0.0, 90.0, 0.0, 90.0, 0.0])

# 큐브 / 마커 설정 (큐브 1개만 생성하여 매 사이클 색상·위치 변경)
CUBE_SIZE = 0.045
PICK_X_RANGE = (0.35, 0.43)
PICK_Y_RANGE = (-0.05, 0.05)
PICK_SPAWN_Z = CUBE_SIZE / 2.0 + 0.002

BLUE_COLOR = np.array([0.0, 0.2, 1.0])
GREEN_COLOR = np.array([0.0, 0.85, 0.15])

# Place 마커 위치 (로봇 정면 +X 기준: 큐브와 동일한 X 라인 좌/우)
BLUE_MARKER_XY = (0.38, -0.35)
GREEN_MARKER_XY = (0.38, 0.35)

# 제어 파라미터
OBSERVE_Z = 0.20
APPROACH_Z = 0.18
PICK_Z = 0.040
PLACE_Z = 0.048
TOLERANCE_DEG = 1.2
GRIPPER_WAIT_FRAMES = 60
SETTLE_WAIT_FRAMES = 20

# 로봇 속도 제한 (기본 속도의 35%)
SPEED_RATIO = 0.35
BASE_MAX_DEG_PER_SEC = 150.0
RENDER_FPS = 60.0
MAX_STEP_DEG = BASE_MAX_DEG_PER_SEC * SPEED_RATIO / RENDER_FPS


# ============================================================
# 4. M0609 수직 하향(Top-Down) 기구학 IK
# ============================================================
def solve_m0609_ik_top_down(x: float, y: float, z: float) -> np.ndarray:
    """M0609 + RG2 그리퍼 끝단(gripper_center)이 (x, y, z)에서 수직 아래를 향하는 관절 각도(deg) 반환."""
    l1 = 0.411
    l2 = 0.368
    d1 = 0.1345
    d_y = 0.0062
    l_tool = 0.306  # d6(0.121) + link_6->gripper_center(0.185)

    r_xy = float(np.hypot(x, y))
    q1 = np.arctan2(y, x) - np.arcsin(np.clip(d_y / max(r_xy, 1e-6), -1.0, 1.0))

    r_w = float(np.sqrt(max(r_xy**2 - d_y**2, 0.0)))
    z_w = z + l_tool - d1
    d2 = r_w**2 + z_w**2

    cos_q3 = np.clip((d2 - l1**2 - l2**2) / (2.0 * l1 * l2), -1.0, 1.0)
    q3 = float(np.arccos(cos_q3))
    q2 = float(np.arctan2(r_w, z_w) - np.arctan2(l2 * np.sin(q3), l1 + l2 * np.cos(q3)))
    q5 = float(np.pi - q2 - q3)

    return np.degrees([q1, q2, q3, 0.0, q5, 0.0])


# ============================================================
# 5. ROS 2 노드 (/rgb 발행 + /color_id 구독)
# ============================================================
class ColorSortRosNode(Node):
    """Wrist Camera /rgb(RELIABLE, rqt 호환) 발행 및 /color_id(1=파랑, 2=초록) 구독."""

    def __init__(self) -> None:
        super().__init__("isaac_pick_place_color_node")
        self.latest_color_id: int | None = None
        self.rgb_pub = self.create_publisher(Image, "/rgb", 10)
        self.create_subscription(Int32, "/color_id", self._callback, 10)
        self.get_logger().info("Publishing /rgb (RELIABLE) & Subscribed to /color_id")

    def _callback(self, msg: Int32) -> None:
        if msg.data in (1, 2):
            self.latest_color_id = int(msg.data)

    def publish_rgb(self, rgba: np.ndarray | None) -> None:
        if rgba is None or rgba.ndim != 3 or rgba.shape[2] < 3:
            return
        rgb = np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8)
        if rgb.max() == 0:
            return
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "Camera"
        msg.height, msg.width = rgb.shape[:2]
        msg.encoding = "rgb8"
        msg.is_bigendian = False
        msg.step = msg.width * 3
        msg.data = rgb.tobytes()
        self.rgb_pub.publish(msg)

    def clear(self) -> None:
        self.latest_color_id = None


# ============================================================
# 6. FSM 상태 정의 및 컨트롤러
# ============================================================
class State(Enum):
    SPAWN = auto()
    SETTLE_SPAWN = auto()
    OBSERVE_MOVE = auto()
    WAIT_COLOR = auto()
    PICK_APPROACH = auto()
    PICK_DOWN = auto()
    GRIP_CLOSE = auto()
    PICK_LIFT = auto()
    PLACE_APPROACH = auto()
    PLACE_DOWN = auto()
    GRIP_OPEN = auto()
    PLACE_LIFT = auto()
    RETURN_HOME = auto()


class ColorSortingFSM:
    """랜덤 큐브 스폰 -> 카메라 관측 -> 색상 ID 수신 -> 색상별 Place를 반복하는 FSM."""

    def __init__(
        self,
        robot: SingleManipulator,
        arm_indices: list[int],
        target_cube: DynamicCuboid,
        ros_node: ColorSortRosNode,
    ) -> None:
        self.robot = robot
        self.arm_indices = arm_indices
        self.target_cube = target_cube
        self.ros_node = ros_node

        self.state = State.SPAWN
        self.frames_in_state = 0
        self.cycle_count = 0
        self.pick_xy = (0.38, 0.0)
        self.active_color_truth = 1
        self.detected_color_id: int | None = None
        self.target_deg = HOME_DEG.copy()
        self.cmd_deg = HOME_DEG.copy()

    def reset(self) -> None:
        self.state = State.SPAWN
        self.frames_in_state = 0
        self.detected_color_id = None
        self.cmd_deg = HOME_DEG.copy()
        self.ros_node.clear()

    def _spawn_random_cube(self) -> None:
        self.cycle_count += 1
        px = random.uniform(*PICK_X_RANGE)
        py = random.uniform(*PICK_Y_RANGE)
        self.pick_xy = (px, py)
        # 두 큐브가 모두 고르게 테스트되도록 교대 선택 (첫 사이클만 랜덤)
        if self.cycle_count == 1:
            self.active_color_truth = random.choice([1, 2])
        else:
            self.active_color_truth = 2 if self.active_color_truth == 1 else 1

        identity_quat = np.array([1.0, 0.0, 0.0, 0.0])
        zero_vel = np.zeros(3)
        cube_color = BLUE_COLOR if self.active_color_truth == 1 else GREEN_COLOR
        color_name = "BLUE(1)" if self.active_color_truth == 1 else "GREEN(2)"

        self.target_cube.get_applied_visual_material().set_color(cube_color)
        self.target_cube.set_world_pose(position=np.array([px, py, PICK_SPAWN_Z]), orientation=identity_quat)
        self.target_cube.set_linear_velocity(zero_vel)
        self.target_cube.set_angular_velocity(zero_vel)

        self.detected_color_id = None
        self.ros_node.clear()
        print(f"\n[Cycle {self.cycle_count}] 스폰: {color_name} @ ({px:.3f}, {py:.3f})")

    def _move_arm_step(self, current_arm_rad: np.ndarray, target_deg: np.ndarray) -> bool:
        delta = target_deg - self.cmd_deg
        max_delta = float(np.max(np.abs(delta)))
        if max_delta > MAX_STEP_DEG:
            self.cmd_deg = self.cmd_deg + delta * (MAX_STEP_DEG / max_delta)
        else:
            self.cmd_deg = target_deg.copy()

        action = ArticulationAction(
            joint_positions=np.radians(self.cmd_deg),
            joint_indices=self.arm_indices,
        )
        self.robot.apply_action(action)
        err = float(np.max(np.abs(np.degrees(current_arm_rad) - target_deg)))
        return err < TOLERANCE_DEG and max_delta <= MAX_STEP_DEG

    def _transition(self, next_state: State) -> None:
        self.state = next_state
        self.frames_in_state = 0

    def step(self, current_arm_rad: np.ndarray) -> None:
        self.frames_in_state += 1
        px, py = self.pick_xy

        if self.state == State.SPAWN:
            self._spawn_random_cube()
            self.robot.apply_action(self.robot.gripper.forward(action="open"))
            self._transition(State.SETTLE_SPAWN)

        elif self.state == State.SETTLE_SPAWN:
            self._move_arm_step(current_arm_rad, HOME_DEG)
            if self.frames_in_state >= SETTLE_WAIT_FRAMES:
                self.target_deg = solve_m0609_ik_top_down(px, py, OBSERVE_Z)
                print("[FSM] Wrist Camera 관측 위치로 이동")
                self._transition(State.OBSERVE_MOVE)

        elif self.state == State.OBSERVE_MOVE:
            if self._move_arm_step(current_arm_rad, self.target_deg):
                self.ros_node.clear()
                print("[FSM] /color_id 수신 대기 중...")
                self._transition(State.WAIT_COLOR)

        elif self.state == State.WAIT_COLOR:
            # 관측 자세 유지하며 PC B의 /color_id 대기
            self._move_arm_step(current_arm_rad, self.target_deg)
            if self.frames_in_state >= 15 and self.ros_node.latest_color_id is not None:
                self.detected_color_id = self.ros_node.latest_color_id
                label = "파랑(1)" if self.detected_color_id == 1 else "초록(2)"
                truth_label = "파랑(1)" if self.active_color_truth == 1 else "초록(2)"
                print(f"[FSM] 색상 수신 완료: color_id={self.detected_color_id} ({label}) | 실제 스폰={truth_label}")
                self.target_deg = solve_m0609_ik_top_down(px, py, APPROACH_Z)
                self._transition(State.PICK_APPROACH)
            elif self.frames_in_state % 120 == 0:
                print("[FSM] /color_id 대기 중 (PC B m0609_color_detector 확인)...")

        elif self.state == State.PICK_APPROACH:
            if self._move_arm_step(current_arm_rad, self.target_deg):
                self.target_deg = solve_m0609_ik_top_down(px, py, PICK_Z)
                self._transition(State.PICK_DOWN)

        elif self.state == State.PICK_DOWN:
            if self._move_arm_step(current_arm_rad, self.target_deg):
                self._transition(State.GRIP_CLOSE)

        elif self.state == State.GRIP_CLOSE:
            self.robot.apply_action(self.robot.gripper.forward(action="close"))
            if self.frames_in_state >= GRIPPER_WAIT_FRAMES:
                self.target_deg = solve_m0609_ik_top_down(px, py, APPROACH_Z)
                self._transition(State.PICK_LIFT)

        elif self.state == State.PICK_LIFT:
            if self._move_arm_step(current_arm_rad, self.target_deg):
                mx, my = BLUE_MARKER_XY if self.detected_color_id == 1 else GREEN_MARKER_XY
                self.target_deg = solve_m0609_ik_top_down(mx, my, APPROACH_Z)
                print(f"[FSM] Place 위치로 이동 -> ({mx:.2f}, {my:.2f})")
                self._transition(State.PLACE_APPROACH)

        elif self.state == State.PLACE_APPROACH:
            if self._move_arm_step(current_arm_rad, self.target_deg):
                mx, my = BLUE_MARKER_XY if self.detected_color_id == 1 else GREEN_MARKER_XY
                self.target_deg = solve_m0609_ik_top_down(mx, my, PLACE_Z)
                self._transition(State.PLACE_DOWN)

        elif self.state == State.PLACE_DOWN:
            if self._move_arm_step(current_arm_rad, self.target_deg):
                self._transition(State.GRIP_OPEN)

        elif self.state == State.GRIP_OPEN:
            self.robot.apply_action(self.robot.gripper.forward(action="open"))
            if self.frames_in_state >= GRIPPER_WAIT_FRAMES:
                mx, my = BLUE_MARKER_XY if self.detected_color_id == 1 else GREEN_MARKER_XY
                self.target_deg = solve_m0609_ik_top_down(mx, my, APPROACH_Z)
                self._transition(State.PLACE_LIFT)

        elif self.state == State.PLACE_LIFT:
            if self._move_arm_step(current_arm_rad, self.target_deg):
                self._transition(State.RETURN_HOME)

        elif self.state == State.RETURN_HOME:
            if self._move_arm_step(current_arm_rad, HOME_DEG):
                print(f"[Cycle {self.cycle_count}] Place 완료! 다음 사이클 시작")
                self._transition(State.SPAWN)


# ============================================================
# 7. 메인 실행부
# ============================================================
def main() -> None:
    if not ROBOT_USD.exists():
        raise FileNotFoundError(f"로봇 USD 파일을 찾을 수 없습니다: {ROBOT_USD}")

    world = World(
        stage_units_in_meters=1.0,
        physics_dt=1.0 / 120.0,
        rendering_dt=1.0 / 60.0,
    )
    omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
    world.scene.add_default_ground_plane()
    add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path=ROBOT_PRIM_PATH)
    # m0609_rg2_d455.usd에 내장된 오프셋(1.7066, -1.0380, 0)을 원점(0, 0, 0)으로 초기화
    stage = omni.usd.get_context().get_stage()
    robot_prim = stage.GetPrimAtPath(ROBOT_PRIM_PATH)
    if robot_prim.GetAttribute("xformOp:translate").IsValid():
        robot_prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(0.0, 0.0, 0.0))

    # D455 USD 스케일 오프셋(60m) 우회: angle_bracket에 그리퍼 방향(+Z)을 바라보는 WristCamera 직접 부착
    cam_prim = UsdGeom.Camera.Define(stage, WRIST_CAMERA_PRIM_PATH)
    cam_prim.GetFocalLengthAttr().Set(2.4)
    cam_prim.GetHorizontalApertureAttr().Set(3.896)
    cam_prim.GetVerticalApertureAttr().Set(2.922)
    cam_prim.GetClippingRangeAttr().Set(Gf.Vec2f(0.01, 100.0))
    xf = UsdGeom.Xformable(cam_prim.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.055, 0.05))
    xf.AddRotateXYZOp().Set(Gf.Vec3f(180.0, 0.0, 0.0))

    gripper = ParallelGripper(
        end_effector_prim_path=EE_PRIM_PATH,
        joint_prim_names=["finger_joint"],
        joint_opened_positions=np.array([0.0]),
        joint_closed_positions=np.array([1.0]),
        use_mimic_joints=True,
    )
    robot = world.scene.add(
        SingleManipulator(
            prim_path=ROBOT_PRIM_PATH,
            name="m0609",
            end_effector_prim_path=EE_PRIM_PATH,
            gripper=gripper,
            position=np.array([0.0, 0.0, 0.0]),
        )
    )

    target_cube = world.scene.add(
        DynamicCuboid(
            prim_path="/World/TargetCube",
            name="target_cube",
            position=np.array([0.38, 0.0, PICK_SPAWN_Z]),
            size=CUBE_SIZE,
            color=BLUE_COLOR,
        )
    )

    # 색상별 Place 목표 마커 (충돌 없는 시각적 패드)
    world.scene.add(
        VisualCuboid(
            prim_path="/World/BlueMarker",
            name="blue_marker",
            position=np.array([BLUE_MARKER_XY[0], BLUE_MARKER_XY[1], 0.002]),
            scale=np.array([0.07, 0.07, 0.003]),
            color=np.array([0.1, 0.3, 1.0]),
        )
    )
    world.scene.add(
        VisualCuboid(
            prim_path="/World/GreenMarker",
            name="green_marker",
            position=np.array([GREEN_MARKER_XY[0], GREEN_MARKER_XY[1], 0.002]),
            scale=np.array([0.07, 0.07, 0.003]),
            color=np.array([0.1, 0.85, 0.2]),
        )
    )

    world.reset()
    render_product = rep.create.render_product(WRIST_CAMERA_PRIM_PATH, (640, 480))
    rgb_annotator = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb_annotator.attach([render_product])
    arm_indices = [robot.get_dof_index(name) for name in ARM_JOINTS]

    # 초기 홈 자세 설정
    init_pos = np.zeros(robot.num_dof)
    for idx, angle_deg in zip(arm_indices, HOME_DEG):
        init_pos[idx] = np.radians(angle_deg)
    robot.set_joint_positions(init_pos)
    robot.gripper.set_joint_positions(robot.gripper.joint_opened_positions)

    rclpy.init()
    ros_node = ColorSortRosNode()
    fsm = ColorSortingFSM(robot, arm_indices, target_cube, ros_node)

    print("=== pick_place_color.py 준비 완료 (Play 버튼을 누르면 시작됩니다) ===")
    reset_needed = False
    frame_idx = 0

    try:
        while simulation_app.is_running():
            world.step(render=True)
            rclpy.spin_once(ros_node, timeout_sec=0.0)
            frame_idx += 1
            if frame_idx % 2 == 0:
                ros_node.publish_rgb(rgb_annotator.get_data())

            if world.is_stopped() and not reset_needed:
                reset_needed = True
            if world.is_playing():
                if reset_needed:
                    world.reset()
                    robot.set_joint_positions(init_pos)
                    robot.gripper.set_joint_positions(robot.gripper.joint_opened_positions)
                    fsm.reset()
                    reset_needed = False
                    print("리셋 완료: 처음부터 다시 시작")

                current_arm = robot.get_joint_positions()[arm_indices]
                fsm.step(current_arm)
    finally:
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        simulation_app.close()


if __name__ == "__main__":
    main()
