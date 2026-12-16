from dataclasses import dataclass
import attrs
from pathlib import Path 
from rclpy.logging import LoggingSeverity

LOG_LEVEL = LoggingSeverity.INFO
PARAM_CHECK_PERIOD = 1.0  # 秒，兜底轮询参数

def _left_chain_factory():
    return [
        "idx01_waist_lift_joint",
        "idx02_waist_pitch_joint",
        "idx99_arm_base_joint",
        "arm_left_base_joint",
        "idx05_left_arm_joint1",
        "idx06_left_arm_joint2",
        "idx07_left_arm_joint3",
        "idx08_left_arm_joint4",
        "idx09_left_arm_joint5",
        "idx10_left_arm_joint6",
        "idx11_left_arm_joint7",
        "left_robotiq_mount_joint",
        "left_robotiq_finger_joint",
    ]


def _right_chain_factory():
    return [
        "idx01_waist_lift_joint",
        "idx02_waist_pitch_joint",
        "idx99_arm_base_joint",
        "arm_right_base_joint",
        "idx12_right_arm_joint1",
        "idx13_right_arm_joint2",
        "idx14_right_arm_joint3",
        "idx15_right_arm_joint4",
        "idx16_right_arm_joint5",
        "idx17_right_arm_joint6",
        "idx18_right_arm_joint7",
        "right_robotiq_mount_joint",
        "right_robotiq_finger_joint",
    ]


def _left_movable_joints_factory():
    return [
        "idx01_waist_lift_joint",
        "idx02_waist_pitch_joint",
        "idx05_left_arm_joint1",
        "idx06_left_arm_joint2",
        "idx07_left_arm_joint3",
        "idx08_left_arm_joint4",
        "idx09_left_arm_joint5",
        "idx10_left_arm_joint6",
        "idx11_left_arm_joint7",
        "left_robotiq_finger_joint",
    ]


def _right_movable_joints_factory():
    return [
        "idx12_right_arm_joint1",
        "idx13_right_arm_joint2",
        "idx14_right_arm_joint3",
        "idx15_right_arm_joint4",
        "idx16_right_arm_joint5",
        "idx17_right_arm_joint6",
        "idx18_right_arm_joint7",
        "right_robotiq_finger_joint",
    ]


def _right_locked_joints_factory():
    return [
        "idx99_arm_base_joint",
        "arm_right_base_joint",
    ]

# ======================= 手柄 websocket 客户端 =======================
@dataclass
class JoyClientConfig:
    ws_adds: str = "0.0.0.0"
    ws_port: int = 8765

# ======================= 手柄读取相关配置 =======================
@dataclass
class JoyReadConfig:
    node_name: str = "joy_read"
    joy_topic: str = "/joy"
    joint_command_topic: str = "/joint_commands"
    robot_description_topic: str = "/robot_description"
    ws_adds: str = "0.0.0.0"
    ws_port: int = 8765
    
# ======================= 手柄接收节点 =======================
# 收到手柄数据： {'left_col': 0.0, 'left_line': 0.0, 'right_col': 0.0, 'right_line': 0.0,
#                'A': 0, 'B': 0, 'X': 0, 'Y': 0, 'L1': 0, 'R1': 0, 'L2': 0, 'R2': 0}

@dataclass
class RobotConntrolConfig:
    ik_node: str = "ik_slove"
    # 左臂目标位姿话题（4x4 行优先，Float64MultiArray 共 16 个数）
    ik_sub_topic: str = "/end_pos"
    # 右臂目标位姿话题
    ik_sub_topic_right: str = "/end_pos_right"
    # 夹爪目标话题（Float64MultiArray: [左夹爪, 右夹爪]）
    ik_gripper_topic: str = "/gripper_cmd"
    joint_state_topic: str = "/joint_states"
    # IK 求解哪只手臂："both" / "left" / "right"
    ik_arm: str = "both"
    # ikpy 姿态模式："all" / "full" / "position" / None
    ik_orientation_mode: str = "all"
    # 左臂 IK 是否把腰部两个关节也作为优化变量；右臂始终固定腰部
    ik_left_use_waist: bool = True

    # -------- IK 遥操作（手柄 -> 末端位姿）参数 --------
    node_ik_teleop_name: str = "ik_teleop"
    ik_trans_speed: float = 0.10     # 摇杆打满时 XY 平移速度 m/s
    ik_z_speed: float = 0.05         # 上下按键速度 m/s
    ik_rot_speed: float = 0.60       # 姿态按键角速度 rad/s
    ik_gripper_speed: float = 1.00   # 夹爪开合速度（关节值/秒）
    ik_axes_deadzone: float = 0.15   # 摇杆死区
    ik_double_click_time: float = 0.30  # 双击判定时间窗（秒）

    # -------- 启动初始姿态 --------
    # JSON 字符串（关节名 -> 位置），留空表示不启用
    initial_joints: str = ""
    initial_pose_timeout: float = 15.0      # 等待到达初始姿态的超时（秒）
    initial_pose_tolerance: float = 0.01    # 判定到达初始姿态的误差（rad/m）
    initial_pose_publish_rate: float = 20.0 # 初始化阶段指令发布频率（Hz）


    node_JoyToCmd_name: str = "joy_to_cmd"
    joy_topic: str = "/joy"
    A_next_joint: str="A"
    A_pre_joint: str="B"
    speed_up: str="X"
    speed_down: str="Y"
    driver_axes: str="left_col"
    axes_deadzone: float = 0.15
    default_speed: float = 1.0
    max_speed: float = 10.0
    base_joint_speed: tuple = (0.6, 0.4, 0.2)


    node_name: str = "cmd_adapter"
    input_topic: str = "/joint_commands"
    output_topic: str = "/forward_position_controller/commands"
    robot_description_topic: str = "/robot_description"





@attrs.define(slots=False, auto_attribs=False)
class IkConfig:
    urdf_path = attrs.field(factory=lambda: Path("/home/wyx/robot/src/a2d_description/urdf/A2D.urdf"))
    left_chain = attrs.field(factory=_left_chain_factory)
    right_chain = attrs.field(factory=_right_chain_factory)
    left_movable_joints = attrs.field(factory=_left_movable_joints_factory)
    right_movable_joints = attrs.field(factory=_right_movable_joints_factory)
    left_locked_joints = attrs.field(factory=list)
    right_locked_joints = attrs.field(factory=_right_locked_joints_factory)


# ======================= 单例 =======================
# 脚本里直接 `from src.config.config import joy_teleop_config` 即可。
# joy_service_config = JoyServiceConfig()
# joy_read_config = JoyReadConfig()
# joy_teleop_config = JoyTeleopConfig()


