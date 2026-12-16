#!/usr/bin/env python3
"""IK 求解节点。

数据流：
    /joint_states (sensor_msgs/JointState)
        -> IK 初始种子，同时提供腰部/手指等固定关节的当前值
    /end_pos (std_msgs/Float64MultiArray, 4x4 行优先共 16 个数)
        -> 左臂目标末端位姿
    /end_pos_right (std_msgs/Float64MultiArray, 4x4 行优先共 16 个数)
        -> 右臂目标末端位姿
    /gripper_cmd (std_msgs/Float64MultiArray, [左夹爪, 右夹爪])
        -> 夹爪目标位置
    /joint_commands (sensor_msgs/JointState, 全部 20 个 CMD_JOINTS)
        -> joint_cmd_adapter -> forward_position_controller

求解规则：
    - 左臂：腰部两个关节（升降/旋转）也参与 IK 优化
    - 右臂：腰部固定在当前 /joint_states 值，只优化 7 个手臂关节
    - 夹爪：使用 /gripper_cmd 目标值，不参与 IK

参数（见 src/config/config.py 的 RobotConntrolConfig）：
    ik_arm               求解范围："both" / "left" / "right"
    ik_orientation_mode  ikpy orientation_mode，默认 all
    ik_left_use_waist    左臂 IK 是否优化腰部，默认 True
"""

from __future__ import annotations

import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from src.config.config import RobotConntrolConfig, PARAM_CHECK_PERIOD, LOG_LEVEL
from src.ikapi.kinematics import create_kinematics
from robot_control.joint_defs import (
    CMD_JOINTS,
    parse_initial_joints,
    parse_joint_limits,
)

config = RobotConntrolConfig()

LEFT_FINGER = "left_robotiq_finger_joint"
RIGHT_FINGER = "right_robotiq_finger_joint"
WAIST_LIFT = "idx01_waist_lift_joint"
WAIST_PITCH = "idx02_waist_pitch_joint"


class IkSolve(Node):
    """订阅目标位姿 -> IK -> 发布关节位置。"""
    def __init__(self, config=config):
        super().__init__(config.ik_node)
        self._param = {k: v for k, v in vars(config).items()}
        self.declare_param(self._param)
        self.get_logger().set_level(LOG_LEVEL)

        self._ik = create_kinematics()
        self._state: dict[str, float] = {}
        self._solutions: dict[str, float] = {}
        self._gripper: dict[str, float] = {}
        self._limits = self._load_limits()
        self._warned_no_state = False

        # 启动初始姿态：持续下发目标关节角，直到 /joint_states 到达或超时
        self._init_done = True
        self._init_target: dict[str, float] = {}
        self._init_match_count = 0
        self._init_start = 0.0
        self._init_timer = None
        self._setup_initial_pose()

        # 输出格式与 joy_teleop 相同：JointState -> /joint_commands
        self.pub = self.create_publisher(JointState, self._param["input_topic"], 10)
        self.create_subscription(
            JointState, self._param["joint_state_topic"], self._current_state, 10
        )
        self.create_timer(PARAM_CHECK_PERIOD, self._get_param)

        arm_mode = str(self._param.get("ik_arm", "both")).strip().lower()
        if arm_mode not in ("both", "left", "right"):
            self.get_logger().warn(f"未知 ik_arm={arm_mode!r}，按 both 处理")
            arm_mode = "both"

        if arm_mode in ("both", "left"):
            self.create_subscription(
                Float64MultiArray,
                self._param["ik_sub_topic"],
                lambda msg: self._slove("left", msg),
                10,
            )
        if arm_mode in ("both", "right"):
            self.create_subscription(
                Float64MultiArray,
                self._param["ik_sub_topic_right"],
                lambda msg: self._slove("right", msg),
                10,
            )
        self.create_subscription(
            Float64MultiArray,
            self._param["ik_gripper_topic"],
            self._on_gripper,
            10,
        )

        self.get_logger().info(
            f"IK 节点已启动: arm={arm_mode}, "
            f"left_pose={self._param['ik_sub_topic']}, "
            f"right_pose={self._param['ik_sub_topic_right']}, "
            f"gripper={self._param['ik_gripper_topic']}, "
            f"joint_state={self._param['joint_state_topic']}, "
            f"cmd={self._param['input_topic']}"
        )

    def declare_param(self, param):
        for k, v in param.items():
            self.declare_parameter(k, v)
            # 同步 launch 传入的覆盖值，避免初始化阶段读到配置默认值
            param[k] = self.get_parameter(k).value

    def _get_param(self):
        for k, v in self._param.items():
            new_value = self.get_parameter(k).value
            if new_value == self._param[k]:
                continue
            self.get_logger().info(f"参数从{self._param[k]}更改为{new_value}")
            self._param[k] = new_value

    def _load_limits(self):
        try:
            urdf_xml = Path(self._ik.urdf_path).read_text()
            return parse_joint_limits(urdf_xml)
        except Exception as exc:
            self.get_logger().warn(f"加载 URDF 关节限位失败，将不做限位钳制: {exc}")
            return {}

    def _setup_initial_pose(self):
        raw_initial = self._param.get("initial_joints", "")
        if not raw_initial:
            return

        preset = parse_initial_joints(raw_initial)
        if not preset:
            self.get_logger().warn(
                "initial_joints 不是合法的 JSON 关节位置字典，已忽略初始姿态"
            )
            return

        target = {n: v for n, v in preset.items() if n in CMD_JOINTS}
        if len(target) != len(preset):
            unknown = sorted(set(preset) - set(CMD_JOINTS))
            self.get_logger().warn(f"初始姿态包含未知关节，已忽略: {unknown}")
        if not target:
            return

        if self._limits:
            for name, value in list(target.items()):
                lim = self._limits.get(name)
                if lim is not None:
                    target[name] = min(max(value, lim.lower), lim.upper)

        self._init_target = target
        self._init_done = False
        self._init_match_count = 0
        self._init_start = time.monotonic()
        rate = max(float(self._param.get("initial_pose_publish_rate", 20.0)), 1.0)
        self._init_timer = self.create_timer(1.0 / rate, self._init_step)
        self.get_logger().info(
            f"开始移动到初始姿态: {len(target)} 个关节, 发布频率 {rate:.1f} Hz"
        )

    def _init_step(self):
        if self._init_done:
            return
        self._publish_command(overrides=self._init_target)

        target = self._init_target
        if all(name in self._state for name in target):
            error = max(abs(self._state[name] - value) for name, value in target.items())
        else:
            error = float("inf")

        tolerance = float(self._param.get("initial_pose_tolerance", 0.01))
        if error <= tolerance:
            self._init_match_count += 1
        else:
            self._init_match_count = 0

        if self._init_match_count >= 5:
            self._finish_init(f"已到达初始姿态（最大误差 {error:.4f}）")
            return

        timeout = float(self._param.get("initial_pose_timeout", 15.0))
        if time.monotonic() - self._init_start > timeout:
            self._finish_init(
                f"等待到达初始姿态超时({timeout:.1f}s)，继续使用当前状态",
                warn=True,
            )

    def _finish_init(self, message: str, warn: bool = False):
        self._init_done = True
        if self._init_timer is not None:
            self._init_timer.cancel()
            self._init_timer = None
        if warn:
            self.get_logger().warn(message)
        else:
            self.get_logger().info(message)

    # ---------------- 订阅回调 ----------------
    def _current_state(self, msg: JointState):
        for joint, value in zip(msg.name, msg.position):
            self._state[joint] = float(value)

    def _on_gripper(self, msg: Float64MultiArray):
        if not self._init_done:
            return
        if len(msg.data) < 1:
            self.get_logger().warn("夹爪指令为空，已忽略")
            return
        self._gripper[LEFT_FINGER] = float(msg.data[0])
        if len(msg.data) >= 2:
            self._gripper[RIGHT_FINGER] = float(msg.data[1])
        self._publish_command()

    def _slove(self, arm: str, msg: Float64MultiArray):
        if not self._init_done:
            return
        if len(msg.data) != 16:
            self.get_logger().warn(
                f"{arm} 目标位姿应为 4x4 共 16 个数，收到 {len(msg.data)} 个，已忽略"
            )
            return

        pose = np.asarray(msg.data, dtype=float).reshape(4, 4)

        if not self._state and not self._warned_no_state:
            self._warned_no_state = True
            self.get_logger().warn("尚未收到 /joint_states，IK 初始种子将使用全 0")

        orientation_mode = self._param.get("ik_orientation_mode", "all")
        if orientation_mode in ("", "none", "None"):
            orientation_mode = None

        waist_lift = self._state.get(WAIST_LIFT, 0.0)
        waist_pitch = self._state.get(WAIST_PITCH, 0.0)
        seed = dict(self._state)
        seed.update(self._solutions)

        try:
            if arm == "left":
                use_waist = bool(self._param.get("ik_left_use_waist", True))
                solution = self._ik.inverse_left_arm(
                    pose,
                    initial_position=seed,
                    gripper_joint=self._current_gripper(LEFT_FINGER),
                    waist_lift=waist_lift,
                    waist_pitch=waist_pitch,
                    orientation_mode=orientation_mode,
                    use_waist=use_waist,
                )
            else:
                locked_values = {
                    name: self._state.get(name, 0.0)
                    for name in self._ik.right_locked_joint_names
                }
                solution = self._ik.inverse_right_arm(
                    pose,
                    initial_position=seed,
                    gripper_joint=self._current_gripper(RIGHT_FINGER),
                    locked_values=locked_values,
                    waist_lift=waist_lift,
                    waist_pitch=waist_pitch,
                    orientation_mode=orientation_mode,
                )
        except Exception as exc:
            self.get_logger().error(f"{arm} IK 求解失败: {exc}")
            return

        self._solutions.update(solution)
        self._publish_command()

    def _current_gripper(self, name: str) -> float:
        return float(self._gripper.get(name, self._state.get(name, 0.0)))

    def _publish_command(self, overrides: dict[str, float] | None = None):
        # 与 joy_teleop 一样发布全部 CMD_JOINTS，避免 adapter 对缺失关节补 0 造成跳变
        command = {name: self._state.get(name, 0.0) for name in CMD_JOINTS}
        command.update(self._solutions)
        command.update(self._gripper)
        if overrides:
            command.update(overrides)

        if self._limits:
            for name in CMD_JOINTS:
                lim = self._limits.get(name)
                if lim is not None:
                    command[name] = min(max(command[name], lim.lower), lim.upper)

        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = list(CMD_JOINTS)
        out.position = [float(command[name]) for name in CMD_JOINTS]
        self.pub.publish(out)

    def destroy_node(self):
        try:
            self._ik.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = IkSolve()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
