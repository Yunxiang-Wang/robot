#!/usr/bin/env python3
"""手柄遥操作末端位姿：Joy -> 末端位姿（4x4 矩阵）。

键位映射：
    摇杆 axes：
        left_col / left_line    左臂前进后退 / 左右
        right_col / right_line  右臂前进后退 / 左右

    模式切换：
        SELECT                  单击在位置模式 / 姿态模式之间切换（左右臂同步）

    位置模式按键：
        UP / DOWN               左臂上升 / 下降
        Y / A                   右臂上升 / 下降

    夹爪（位置模式）：
        L2                      按住左夹爪慢慢闭合，松开慢慢打开
        R2                      按住右夹爪慢慢闭合，松开慢慢打开

    姿态模式按键：
        左臂：UP/DOWN 俯仰，LEFT/RIGHT 偏航，L1/L2 翻滚
        右臂：Y/A 俯仰，X/B 偏航，R1/R2 翻滚

    注意：姿态模式下 L2/R2 用于翻滚，不再驱动夹爪。

数据流：
    read_joy(JoyRead) --/joy--> ik_teleop
        --/end_pos, /end_pos_right--> ik_slove
        --/gripper_cmd--> ik_slove
    /joint_states --> 用于初始化目标位姿和夹爪目标

仿照 joy_teleop.py 的风格：参数声明、参数轮询、增量式积分、发布全部内容。
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Float64MultiArray
from src.config.config import (
    IkConfig,
    LOG_LEVEL,
    PARAM_CHECK_PERIOD,
    RobotConntrolConfig,
)
from src.ikapi.kinematics import create_kinematics
from robot_control.joint_defs import (
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    parse_initial_joints,
    parse_joint_limits,
)

config = RobotConntrolConfig()

AXES = {"left_col": 0, "left_line": 1, "right_col": 2, "right_line": 3}
BUTTON = {
    "A": 0,
    "B": 1,
    "X": 2,
    "Y": 3,
    "L1": 4,
    "R1": 5,
    "L2": 6,
    "R2": 7,
    "UP": 8,
    "DOWN": 9,
    "LEFT": 10,
    "RIGHT": 11,
    "SELECT":12,
    "START":13,
    "LEFT_AXES":14,
    "RIGHT_AXES":15,
}

LEFT_FINGER = "left_robotiq_finger_joint"
RIGHT_FINGER = "right_robotiq_finger_joint"
WAIST_JOINTS = ("idx01_waist_lift_joint", "idx02_waist_pitch_joint")


class IkTeleop(Node):
    """Joy -> 末端位姿目标（发布给 ik_slove）。"""
    def __init__(self, config=config):
        super().__init__(config.node_ik_teleop_name)
        self._param = {k: v for k, v in vars(config).items()}
        self.declare_param(self._param)
        self.get_logger().set_level(LOG_LEVEL)

        self._ik = create_kinematics()
        self._limits = self._load_limits()
        self._state: dict[str, float] = {}

        self._left_pose: np.ndarray | None = None
        self._right_pose: np.ndarray | None = None
        self._warned_no_pose = False

        self._gripper_targets: dict[str, float] = {
            LEFT_FINGER: 0.0,
            RIGHT_FINGER: 0.0,
        }
        self._gripper_ready = False

        # 若配置了启动初始姿态，直接用该姿态初始化末端位姿，
        # 避免首次 /joint_states（初始零位）把目标位姿拉回零位。
        raw_initial = self._param.get("initial_joints", "")
        if raw_initial:
            preset = parse_initial_joints(raw_initial)
            if preset:
                self._init_from_preset(preset)
            else:
                self.get_logger().warn(
                    "initial_joints 不是合法的 JSON 关节位置字典，已忽略"
                )

        # 姿态模式开关（SELECT 单击在位置模式 / 姿态模式间切换）
        self._left_rot_mode = False
        self._right_rot_mode = False

        self._prev_buttons = [0] * len(BUTTON)
        self._last_t = self._now()

        self.pub_left = self.create_publisher(
            Float64MultiArray, self._param["ik_sub_topic"], 10
        )
        self.pub_right = self.create_publisher(
            Float64MultiArray, self._param["ik_sub_topic_right"], 10
        )
        self.pub_gripper = self.create_publisher(
            Float64MultiArray, self._param["ik_gripper_topic"], 10
        )

        self.create_subscription(
            JointState, self._param["joint_state_topic"], self._on_joint_state, 10
        )
        self.create_subscription(Joy, self._param["joy_topic"], self._on_joy, 10)
        self.create_timer(PARAM_CHECK_PERIOD, self._get_param)

        self.get_logger().info(
            f"IK 遥操作节点已启动: joy={self._param['joy_topic']}, "
            f"left_pose={self._param['ik_sub_topic']}, "
            f"right_pose={self._param['ik_sub_topic_right']}, "
            f"gripper={self._param['ik_gripper_topic']}"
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
            urdf_xml = Path(IkConfig().urdf_path).read_text()
            return parse_joint_limits(urdf_xml)
        except Exception as exc:
            self.get_logger().warn(f"加载 URDF 关节限位失败，夹爪使用默认 0~0.8: {exc}")
            return {}

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _locked_finger_state(values: dict[str, float]) -> dict[str, float]:
        """计算末端位姿时把夹爪关节固定为 0。

        IK 链的末端 link 是随 *_robotiq_finger_joint 转动的指节。若把实际
        夹爪角度代入 FK，夹爪一开合目标位姿就会跟着变；而 IK 求解时又用
        实际夹爪角，两边不一致会迫使手臂关节大幅补偿，表现为关节突变。
        """
        reference = dict(values)
        reference[LEFT_FINGER] = 0.0
        reference[RIGHT_FINGER] = 0.0
        return reference

    def _init_from_preset(self, preset: dict[str, float]):
        """用启动初始姿态初始化末端位姿和夹爪目标。"""
        reference = self._locked_finger_state(preset)
        if all(name in reference for name in (*WAIST_JOINTS, *LEFT_ARM_JOINTS)):
            self._left_pose = self._ik.forward_left(reference)
        if all(name in reference for name in (*WAIST_JOINTS, *RIGHT_ARM_JOINTS)):
            self._right_pose = self._ik.forward_right(reference)
        if all(name in preset for name in (LEFT_FINGER, RIGHT_FINGER)):
            self._gripper_targets[LEFT_FINGER] = preset[LEFT_FINGER]
            self._gripper_targets[RIGHT_FINGER] = preset[RIGHT_FINGER]
            self._gripper_ready = True
        self.get_logger().info("已使用初始关节姿态初始化末端位姿")

    # ---------------- 订阅回调 ----------------
    def _on_joint_state(self, msg: JointState):
        for name, value in zip(msg.name, msg.position):
            self._state[name] = float(value)

        if (
            self._left_pose is None
            and all(name in self._state for name in (*WAIST_JOINTS, *LEFT_ARM_JOINTS))
        ):
            self._left_pose = self._ik.forward_left(
                self._locked_finger_state(self._state)
            )
        if (
            self._right_pose is None
            and all(name in self._state for name in (*WAIST_JOINTS, *RIGHT_ARM_JOINTS))
        ):
            self._right_pose = self._ik.forward_right(
                self._locked_finger_state(self._state)
            )

        if not self._gripper_ready and all(
            name in self._state for name in (LEFT_FINGER, RIGHT_FINGER)
        ):
            self._gripper_targets[LEFT_FINGER] = self._state[LEFT_FINGER]
            self._gripper_targets[RIGHT_FINGER] = self._state[RIGHT_FINGER]
            self._gripper_ready = True

    def _on_joy(self, msg: Joy):
        now = self._now()
        dt = min(max(now - self._last_t, 1e-6), 0.1)
        self._last_t = now

        buttons = list(msg.buttons) + [0] * max(0, len(BUTTON) - len(msg.buttons))
        axes = list(msg.axes) + [0.0] * max(0, 4 - len(msg.axes))

        def axis(name: str) -> float:
            value = float(axes[AXES[name]])
            if abs(value) < self._param["ik_axes_deadzone"]:
                return 0.0
            return value

        def button(name: str) -> bool:
            return bool(buttons[BUTTON[name]])

        def pressed(name: str) -> bool:
            idx = BUTTON[name]
            return bool(buttons[idx]) and not bool(self._prev_buttons[idx])

        # SELECT 单击切换位置模式 / 姿态模式（左右臂同步切换）
        if pressed("SELECT"):
            rot_mode = not (self._left_rot_mode or self._right_rot_mode)
            self._left_rot_mode = rot_mode
            self._right_rot_mode = rot_mode
            self.get_logger().info(
                f"姿态模式: {'开' if rot_mode else '关'}"
            )

        trans = self._param["ik_trans_speed"] * dt
        z_step = self._param["ik_z_speed"] * dt
        rot = self._param["ik_rot_speed"] * dt

        left_changed = False
        right_changed = False
        if self._left_pose is not None:
            pose = self._left_pose
            dx = axis("left_col") * trans          # 前(+)/后(-)
            dy = -axis("left_line") * trans        # 右(-y)/左(+y)
            dz = 0.0
            if not self._left_rot_mode:
                if button("UP"):
                    dz += z_step
                if button("DOWN"):
                    dz -= z_step
            if dx or dy or dz:
                pose[:3, 3] += np.array([dx, dy, dz], dtype=float)
                left_changed = True

            if self._left_rot_mode:
                roll = (int(button("L1")) - int(button("L2"))) * rot
                pitch = (int(button("UP")) - int(button("DOWN"))) * rot
                yaw = (int(button("LEFT")) - int(button("RIGHT"))) * rot
                if roll or pitch or yaw:
                    self._left_pose = self._apply_rotation(pose, roll, pitch, yaw)
                    left_changed = True
        elif not self._warned_no_pose:
            self._warned_no_pose = True
            self.get_logger().warn("尚未收到 /joint_states，目标位姿未初始化")

        if self._right_pose is not None:
            pose = self._right_pose
            dx = axis("right_col") * trans
            dy = -axis("right_line") * trans
            dz = 0.0
            if not self._right_rot_mode:
                if button("Y"):
                    dz += z_step
                if button("A"):
                    dz -= z_step
            if dx or dy or dz:
                pose[:3, 3] += np.array([dx, dy, dz], dtype=float)
                right_changed = True

            if self._right_rot_mode:
                roll = (int(button("R1")) - int(button("R2"))) * rot
                pitch = (int(button("Y")) - int(button("A"))) * rot
                yaw = (int(button("X")) - int(button("B"))) * rot
                if roll or pitch or yaw:
                    self._right_pose = self._apply_rotation(pose, roll, pitch, yaw)
                    right_changed = True

        gripper_changed = False
        if self._gripper_ready:
            # 姿态模式下 L2/R2 用于翻滚，不再驱动夹爪，保持当前夹爪目标
            if not self._left_rot_mode:
                gripper_changed |= self._update_gripper(
                    LEFT_FINGER, button("L2"), dt
                )
            if not self._right_rot_mode:
                gripper_changed |= self._update_gripper(
                    RIGHT_FINGER, button("R2"), dt
                )

        if left_changed:
            self.pub_left.publish(self._pose_msg(self._left_pose))
        if right_changed:
            self.pub_right.publish(self._pose_msg(self._right_pose))
        if gripper_changed:
            msg_g = Float64MultiArray()
            msg_g.data = [
                float(self._gripper_targets[LEFT_FINGER]),
                float(self._gripper_targets[RIGHT_FINGER]),
            ]
            self.pub_gripper.publish(msg_g)

        self._prev_buttons = list(buttons[: len(BUTTON)])

    # ---------------- 工具函数 ----------------
    def _update_gripper(self, name: str, closing: bool, dt: float) -> bool:
        lim = self._limits.get(name)
        lower = lim.lower if lim is not None else 0.0
        upper = lim.upper if lim is not None else 0.8
        step = self._param["ik_gripper_speed"] * dt
        old = self._gripper_targets[name]
        if closing:
            new = min(upper, old + step)
        else:
            new = max(lower, old - step)
        if abs(new - old) < 1e-9:
            return False
        self._gripper_targets[name] = new
        return True

    def _apply_rotation(self, pose: np.ndarray, roll: float, pitch: float,
                        yaw: float) -> np.ndarray:
        cr, sr = np.cos(roll), np.sin(roll)
        cp, sp = np.cos(pitch), np.sin(pitch)
        cy, sy = np.cos(yaw), np.sin(yaw)
        rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=float)
        ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
        rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
        delta = rz @ ry @ rx
        result = pose.copy()
        result[:3, :3] = delta @ pose[:3, :3]
        return result

    def _pose_msg(self, pose: np.ndarray) -> Float64MultiArray:
        msg = Float64MultiArray()
        msg.data = np.asarray(pose, dtype=float).reshape(-1).tolist()
        return msg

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
        node = IkTeleop()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
