"""A2D 机器人关节定义 —— 全包共用的单一事实来源。

任何模块需要关节名列表时都应从这里导入，不要各自硬编码。
关节名与 URDF 中的 <joint name="..."> 必须一字不差，写错的关节会被
robot_state_publisher 静默丢弃（不报错，模型却少一截）。
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

# ---------------------------------------------------------------------------
# 关节名
# ---------------------------------------------------------------------------

# 腰部 + 头部（4 个）
WAIST_HEAD_JOINTS = [
    'idx01_waist_lift_joint',    # prismatic，单位米
    'idx02_waist_pitch_joint',
    'idx03_head_yaw_joint',
    'idx04_head_pitch_joint',
]

# 左臂 7 个：idx05 .. idx11
LEFT_ARM_JOINTS = [f'idx{i + 4:02d}_left_arm_joint{i}' for i in range(1, 8)]

# 右臂 7 个：idx12 .. idx18
RIGHT_ARM_JOINTS = [f'idx{i + 11:02d}_right_arm_joint{i}' for i in range(1, 8)]

# 18 个主动关节。
# 顺序必须与 config/controllers.yaml 里 forward_position_controller.joints 一致，
# 否则指令会被下发到错误的关节上。
ARM_JOINTS = WAIST_HEAD_JOINTS + LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
# robot_state_publisher / GenericSystem 自动联动推导，这里不要发布。
GRIPPER_JOINTS = [
    'left_robotiq_finger_joint',
    'right_robotiq_finger_joint',
]

# /joint_states 中应该出现的全部关节
ALL_JOINTS = ARM_JOINTS + GRIPPER_JOINTS

# 下发给 forward_position_controller 的顺序 = 摇操作可选择的顺序
# （18 个主动关节 + 2 个夹爪母关节）
# 必须与 config/controllers.yaml 里 controllers.joints 完全一致。
CMD_JOINTS = ARM_JOINTS + GRIPPER_JOINTS

# prismatic 关节（单位是米，其余为弧度）
PRISMATIC_JOINTS = frozenset({'idx01_waist_lift_joint'})

# ---------------------------------------------------------------------------
# URDF 解析
# ---------------------------------------------------------------------------

# 这些类型不可控，不参与 /joint_states
SKIP_JOINT_TYPES = frozenset({'fixed', 'floating'})


@dataclass(frozen=True)
class JointLimit:
    """URDF <limit> 的解析结果。"""
    lower: float
    upper: float
    velocity: float
    effort: float


def parse_joint_limits(urdf_xml):
    """从 URDF 字符串提取所有可控关节的限位。

    跳过 fixed / floating 关节，以及带 <mimic> 的从动关节。
    没有 <limit> 的关节退化成 ±pi / 1.0，避免下游出现 KeyError。
    """
    root = ET.fromstring(urdf_xml)
    limits: dict[str, JointLimit] = {}

    for joint in root.findall('joint'):
        name = joint.get('name')
        if not name or joint.get('type') in SKIP_JOINT_TYPES:
            continue
        if joint.find('mimic') is not None:
            continue

        limit = joint.find('limit')
        if limit is None:
            limits[name] = JointLimit(-math.pi, math.pi, 1.0, 1.0)
            continue

        limits[name] = JointLimit(
            lower=float(limit.get('lower', -math.pi)),
            upper=float(limit.get('upper', math.pi)),
            velocity=float(limit.get('velocity', 1.0)),
            effort=float(limit.get('effort', 1.0)),
        )

    return limits


def default_limits():
    """没有 URDF 时的兜底限位。"""
    return {name: JointLimit(-math.pi, math.pi, 1.0, 1.0) for name in ALL_JOINTS}


def order_positions(names,positions,joint_order):
    """把任意顺序的关节位置重排成 joint_order 的顺序，缺失的补 0.0。

    JointState 里 name/position 的配对是唯一可靠的映射方式，
    不能假设对方按你的顺序发布。
    """
    order = CMD_JOINTS if joint_order is None else joint_order
    lookup = dict(zip(names, positions))
    return [float(lookup.get(name, 0.0)) for name in order]


def max_velocity(limits: dict[str, JointLimit], names: list[str]) -> list[float]:
    """按 names 顺序取出速度上限。"""
    return [limits[n].velocity if n in limits else 1.0 for n in names]


def parse_initial_joints(raw):
    """解析启动初始姿态参数（JSON 字符串或 dict）。

    返回 {关节名: 目标位置}，非法输入返回空 dict。
    """
    if not raw:
        return {}
    if isinstance(raw, str):
        try:
            raw = json.loads(raw)
        except (TypeError, ValueError):
            return {}
    if not isinstance(raw, dict):
        return {}

    result = {}
    for name, value in raw.items():
        try:
            result[str(name)] = float(value)
        except (TypeError, ValueError):
            continue
    return result
