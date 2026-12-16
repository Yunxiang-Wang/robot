#!/usr/bin/env python3
"""摇杆遥操作：Joy -> /joint_commands（JointState）。

操作（参数全部在 src/config/config.py 的 JoyTeleopConfig 里）：
    A / B          上一个 / 下一个关节（20 个：18 个主动关节 + 2 个手指）
    左摇杆左右      增减当前关节（第一个轴，axes[0]）
    X / Y          加速 / 减速（0.25x ~ 2x）
    L1             当前关节归零
    R1             冻结 / 解冻（冻结时忽略摇杆，保持当前目标）

为什么是增量式：摇杆偏转代表速度，目标位置按 dt 积分，松手即停。

数据流：
    read_joy(JoyRead) --/joy--> joy_teleop --/joint_commands--> joint_cmd_adapter
        --/forward_position_controller/commands--> controller_manager

注意：本节点始终发布全部 20 个关节，未选中的关节保持原值。
      不要只发当前关节——joint_cmd_adapter 对缺失关节会补 0.0，会造成跳变。
"""

from __future__ import annotations

import sys
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import String
from src.config.config import RobotConntrolConfig,PARAM_CHECK_PERIOD, LOG_LEVEL
from robot_control.joint_defs import (CMD_JOINTS,GRIPPER_JOINTS,PRISMATIC_JOINTS,JointLimit,parse_joint_limits,)

config=RobotConntrolConfig()

AXES={"left_col":0,"left_line":1,"right_col":2,"right_line":3}
BUTTON={"A":0,"B":1,"X":2,"Y":3,"L1":4,"R1":5,"L2":6,"R2":7,"UP":8,"DOWN":9,"LEFT":10,"RIGHT":11}

class JoyTeleop(Node):
    """增量式摇杆遥操作。"""
    def __init__(self,config=config):
        super().__init__(config.node_JoyToCmd_name)
        self._param = {k: v for k, v in vars(config).items()}
        self.declare_param(self._param)
        self.get_logger().set_level(LOG_LEVEL)

        self._last_t = self._now()
        self._joints = CMD_JOINTS
        self._target = {name: 0.0 for name in CMD_JOINTS}
        self._limits = {}
        self.num_joint=len(self._joints)
        self._axes = [0.0] * len(AXES)
        self._buttons = [0] * len(BUTTON)
        self._prev_buttons = [0] * len(BUTTON)
        self._idx = 0 % len(self._joints)
        self.speed=self._param["default_speed"]
        self.max_speed=self._param["max_speed"]
        self.base_joint_speed=self._param["base_joint_speed"]

        latched = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE,)
        self.create_subscription(String, self._param["robot_description_topic"], self._on_urdf, latched)
        self.create_timer(PARAM_CHECK_PERIOD, self._get_param)
        self.create_subscription(Joy, self._param["joy_topic"], self._pub, 10)
        self._pub = self.create_publisher(JointState, self._param["input_topic"], 10)
        self._log_joint()

    def declare_param(self,param):
        for k,v in param.items():
            self.declare_parameter(k,v)
    def _get_param(self,):
        for k,v in self._param.items():
            new_value=self.get_parameter(k).value
            if  new_value==self._param[k]:
                continue
            self.get_logger().info(f"参数从{self._param[k]}更改为{new_value}")
            self._param[k]=new_value
    # ---------------- 回调 ----------------

    def _integrate(self, dt):
        """第一个摇杆轴 → 当前选中关节的增量（按 URDF 限位钳制）。"""
        axis = self._axes[AXES[self._param["driver_axes"]]]
        if abs(axis) < self._param["axes_deadzone"]:
            return

        joint = self._joints[self._idx]
        if joint in PRISMATIC_JOINTS:
            base = self._param["base_joint_speed"][0]        # 升降关节单位是米
        elif joint in GRIPPER_JOINTS:
            base = self._param["base_joint_speed"][2]
        else:
            base = self._param["base_joint_speed"][1]

        step = axis * base * self.speed * dt
        target = self._target[joint] + step


        lim = self._limits.get(joint)
        if lim is not None:                     
            target = min(max(target, lim.lower), lim.upper)
        self._target[joint] = target
    
    def _log_joint(self):
        joint = self._joints[self._idx]
        self.get_logger().info(f'[{self._idx + 1}/{len(self._joints)}] {joint} = {self._target[joint]:+.3f}')

    def _pressed(self,idx) -> bool:
        """判断是否刚刚按下（上升沿），避免长按重复触发。"""
        return bool(self._buttons[idx]) and not bool(self._prev_buttons[idx])

    def _log_speed(self):
        self.get_logger().info(f'关节倍数{self.base_joint_speed},基础倍数{self.speed},',)

    def _handle_buttons(self):
        if self._pressed(BUTTON[self._param["A_next_joint"]]):
            self._idx = (self._idx + 1) % self.num_joint
            self._log_joint()
        if self._pressed(BUTTON[self._param["A_pre_joint"]]):
            self._idx = (self._idx - 1) % len(self._joints)
            self._log_joint()
        if self._pressed(BUTTON[self._param["speed_up"]]):
            self.speed+=1
            self.speed=min(max(0,self.speed),self.max_speed)
            self._log_speed()
        if self._pressed(BUTTON[self._param["speed_down"]]):
            self.speed-=1
            self.speed=min(max(0,self.speed),self.max_speed)
            self._log_speed()


    def _on_urdf(self, msg: String) -> None:
        limits = parse_joint_limits(msg.data)
        if not limits:
            self.get_logger().warn('URDF 里没解析到关节限位，将不做限位保护')
            return
        self._limits = limits  # dict[str, JointLimit]
        self.get_logger().info('已经载入关节的限位')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9
    # ---------------- 主循环 ----------------
    def _pub(self,msg):
        now = self._now()
        dt = max(now - self._last_t, 1e-6)
        self._last_t = now
        self._buttons=msg.buttons
        self._axes=msg.axes
        self._handle_buttons()
        self._integrate(dt)
        self._prev_buttons = list(self._buttons)
        
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(CMD_JOINTS)
        msg.position = [self._target[name] for name in CMD_JOINTS]
        self._pub.publish(msg)

    


def main():
    rclpy.init()
    node = None
    try:
        node = JoyTeleop()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
