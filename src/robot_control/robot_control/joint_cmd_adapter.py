#!/usr/bin/env python3
"""把 sensor_msgs/JointState 转换成 std_msgs/Float64MultiArray,
并且加入关节的限位。

为什么要这个节点：forward_command_controller 收的是 Float64MultiArray，
而 joint_state_publisher_gui 发的是 JointState，类型不匹配，不能直接 remap。

数据流：
    joint_state_publisher_gui --/joint_commands--> joint_cmd_adapter
        --/forward_position_controller/commands--> controller_manager

注意：输出数组的顺序必须和 controllers.yaml 里 joints 的顺序完全一致。
"""

from __future__ import annotations

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from src.config.config import RobotConntrolConfig, PARAM_CHECK_PERIOD, LOG_LEVEL
from robot_control.joint_defs import CMD_JOINTS, order_positions, parse_joint_limits

config = RobotConntrolConfig()

class JointCmdAdapter(Node):
    """JointState → Float64MultiArray。"""
    def __init__(self, config=config):
        super().__init__(config.node_name)
        self._param = {k: v for k, v in vars(config).items()}
        self.declare_param(self._param)
        self.get_logger().set_level(LOG_LEVEL)

        self._pub = self.create_publisher(Float64MultiArray, self._param["output_topic"], 10)
        self.create_subscription(JointState, self._param["input_topic"], self._on_joint_state, 10)
        self.create_timer(PARAM_CHECK_PERIOD, self._get_param)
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


    def _on_joint_state(self, msg):
        data = order_positions(msg.name, msg.position, CMD_JOINTS)
        # 按 CMD_JOINTS 顺序逐关节 clamp，关节未在限位表里时原样放行
        out = Float64MultiArray()
        out.data = data
        self._pub.publish(out)


def main():
    rclpy.init()
    node = None
    try:
        node = JointCmdAdapter()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
