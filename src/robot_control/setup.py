import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'robot_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wyx',
    maintainer_email='82608711@qq.com',
    description='A2D 机器人的控制逻辑与编码器驱动',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # 真机驱动：读编码器 -> /joint_states
            'encoder_bridge = robot_control.encoder_bridge:main',
            # 仿真编码器：/joint_commands -> 延迟/惯性 -> /joint_states
            'sim_encoder = robot_control.sim_encoder:main',
            # JointState -> Float64MultiArray（喂 forward_command_controller）
            'joint_cmd_adapter = robot_control.joint_cmd_adapter:main',
            # 摇杆遥操作：Joy -> /joint_commands（替代 GUI 滑条）
            'joy_teleop = robot_control.joy_teleop:main',
            # 手柄末端位姿遥操作：Joy -> /end_pos、/end_pos_right、/gripper_cmd
            'ik_teleop = robot_control.ik_teleop:main',
            # IK 求解：目标位姿 -> /joint_commands
            'ik_slove = robot_control.ik_slove:main',
        ],
    },
)
