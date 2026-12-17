"""摇杆末端位姿遥操作启动文件（手柄驱动机械臂 IK）。

    ros2 launch robot_control teleop.launch.py
    ros2 launch robot_control teleop.launch.py rviz:=false
    ros2 launch robot_control teleop.launch.py speed:=0.5
    ros2 launch robot_control teleop.launch.py init_pose:=false

节点关系：
    read_joy(JoyRead) --/joy--> ik_teleop
        --/end_pos, /end_pos_right, /gripper_cmd--> ik_slove
        --/joint_commands--> joint_cmd_adapter
        --/forward_position_controller/commands--> controller_manager
        --> mock_components/GenericSystem --state_interface--> joint_state_broadcaster
        --/joint_states--> robot_state_publisher --/tf--> rviz2
        --/joint_states--> ik_teleop / ik_slove（初始化种子与固定关节）

与 robot.launch.py 的唯一区别：用 ik_teleop + ik_slove 取代
joint_state_publisher_gui，所以内部以 gui:=false 复用 robot.launch.py。

启动后 ik_slove 会先以有限时间下发 INITIAL_JOINTS 中的初始姿态，
待 /joint_states 到达该姿态后再接受遥操作输入；ik_teleop 也会用该姿态
初始化左右臂末端位姿，避免第一帧零位 /joint_states 拉回零位。
可用 init_pose:=false 关闭该行为。
"""

import json

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# 启动初始姿态（与 joint_state_publisher_gui 截图中的滑条位置一致）
INITIAL_JOINTS = {
    'idx01_waist_lift_joint': 0.312,
    'idx02_waist_pitch_joint': 0.569,
    'idx03_head_yaw_joint': -0.076,
    'idx04_head_pitch_joint': 0.0,
    'idx05_left_arm_joint1': 1.986,
    'idx06_left_arm_joint2': -0.739,
    'idx07_left_arm_joint3': 1.290,
    'idx08_left_arm_joint4': 0.888,
    'idx09_left_arm_joint5': 0.050,
    'idx10_left_arm_joint6': -1.271,
    'idx11_left_arm_joint7': 0.0,
    'idx12_right_arm_joint1': -1.613,
    'idx13_right_arm_joint2': 0.855,
    'idx14_right_arm_joint3': -1.659,
    'idx15_right_arm_joint4': -0.968,
    'idx16_right_arm_joint5': 0.050,
    'idx17_right_arm_joint6': 0.995,
    'idx18_right_arm_joint7': 0.0,
    'left_robotiq_finger_joint': 0.0,
    'right_robotiq_finger_joint': 0.0,
}


def generate_launch_description():
    control_path = get_package_share_path('robot_control')

    speed_arg = DeclareLaunchArgument(
        'speed', default_value='1.0',
        description='末端位姿遥操作速度倍率（相对于默认平移/旋转/夹爪速度）',
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true', choices=['true', 'false'],
        description='是否打开 RViz2',
    )
    port_arg = DeclareLaunchArgument(
        'port', default_value='8765',
        description='手柄 websocket 服务端口（由 read_joy 监听）',
    )
    init_pose_arg = DeclareLaunchArgument(
        'init_pose', default_value='true', choices=['true', 'false'],
        description='启动时先移动到预设初始姿态',
    )

    # 复用 robot.launch.py：只要 ros2_control 那部分，不要 GUI 滑条
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(control_path / 'launch' / 'robot.launch.py')
        ),
        launch_arguments={
            'gui': 'false',
            'rviz': LaunchConfiguration('rviz'),
        }.items(),
    )

    def launch_nodes(context, *args, **kwargs):
        speed = float(LaunchConfiguration('speed').perform(context))
        init_pose = LaunchConfiguration('init_pose').perform(context).lower() == 'true'
        initial_joints = (
            json.dumps(INITIAL_JOINTS, ensure_ascii=False) if init_pose else ''
        )
        return [
            # 手柄数据接收：websocket -> /joy
            Node(
                package='JoyRead',
                executable='read_node',
                name='joy_read',
                output='screen',
                parameters=[{
                    'ws_adds': '0.0.0.0',
                    'ws_port': ParameterValue(
                        LaunchConfiguration('port'), value_type=int),
                }],
            ),

            # /joy -> /end_pos, /end_pos_right, /gripper_cmd
            Node(
                package='robot_control',
                executable='ik_teleop',
                name='ik_teleop',
                output='screen',
                parameters=[{
                    'joy_topic': '/joy',
                    'joint_state_topic': '/joint_states',
                    'ik_sub_topic': '/end_pos',
                    'ik_sub_topic_right': '/end_pos_right',
                    'ik_gripper_topic': '/gripper_cmd',
                    'ik_trans_speed': 0.10 * speed,
                    'ik_z_speed': 0.05 * speed,
                    'ik_rot_speed': 0.60 * speed,
                    'ik_gripper_speed': 1.00 * speed,
                    'ik_axes_deadzone': 0.15,
                    'ik_double_click_time': 0.30,
                    'initial_joints': initial_joints,
                }],
            ),

            # 目标位姿 -> IK -> /joint_commands
            Node(
                package='robot_control',
                executable='ik_slove',
                name='ik_slove',
                output='screen',
                parameters=[{
                    'joint_state_topic': '/joint_states',
                    'ik_sub_topic': '/end_pos',
                    'ik_sub_topic_right': '/end_pos_right',
                    'ik_gripper_topic': '/gripper_cmd',
                    'input_topic': '/joint_commands',
                    'ik_arm': 'both',
                    'ik_orientation_mode': 'all',
                    'ik_left_use_waist': True,
                    'initial_joints': initial_joints,
                    'initial_pose_timeout': 15.0,
                    'initial_pose_tolerance': 0.01,
                    'initial_pose_publish_rate': 20.0,
                }],
            ),
        ]

    return LaunchDescription([
        speed_arg,
        rviz_arg,
        port_arg,
        init_pose_arg,
        robot,
        OpaqueFunction(function=launch_nodes),
    ])
