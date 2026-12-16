"""ros2_control 真机/仿真启动文件。

    ros2 launch robot_control robot.launch.py                # 带 GUI 滑条 + RViz
    ros2 launch robot_control robot.launch.py gui:=false      # 接真机，手动发指令
    ros2 launch robot_control robot.launch.py rviz:=false     # 不打开 RViz

节点关系：
    joint_state_publisher_gui --/joint_commands--> joint_cmd_adapter
        --/forward_position_controller/commands--> controller_manager
        --command_interface--> hardware(mock_components/GenericSystem)
        --state_interface--> joint_state_broadcaster --/joint_states--> robot_state_publisher
        --/tf, /tf_static--> rviz2
"""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from src.config.config import RobotConntrolConfig

config=RobotConntrolConfig()
def generate_launch_description():
    control_path = get_package_share_path('robot_control')
    description_path = get_package_share_path('a2d_description')

    urdf_file = description_path / 'urdf' / 'A2D.urdf'
    robot_description = urdf_file.read_text()

    controllers_yaml = control_path / 'config' / 'controllers.yaml'
    rviz_config = description_path / 'rviz' / 'a2d.rviz'

    gui_arg = DeclareLaunchArgument(
        'gui', default_value='true', choices=['true', 'false'],
        description='是否启动滑条 GUI（发指令到 forward_position_controller）',
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true', choices=['true', 'false'],
        description='是否打开 RViz2',
    )
    controller_arg = DeclareLaunchArgument(
        'controller', default_value='forward_position_controller',
        description='启动哪个控制器（forward_position_controller 或 joint_trajectory_controller）',
    )

    gui_condition = IfCondition(LaunchConfiguration('gui'))
    rviz_condition = IfCondition(LaunchConfiguration('rviz'))

    return LaunchDescription([
        gui_arg,
        rviz_arg,
        controller_arg,

        # 发布 /robot_description + 由 /joint_states 计算 /tf
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[
                {'robot_description': robot_description},
                {'publish_frequency': 100.0},
            ],
        ),

        # ros2_control 核心节点：加载 URDF 里的 <ros2_control> 硬件插件
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            output='screen',
            parameters=[
                {'robot_description': robot_description},
                str(controllers_yaml),
            ],
        ),

        # broadcaster 必须先起，否则 RViz 没有 TF
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_state_broadcaster',
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
        ),

        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                LaunchConfiguration('controller'),
                '--controller-manager', '/controller_manager',
            ],
            output='screen',
        ),

        # 滑条 GUI；输出重定向到 /joint_commands，避免和 broadcaster 抢 /joint_states
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
            parameters=[{'rate': 50}],
            remappings=[('joint_states', 'joint_commands')],
            condition=gui_condition,
        ),

        # JointState -> Float64MultiArray
        # 注意：这里【不能】加 gui_condition。
        # 遥操作模式（gui:=false）下由 joy_teleop 发 /joint_commands，
        # 仍然需要这个 adapter 转成 Float64MultiArray 才能喂给 controller。
        Node(
            package='robot_control',
            executable='joint_cmd_adapter',
            name='joint_cmd_adapter',
            output='screen',
            parameters=[{
                'input_topic': 'joint_commands',
                'output_topic': 'forward_position_controller/commands',
            }],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', str(rviz_config)],
            condition=rviz_condition,
        ),
    ])
