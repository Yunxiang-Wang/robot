"""摇杆遥操作启动文件（手柄驱动机械臂）。

    ros2 launch robot_control teleop_joint.launch.py
    ros2 launch robot_control teleop_joint.launch.py rviz:=false
    ros2 launch robot_control teleop_joint.launch.py speed:=0.5

节点关系：
    read_joy(JoyRead) --/joy--> joy_teleop --/joint_commands--> joint_cmd_adapter
        --/forward_position_controller/commands--> controller_manager
        --> mock_components/GenericSystem --state_interface--> joint_state_broadcaster
        --/joint_states--> robot_state_publisher --/tf--> rviz2

与 robot.launch.py 的唯一区别：用 joy_teleop 取代 joint_state_publisher_gui，
所以内部以 gui:=false 复用 robot.launch.py。
"""

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    control_path = get_package_share_path('robot_control')

    speed_arg = DeclareLaunchArgument(
        'speed', default_value='0.8',
        description='摇杆打满时的关节速度（rad/s 或 m/s）',
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true', choices=['true', 'false'],
        description='是否打开 RViz2',
    )
    port_arg = DeclareLaunchArgument(
        'port', default_value='8765',
        description='手柄 websocket 服务端口（由 read_joy 监听）',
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

    return LaunchDescription([
        speed_arg,
        rviz_arg,
        port_arg,
        robot,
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
        Node(
            package='robot_control',
            executable='joy_teleop',
            name='joy_teleop',
            output='screen',
            parameters=[{
                'joy_topic': 'joy',
                'command_topic': 'joint_commands',
                'publish_rate': 50.0,
                'max_speed': ParameterValue(
                    LaunchConfiguration('speed'), value_type=float),
                'deadzone': 0.15,
            }],
        ),
    ])
