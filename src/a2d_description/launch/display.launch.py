import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration


def generate_launch_description():
    package_name = 'a2d_description'
    package_path = get_package_share_path(package_name)

    urdf_file = os.path.join(package_path, 'urdf', 'A2D.urdf')

    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    debug_arg = DeclareLaunchArgument(
        name='debug',
        default_value='true',
        choices=['true', 'false'],
        description='Debug urdf file use joint state publisher gui'
    )

    rviz_config = os.path.join(package_path, 'rviz', 'a2d.rviz')

    return LaunchDescription([
        debug_arg,
        #用于计算正运动学解发布给/tf和/tf_static,并订阅/joint_state
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[
                {'robot_description': robot_description},
                {'publish_frequency': 100.0}
            ]
        ),
        #也就是前面的那个角度选择器
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            parameters=[{'rate': 100}],
            condition=IfCondition(LaunchConfiguration('debug'))
        ),
        #打开rviz并且加载对应的config
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config]
        ),
    ])
