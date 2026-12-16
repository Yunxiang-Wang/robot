# 教程
sudo apt install ros-jazzy-ros2-control ros-jazzy-ros2-controllers
sudo apt install ros-jazzy-rqt-joint-trajectory-controller


ros2 param set /arm_teleop speed_scale 0.3


## 手柄配置
`sudo apt install ros-${ROS_DISTRO}-joint-state-publisher ros-${ROS_DISTRO}-joint-state-publisher-gui`安装state_publisher
本机内运行`joy_client.py`
wsl通过`websockets`接收数据
## 关闭condaconda config --set auto_activate_base false
自动激活
由于conda环境会和本机环境有冲突，所以需要关闭conda自动激活环境``
##  创建ros2功能包
`ros2 pkg create <package-name> --build-type (cmake,ament_cmake,ament_python} --dependencies名字> --license Apache-2.0`
创建功能包在src文件夹下面创建
ros2 pkg create demo1 --build-type ament_python --dependencies rclpy --license Apache-2.0
### 列出功能包
列出所有功能包的名字
`ros2 pkg executables`
列出某一个功能包的名字
`ros2 pkg executables turtlesim`
## colcon使用
使用colcon只编译一个包
`colcon test --packages-select YOUR_PKG_NAME`
python编译直接链接，也就是src的代码和install的代码同步
`colcon build --symlink-install`
## 功能包代码编写
在功能包的文件夹下面编写py文件，并把入口函数写入setup.py
`read_node=demo1.read_joy:main`
首先需要运行`source install/setup.bash`
使用`ros2 pkg list | grep demo1`这个命令可以找到该功能包
使用`ros2 run demo1 read_node`可以运行这个节点

输出某个话题的内容`ros2 topic echo /cmd_vel `或者输出一次`ros2 topic echo /cmd_vel --once`
查看话题的输出频率`ros2 topic hz /cmd_vel`


你的意思是我现在的系统就是从joint_commands获取到的指令直接写到了jointstate，如果使用gazebo的情况下，gazebo会根据仿真情况从joint_commands计算jointstate，但是他们两个不一定相等对吧
如果使用真机就是命令发送给真机，然后从真机读取jointstate
`共同的骨架是：/joint_states 永远是 joint_state_broadcaster 从 state_interface 读出来发的，三种情况只有"谁在往 state_interface 写"不同。`




话题/joy的数据sensor_msgs/JointState类型

'def json_to_joy(json_str):
    d = json_str
    msg = Joy()
    # 按你现在的顺序填充 axes
    msg.axes = [
        d["left_col"],
        d["left_line"],
        d["right_col"],
        d["right_line"],
    ]
    msg.buttons = [
        d["A"],
        d["B"],
        d["X"],
        d["Y"],
        d["L1"],
        d["R1"],
        d["L2"],
        d["R2"],
    ]
    return msg'

