# 教程
## 手柄配置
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





