# 基于ROS2和navigation2的自动巡检机器人
## 1、项目介绍1
本项目基于ROS2和navigation实现的巡检机器人。

实现给定点，自动巡检并拍照

各功能包如下：
- fishbot_navigation2 机器人导航 发布地图
- fishrot_app_cpp 测试导航接口cpp
- fishrot_application 测试导航接口python
- fishrot_description 机器人描述及关节发布
- patrol_cpp_fishbot 巡检机器人代码
- speak_interfaces 语音模块的自定义消息接口
## 2、使用方法
基于版本：

- 系统版本 Ubuntu 22.04
- ROS 版本 ROS2-Humble
### 2.1 安装依赖

建图采用slam-toolbox，导航使用Navigation2,仿真为Gazebo，运动控制采用 ros2-control
### 2.2 运行
- 构建功能包 先构建消息接口
```shell
colcon build --packages-select speak_interfaces
source install/setup.bash
colcon build
```
- 启动gazebo

```shell
ros2 launch fishrot_desctiption gazebo_sim.launch.py
```
- 启动导航 
```shell
ros2 launch fishbot_navigation2 navigation2.launch.py
```
- 启动语音服务和巡检
```shell
ros2 launch patrol_cpp_fishbot launch_speak_patrol.launch.py
```
## 3.作者