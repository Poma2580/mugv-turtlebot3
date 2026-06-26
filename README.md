# MUGV TurtleBot3 Waypoint Tracking

本仓库记录 ROS2 Humble 下 TurtleBot3 多车航点跟踪实验的自定义代码与实验文件。当前重点是使用 PC 控制 2 台 TurtleBot3 Burger 和 1 台 TurtleBot3 Waffle，根据 YAML 航点文件完成轻量级 P 控制航点跟踪。

本仓库只包含本实验新增内容，不包含完整 TurtleBot3 官方源码。

## 仓库内容

```text
src/
  FILES/       # 实验计划、启动命令、轨迹文件、进展记录
  patrol_pkg/  # ROS2 Python 包，包含航点跟踪节点、launch 和 YAML 航点
```

主要代码：

- `src/patrol_pkg/patrol_pkg/simple_waypoint_follower.py`：单车 P 控制航点跟踪节点
- `src/patrol_pkg/launch/three_tb3_follow.launch.py`：PC 端三车一键启动 launch
- `src/patrol_pkg/config/*.yaml`：正方形测试航点和三车 2m 场地航点

## PC 前置要求

建议使用以下环境：

- Ubuntu 22.04
- ROS2 Humble
- TurtleBot3 官方 PC 依赖
- VS Code、MobaXterm、代理工具按个人需要安装
- PC 和 TurtleBot3 连接同一个 WiFi / LAN
- PC 与所有小车使用相同 `ROS_DOMAIN_ID`

TurtleBot3 官方安装参考：

https://emanual.robotis.com/docs/en/platform/turtlebot3/quick-start/#pc-setup

重要：ROS2 / TurtleBot3 运行前不要使用 conda 环境，避免 `rclpy`、`lxml`、RViz、Gazebo 等依赖冲突。每次运行前建议确认：

```bash
conda deactivate
which python3
```

期望输出：

```text
/usr/bin/python3
```

## 官方依赖准备

先按 ROBOTIS e-Manual 完成 TurtleBot3 PC Setup，并在工作空间中准备官方依赖包。例如工作空间结构可以是：

```text
~/turtlebot3_ws/
  src/
    turtlebot3/
    turtlebot3_msgs/
    turtlebot3_simulations/
    DynamixelSDK/
    FILES/
    patrol_pkg/
```

其中 `turtlebot3`、`turtlebot3_msgs`、`turtlebot3_simulations`、`DynamixelSDK` 等官方包请按官方文档获取。本仓库只提供 `FILES` 和 `patrol_pkg`。

## 下载本项目

如果已经有一个准备好的 `~/turtlebot3_ws`，可以在工作空间中下载本仓库，再把本项目的两个目录复制到 `src/` 下：

```bash
cd ~/turtlebot3_ws
git clone https://github.com/Poma2580/mugv-turtlebot3.git mugv-turtlebot3
cp -r mugv-turtlebot3/src/FILES src/
cp -r mugv-turtlebot3/src/patrol_pkg src/
```

如果你直接把本仓库作为工作空间根目录使用，也需要额外补齐官方 TurtleBot3 依赖包。

## 构建

```bash
cd ~/turtlebot3_ws
conda deactivate
source /opt/ros/humble/setup.bash
colcon build --packages-select patrol_pkg --symlink-install
source install/setup.bash
```

使用 `--symlink-install` 后，修改 Python 源码或 YAML 文件时更方便。若新增了文件或入口，建议重新构建一次。

## 单车运行

启动前先确保小车端 bringup 已经正常运行，PC 端可以看到 `/odom`，并且可以通过 `/cmd_vel` 控制小车。

默认运行：

```bash
cd ~/turtlebot3_ws
conda deactivate
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run patrol_pkg simple_waypoint_follower
```

指定某一台车的 2m 场地航点：

```bash
ros2 run patrol_pkg simple_waypoint_follower --ros-args \
  -p waypoint_file:=/home/bit/turtlebot3_ws/src/patrol_pkg/config/tb3_1_2m_waypoints.yaml
```

可选航点文件：

```text
src/patrol_pkg/config/square_waypoints.yaml
src/patrol_pkg/config/tb3_1_2m_waypoints.yaml
src/patrol_pkg/config/tb3_2_2m_waypoints.yaml
src/patrol_pkg/config/tb3_3_2m_waypoints.yaml
```

## 多车协同运行

三台小车分别在各自树莓派上启动 bringup，并使用命名空间区分话题：

```bash
# tb3_1 Burger
ros2 launch turtlebot3_bringup robot.launch.py namespace:=tb3_1

# tb3_2 Burger
ros2 launch turtlebot3_bringup robot.launch.py namespace:=tb3_2

# tb3_3 Waffle
ros2 launch turtlebot3_bringup robot.launch.py namespace:=tb3_3
```

PC 端一键启动三车航点跟踪：

```bash
cd ~/turtlebot3_ws
conda deactivate
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch patrol_pkg three_tb3_follow.launch.py
```

该 launch 会启动三个 `simple_waypoint_follower`，分别订阅：

```text
/tb3_1/odom -> /tb3_1/cmd_vel
/tb3_2/odom -> /tb3_2/cmd_vel
/tb3_3/odom -> /tb3_3/cmd_vel
```

## 安全停车

实验中建议随时准备一个终端持续发布 0 速度，遇到异常可立即停车：

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

多车命名空间下可以分别发布：

```bash
ros2 topic pub -r 10 /tb3_1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

把 `tb3_1` 替换成 `tb3_2` 或 `tb3_3` 即可。

## 坐标约定

当前 2m x 2m 实验场地采用：

```text
左下角 = (0, 0)
向右 = +x
向上 = +y
```

YAML 中的 `waypoints_m` 是相对初始点的米制位移。程序启动后会读取第一帧 `/odom`，把该位置作为局部起点 `(0, 0)`。

TurtleBot3 常用约定：

```text
小车启动时车头方向约等于 +x
小车左侧约等于 +y
逆时针旋转是正角速度 angular.z
```
