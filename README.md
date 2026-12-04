# MUGV TurtleBot3 三车连续轨迹跟踪

本项目在 ROS 2 Humble 下，用一台 PC 控制三台 TurtleBot3 跟踪各自的 **4 m × 3 m 场地离线轨迹**。启动后，每台车的航点服务读取 YAML，轨迹生成节点对整条路线做分段线性插值，控制器以 20 Hz 使用参考速度前馈和前置点位置反馈。中间航点不安排停车，参考序列结束后发布零速度并记录跟踪误差。

- `src/patrol_pkg/` 包含离线节点、三车启动文件、航点配置和 RViz 配置。
- `src/robot_interfaces/` 包含参考轨迹消息和航点服务。
- `src/FILES/` 包含现行启动命令、4 m × 3 m 演示 GIF 和早期实验记录。

[参考实现 ros2_decoupling_control_law](https://github.com/isarlab-department-engineering/ros2_decoupling_control_law) 由 ISARLab 发布。本项目参考其三节点流程和前置点解耦控制律，`robot_interfaces` 接口定义基于该仓库中标注为 MIT 的接口包。

## 准备和构建

使用 Ubuntu 22.04、ROS 2 Humble 和系统 Python。按 [TurtleBot3 官方 PC Setup](https://emanual.robotis.com/docs/en/platform/turtlebot3/quick-start/#pc-setup) 准备官方依赖。Gazebo 仿真需要 `gazebo_ros` 和 `turtlebot3_gazebo`。

将本仓库用作 colcon 工作区，或把 `src/patrol_pkg` 和 `src/robot_interfaces` 放入现有 TurtleBot3 工作区的 `src/`。从工作区根目录运行：

```bash
conda deactivate
which python3  # 应为 /usr/bin/python3
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/patrol_pkg src/robot_interfaces --ignore-src -r -y
colcon build --packages-up-to patrol_pkg --symlink-install
source install/setup.bash
```

从旧版升级时，先清理该工作区中 `patrol_pkg` 的旧构建与安装产物，再重新构建，以免已删除的入口仍出现在已有安装目录中。

## 实车运行

让 PC 和三辆车处于同一网络，并使用相同的 `ROS_DOMAIN_ID`。在各车上设置对应的 `TURTLEBOT3_MODEL`，再用各自的命名空间启动 bringup。例如在第一辆车上运行：

```bash
ros2 launch turtlebot3_bringup robot.launch.py namespace:=tb3_1
```

另外两台分别使用 `tb3_2` 和 `tb3_3`。启动 PC 端跟踪前，确认三台车的 `/<命名空间>/odom` 都在发布，并将车辆放到航点配置约定的起点和朝向。三份配置位于 `src/patrol_pkg/config/`，`waypoints_m` 按里程计坐标轴表示相对于初始前置点的米制位移。

```bash
ros2 launch patrol_pkg three_tb3_offline.launch.py
```

可加 `start_rviz:=true` 查看参考和实际前置点轨迹。默认参考速度为 `0.07 m/s`。节点向各车的 `/<命名空间>/cmd_vel` 发送控制指令，`goal_reached` 由参考轨迹越过航点时触发。参考轨迹按时间推进，实车偏离路线或受阻时应停止实验并确认车辆停稳。

## Gazebo 仿真

打开两个终端，在各自终端加载 ROS 2 和工作区环境。若同一网络中有实车，两个仿真终端都设置 `ROS_LOCALHOST_ONLY=1` 并使用同一个独立的 `ROS_DOMAIN_ID`。

终端 A 启动 Gazebo 和三台模拟 Burger：

```bash
ros2 launch patrol_pkg three_tb3_gazebo.launch.py
```

终端 B 使用 Gazebo 时钟跟踪路线：

```bash
ros2 launch patrol_pkg three_tb3_offline.launch.py use_sim_time:=true start_rviz:=true
```

无界面运行时，给 Gazebo 启动命令加 `gui:=false`，并省略 `start_rviz:=true`。
