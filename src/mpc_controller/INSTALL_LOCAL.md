# 本机安装与运行

安装环境：Ubuntu 22.04 amd64、ROS 2 Humble，工作空间 `/home/c/ros_ws`。
源码提交：`21a812d3699d66605818850568d6e48451cee0ca`。

## 启动 MPC 仿真

在终端执行：

```bash
source /home/c/ros_ws/install/setup.bash
ros2 launch mpc_controller mpc_simulation.launch.py
```

默认启动已有的 rmuc_2027 场地、机器人、导航和 RViz，并使用 MPC。
使用 2025 场地时加 `world:=rmuc_2025`。
Gazebo 已启动时加 `start_simulator:=False`；无图形导航时加 `use_rviz:=False`。

参数位于本包的 `config/nav2_params_rmuc_2027.yaml` 和
`config/nav2_params.yaml`，FollowPath 插件为
`rmp::controller::MPCController`。线速度各轴范围为 ±0.6 m/s，角速度范围为
±3 rad/s，控制周期为 0.05 s。MPC 上游实现使用 map 坐标，本配置将局部
代价地图的 global_frame 设为 map。

RViz 可添加 Path 话题：

```text
/red_standard_robot1/FollowPath/mpc_trajectory
/red_standard_robot1/FollowPath/local_plan
```

前瞻点 MarkerArray：`/red_standard_robot1/FollowPath/target_point`。

## 重新编译

```bash
cd /home/c/ros_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=4 MAKEFLAGS=-j4 colcon build \
  --packages-select osqp_vendor common system_config controller mpc_controller \
  --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

OSQP 使用工作空间内的 `src/osqp_vendor`，无需 sudo 或 Conan 下载。
ROS 官方二进制内的 OSQP 为 0.6.2，与本控制器所用 0.6 API 兼容，已实际
验证求解。原项目建议的 0.6.3 源码下载在安装时持续超时。

安装修复包括 glog 链接、OSQP 头文件与依赖声明、配置文件安装及通过
ament 索引查找配置。原有导航启动入口仍可单独使用。

## 已完成验证

- 五个包编译安装成功；rosdep 系统依赖检查通过。
- 动态库链接检查无缺失库、无未解析符号。
- pluginlib 加载 MPC、读取配置、激活及清理通过。
- 独立 DDS 域内，以测试坐标变换和直线路径调用实际 MPC 求解，得到
  `vx=0.329267, vy=0, wz=0`。
- 仿真 launch 参数解析通过。未运行完整 Gazebo 场地导航或实车测试。
