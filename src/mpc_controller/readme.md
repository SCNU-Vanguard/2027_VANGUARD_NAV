# MPC 局部路径控制器

基于 [ros_motion_planning](https://github.com/ai-winter/ros_motion_planning) 的 ROS 2 移植，接入深北莫导航框架。Nav2 插件为 `rmp::controller::MPCController`，提供路径跟踪、矩形轮廓碰撞预测及洞口低速对齐。

## 编译

在本仓库工作空间根目录执行，先完成主 README 的 ROS Humble 系统依赖安装：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --symlink-install --parallel-workers 2 \
  --packages-select osqp_vendor common system_config controller mpc_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

当前使用工作空间中的 `osqp_vendor` 提供 OSQP 0.6 API，Eigen、glog、Protobuf 使用系统依赖。构建不再使用 Conan；二进制来源和版权见 [OSQP 说明](../osqp_vendor/README.md)。

## 运行

统一入口位于 `sentry_decision`，同时处理机器人模型、速度门控和导航参数，避免独立入口绕过门控：

```bash
ros2 launch sentry_decision mpc_simulation.launch.py robot_profile:=low_profile_test
```

手动 RViz 导航加 `navigation_mode:=manual`。完整依赖构建、真实洞顶过洞证据和限制见 [移植说明](../../docs/ros_ws_20261201/README.md)，行为树与补给操作见 [决策包说明](../sentry_decision/README.md)。

2027 基础参数为 `src/core/controller/mpc_controller/config/nav2_params_rmuc_2027.yaml`；低矮模型的限速和洞口参数由统一入口按 `robot_profile` 设置。同目录的 `nav2_params.yaml` 保留供旧场地配置使用。

RViz 可查看：

- `/red_standard_robot1/FollowPath/mpc_trajectory`
- `/red_standard_robot1/FollowPath/local_plan`
- `/red_standard_robot1/FollowPath/target_point`
