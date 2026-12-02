# 2026-12-01 ros_ws 过洞方案移植

目标工作空间：本仓库根目录 `2027_VANGUARD_NAV`。源：同机 `/home/c/ros_ws` 当天最终版本；不是早期 0.45 m 全局膨胀或缺洞顶的历史方案。

## 移植内容

- `pb_nav2_plugins`：TunnelLayer、PassageInflationLayer、CAD 地面/洞顶回波识别及 C++ 回归测试。
- `rmuc_2027_traversability.grid`：南北洞口基础代价 5；起伏路两侧各 1968 格设为 254。区域外不放行。
- MPC 和 PID 的 2027 配置：常规膨胀仍为 0.7 m / 4，洞口及入口使用独立 0.28 m / 12 软膨胀；保留 253 碰撞余量与 254 实时障碍。
- 点云转换增加 `sensor_z_offset=0.03`，修正 Gazebo 传感器与父 link 的高度差；CAD 洞顶边缘增加 0.02 m 水平匹配容差。
- MPC 控制器及依赖 common/controller/system_config/OSQP：矩形轮廓、路径采样、碰撞预测、两侧慢速对齐。`low_profile_test` 限速 0.4 m/s，洞内 0.25 m/s。
- `low_profile_test` 机器人、真值定位/里程计坐标修复、仿真启动参数，以及完整的 2027 运行地图、PCD、Gazebo 场地显示/碰撞资源。
- 当前模型直接引用的 150 个网格资源约 178 MB，均为普通文件，未使用 ros_ws 外部符号链接；真实洞顶保留。超大原始参考网格没有重复导入。资源来源与许可见模型 `UPSTREAM_README.md`。

原始 PGM SHA256：`48da965625b840853e319e16c7a373b8676c8816512697d24932ce704c5fcb2c`，与源一致。

现有 Z-Localization、costmap_transformer 接口保留。新增 `rmuc_2027_navigation.launch.py` 及对应 `*_rmuc_2027.launch.py`，MPC 只引用这套独立 2027 启动链。旧启动入口不被这次移植替换为另一套定位逻辑。现有 2027 行为树策略保留。

## 编译与启动

在仓库根目录运行；本机已有 ROS Humble 和原工程依赖。随包 OSQP 为官方 ROS Ubuntu 22.04 amd64 的 0.6 API 二进制，来源、SHA256 和版权保存在 `src/osqp_vendor/README.md` / `COPYRIGHT`。

```bash
source /opt/ros/humble/setup.bash
# 已构建的原导航依赖位于本工作空间时：
source install/setup.bash
colcon build --symlink-install --parallel-workers 2 --packages-select \
  osqp_vendor common system_config controller mpc_controller \
  pb_nav2_plugins fake_vel_transform sensor_scan_generation ign_sim_pointcloud_tool \
  small_gicp_relocalization rmoss_gz_base rmoss_gz_plugins \
  rmu_gazebo_simulator pb2025_nav_bringup sentry_decision_interfaces sentry_decision \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DFETCHCONTENT_UPDATES_DISCONNECTED=ON
source install/setup.bash
export IGN_IP=127.0.0.1 ROS_LOCALHOST_ONLY=1
```

洞口附近出生，手动目标验证，无需比赛输入：

```bash
ros2 launch sentry_decision tunnel_simulation.launch.py \
  robot_profile:=low_profile_test use_composition:=False
```

南侧另加 `spawn_config:="$PWD/src/sentry_decision/config/tunnel_spawn_south_test.yaml"`。

出生点运行行为树：

```bash
ros2 launch sentry_decision mpc_simulation.launch.py robot_profile:=low_profile_test
```

自动决策默认等待 MatchState，输入方法见决策包 README。不要同时启动旧决策或手动导航。低矮测试模型当前没有射击插件；它验证导航和停车，不能生成弹丸。

## 验证与证据

本目录保留源 ros_ws 南北四段实际通过的 JSON、最终方案说明、起伏路绕行和障碍保留结果。`source_manifest.json` 记录复制来源与文件 SHA256，后续本地适配以当前文件为准。2026-12-02 清理了重复启动入口、旧说明、Conan 文件及备份；清单中的对应条目仅表示当时的复制记录。

本次在目标工程完成：

- 16 个相关包构建成功；49 项 Python/ROS/资源完整性测试通过。
- C++ CAD 标注 2 项、MPC 路径/碰撞 6 项通过。
- 本工程资源的隔离全局/局部 Costmap2DROS 实验：两侧洞口均 `5 → 注入地面上方 12 cm 障碍后 254 → 移除后 5`。局部 odom 含俯仰和平移，检查完整 XYZ 转换。结果 `port_obstacle_retention.json`。
- 本工程隔离 Gazebo 的北侧实际往返均通过：正向到 `(14.3,13.5)` 真值误差 0.1243 m，反向到 `(11.85,13.5)` 误差 0.0516 m，均 Nav2 状态 4。结果 `port_north_forward.json` / `port_north_reverse.json`。使用最终 0.28 m 参数、低矮模型和真值定位，没有瞬移或关闭碰撞；不是 LIO 算法验收，也不是完整行为树巡逻补给验收。

可复现实验工具位于 `tools/validation/`。Costmap 实验使用独立 ROS_DOMAIN_ID，先编译 `passage_costmap_node`，再启动 `obstacle_layers.launch.py`，运行 `check_obstacle_retention.py`。这些工具默认读本工程资源，未引用 ros_ws 安装目录。

历史源记录里北侧 0.35 m 膨胀已能往返，南侧最终用 0.28 m 往返成功；本次同步采用最终 0.28 m。不能把先前失败或缺洞顶测试计入通过。
