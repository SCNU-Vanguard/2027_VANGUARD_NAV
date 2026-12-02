# 当前决策已替换（2026-12-01）

当前策略为北侧过洞、红方前哨白线区域巡逻与返回出生点模拟补给，详见 [README.md](README.md)。
下文保留导航调试历史，其中旧决策点位、策略测试工具和进攻回防说明已失效。
旧 `strategy_rmuc_2027_sim.yaml`、`strategy_rmuc_2027_wall_test.yaml` 已移出活动包。
原始场地/机器人碰撞及洞口净高限制保持有效；不能使用历史缺顶模型结果宣称过洞成功。

## 低矮模型最新状态（2026-12-01）

已加入 `robot_profile:=low_profile_test`，北侧恢复真实几何后的局部导航正向与反向均成功，结果分别为 `log/visible_tunnel/low_north_full_forward.json`、`low_north_reverse.json`。旧高模型净高不足的说明不适用于该低矮模型。当前低矮模型移除了射击插件；自动决策入口默认仍为 example，需显式传入模型参数。完整行为树路线未因此自动视为通过，详见 README。

## 当前洞口修复与可见测试（2026-12-01）

两侧起伏路已按用户要求设为运行时代价 254，规划绕行；原 PGM/PCD 与 Gazebo 场地保持不变。
洞口及入口独立软膨胀半径改为 0.28 m、衰减 12，洞内基础代价 5；其余区域维持 0.7 m / 4。
253 碰撞余量、254 障碍及实时新增障碍保持有效。

修复雷达传感器相对父 link 的 0.03 m 高度偏移，并给 CAD 洞顶边缘增加 0.02 m 水平匹配容差，避免洞顶回波被误当竖直墙。
标注仅匹配地面/洞顶高度区间。隔离代价地图注入地面上方 0.12 m 障碍后，两侧局部/全局均升为 254，移除后恢复。

新增 `robot_profile:=low_profile_test` 临时低矮车（橙色），保留原模型；仅此配置启用两侧慢速对齐，洞内 0.25 m/s、其他区域最高 0.4 m/s。
原示例车最高 1.2 m/s，但其高度超过真实洞口，不能作为物理过洞车型。临时模型结果不能替代待提供的龟哨真实模型验收。

```bash
source /home/c/ros_ws/install/setup.bash
export IGN_IP=127.0.0.1 ROS_LOCALHOST_ONLY=1
ros2 launch sentry_decision tunnel_simulation.launch.py robot_profile:=low_profile_test use_composition:=False
```

南侧测试另加 `spawn_config:=/home/c/ros_ws/src/sentry_decision/config/tunnel_spawn_south_test.yaml`。
Gazebo、RViz 均可见；入口为手动导航模式，无需比赛输入。
实际到达记录及失败记录保存在 `/home/c/ros_ws/log/visible_tunnel/`，最新验收说明见 `TUNNEL_COST_FIX.md`。

---

> 更新：原先“6/6 过洞”使用的简化碰撞网格缺少洞顶，不能作为真实洞口验收，结论撤回。
> 最新几何修复已扩展到全场两侧：凸台、洞口、坡道和起伏路面均恢复原 CAD 三角面；原 PGM/PCD 未修改。
> 中心净高约 0.250 m，当前示例机器人仅弹箱顶就约 0.326 m，云台更高。
> 用户实际使用龟哨，将在提供真实模型后接入并重新验收过洞；最终目标仍为过洞。
> 历史记录：起伏路曾设置为可通过；现已改为两侧禁行。专用对齐仅对新增低矮测试车启用。
> 洞口追加独立软膨胀：基础代价 5、半径 0.35 m、衰减系数 12；其他区域仍为 0.7 m / 4，真实障碍和 253 碰撞余量不降低。MPC 平面速度上限提高到 1.2 m/s，自动决策系数改为 1.0；斜向总速度也受限。参数启动时加载，修改后重启。
> 四处路径与动态障碍测试通过，但当前示例车实际测试仍卡在起伏路上；详见 /home/c/ros_ws/log/PASSAGE_COSTMAP_ADJUSTMENT.md。
> 全场逐顶点核对及本轮 MPC 三点往返结果见 /home/c/ros_ws/log/FIELD_GEOMETRY_REPAIR.md。
> 性能优化：默认加载轻量运行网格，主要行驶区 X=3..25 m、Z≤0.8 m 仍使用原始 CAD；相机预览默认 640×360/10 Hz，激光采样率不变。完整原始网格保留作对照。
> 最新性能、地形高度及导航回归见 /home/c/ros_ws/log/FIELD_PERFORMANCE_OPTIMIZATION.md。
> 下文的旧路线测试属于历史过程，不能替代恢复真实几何后的全场验收。完整模型比简化模型更占内存，加载和仿真运行开销增加。

# 当前工作空间：2027 场地 + MPC + VANGUARD 决策

从 `/home/c/VANGUARD/2027_VANGUARD_NAV/src` 移入 `sentry_decision` 和
`sentry_decision_interfaces`，参考提交 `cb9d5c8ef4b09021fa1bc60d47449566af6eec6f`。
原 VANGUARD 工作空间未修改。

## 启动

只启动这一套入口，终端执行：

```bash
cd /home/c/ros_ws
source install/setup.bash
export IGN_IP=127.0.0.1
export ROS_LOCALHOST_ONLY=1
ros2 launch sentry_decision mpc_simulation.launch.py
```

默认启动后台 2027 Gazebo、机器人、Point-LIO/地形感知、Gazebo 真值全局定位、MPC Nav2、RViz、决策和速度门控。
Gazebo 物理和传感器保持运行；默认不再同时显示第二个 Gazebo 3D 视图，以减轻本机核显负载。
需要查看 Gazebo 场地时加 `gz_extra_args:='-r'`。
初始没有比赛输入，机器人等待。Gazebo 已单独启动时加 `start_simulator:=False`。
纯后台测试加 `use_rviz:=False gz_extra_args:='-r -s'`。
需要原 1920×1080/30 Hz 相机时加 `sensor_profile:=full`；默认 `balanced` 适合导航测试。

自动决策模式下用决策节点下发目标。需要在 RViz 手动指定目标时，改用
`navigation_mode:=manual` 启动：此模式不启动比赛决策，只保留导航速度超时门控，
无需发布比赛数据。两种模式分别启动。
这个入口禁用手柄节点，最终 `/red_standard_robot1/cmd_vel` 仅由
`sentry_velocity_gate` 发布。MPC 的 `FollowPath/local_plan` 接入速度转换节点。

当前仿真定位不产生 VANGUARD Z-loc 的定位质量消息，因此本入口
`require_localization:=false`；仍检查新鲜的 map→base_footprint TF。
此设置不能等同于通过了定位质量验证。若接入实际定位状态，可使用
`require_localization:=true` 并向对应话题提供状态。

## 自动场景测试

先启动上面的仿真，再开一个终端执行：

```bash
cd /home/c/ros_ws
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
python3 src/sentry_decision/tools/simulation_scenario.py \
  --output /home/c/ros_ws/log/sentry_simulation_result.json \
  --ros-args -r __ns:=/red_standard_robot1 \
  -r /tf:=/red_standard_robot1/tf \
  -r /tf_static:=/red_standard_robot1/tf_static
```

测试周期发布模拟比赛状态，执行开局三点、低血量补给、恢复继续进攻、低弹量补给、
前哨摧毁回防、到达后定时切防守点、比赛数据超时停车和比赛结束停车；退出时发送
比赛结束。JSON 记录策略转换、map 位姿、Gazebo 底盘里程计真值和最终速度。
仿真与测试须使用相同 ROS_DOMAIN_ID；后台回归使用 174，Gazebo 分区为
`IGN_PARTITION=ros_ws_multipoint`；最终界面实例使用日常默认域。

## 手动输入

下面命令周期发布开局数据，Ctrl+C 后输入超时停车：

```bash
ros2 topic pub -r 10 /red_standard_robot1/decision/match_state \
  sentry_decision_interfaces/msg/MatchState \
  '{is_play: 4, mode: 0, own_hp: 400, bullet_allowance: 300, outpost_hp: 1500}'
```

将 `own_hp` 改为 100 测补给；将 `bullet_allowance` 改为 10 测低弹量；
将 `outpost_hp` 改为 0 测回防；`is_play: 0` 表示比赛结束。只运行一个比赛输入发布者。

```bash
ros2 topic echo /red_standard_robot1/decision/status
ros2 topic info /red_standard_robot1/cmd_vel --verbose
```

## 点位与范围

`config/strategy_rmuc_2027_sim.yaml` 是出生区短程测试策略：
开局 `(3,3) → (2,3) → (3,2.8)`，补给 `(3,2)`，防守 `(2,2)/(2,3)`。
这些是测试角色点位，不代表赛场实际补给站/前哨/防守位置。
地形区域规则在此测试策略中关闭，防守等待缩短为 3 秒；原策略保存在
`config/strategy.yaml`。可用 `strategy_file:=/absolute/path.yaml` 替换。

Nav2 途经点行为树使用独立 XML，明确 `base_footprint`，修复默认 `base_link`
不存在的问题。其余导航入口仍使用各自原配置。

早期验证仅覆盖出生区域；最新多点验收见本文末尾，仍未覆盖全场坡道、隧道及实车。
姿态、扫描和自旋标记是决策输出，本次没有实现云台/下位机对应动作。

## 本机验证结果（2026-11-23）

- `colcon` 编译通过，28 项单元/ROS 接口/启动接线测试通过。
- 真实 2027 Gazebo + Point-LIO/small_gicp + Nav2/MPC 联合场景通过，测试约 23 秒。
- 三个开局点成功、低血量补给停车、补给恢复进攻、低弹量补给、前哨摧毁回防、
  到达防守点后 3 秒切点、输入超时及比赛结束停车均通过。
- Gazebo 底盘里程计记录显示机器人实际移动，X 约 2.02–2.97 m、Y 约 1.97–2.95 m。
- 最终话题仅有 `sentry_velocity_gate` 一个速度发布者。
- 结果：`/home/c/ros_ws/log/sentry_simulation_result.json`；场景日志：
  `/home/c/ros_ws/log/sentry_simulation_scenario.log`；完整启动日志：
  `/home/c/ros_ws/log/sentry_gazebo_launch.log`。
- small_gicp 偶发不收敛告警仍存在，本轮出生区测试保持有效 TF 并完成全部场景。
  本次没有测试定位失效的实车恢复能力，也没有进行全场路线验收。

重新编译决策相关包：

```bash
cd /home/c/ros_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select sentry_decision_interfaces sentry_decision pb2025_nav_bringup --symlink-install
source install/setup.bash
```

## 启动显示问题修复（2026-11-25）

导航 launch 的布尔反向判断改为 `UnlessCondition`，同时兼容 true/false 和 True/False。
本机仿真入口统一设置 `ROS_LOCALHOST_ONLY=1`，避免当前网络环境下组件服务发现异常。
手动发布比赛数据或检查话题的其他终端也先执行 `export ROS_LOCALHOST_ONLY=1`。
已重新启动带界面的仿真：RViz 收到 560×300 地图，机器人描述正常，全部 link 的
map TF 可用，mesh 无缺失，Nav2/MPC 激活。检查结果见
`/home/c/ros_ws/log/rviz_data_check.json`。

## 卡墙修复与绕墙回归（2026-11-25）

2027 MPC 配置的 `robot_radius` 从 0.20 m 调为 0.36 m。仿真轮子包络为
`hypot(0.207 + 0.0758, 0.194 + 0.0226) ≈ 0.356 m`；圆形包络适用于
当前独立旋转的底盘和云台。全局和局部代价地图使用一致半径。

MPC 改为投影到最近路径线段，并按弧长插值参考点，避免稀疏路径直接跳到下一点。
采样最低速度使用参数，不再硬编码 0.5 m/s；2027 配置使用 0.25 m/s 的采样前移量。
控制器对实际发出的平移速度检查整个机器人圆形包络，覆盖地图障碍、未知区域、
地图边界、测量速度、执行延迟和刹车距离，并检查即时跟踪指令的运动。
如果原指令不安全，尝试沿附近路径慢速行驶；仍不安全则交给 Nav2 重规划/恢复。
这依赖代价地图与定位正确，未覆盖全场或实车。

此段最初采用 `gimbal_yaw_fake`；后续多点测试发现云台与底盘转动会使
坐标变换偏离。现改为下述 `base_footprint` 方案。

绕墙策略 `config/strategy_rmuc_2027_wall_test.yaml` 使用
`(5,5) → (3,2) → (5,5)`，需要绕过出生区 L 形墙。重启仿真时指定：

```bash
ros2 launch sentry_decision mpc_simulation.launch.py \
  strategy_file:=/home/c/ros_ws/src/sentry_decision/config/strategy_rmuc_2027_wall_test.yaml
```

另一个终端（相同 ROS 域，先 source 并设置 `ROS_LOCALHOST_ONLY=1`）：

```bash
python3 /home/c/ros_ws/src/sentry_decision/tools/simulation_scenario.py \
  --opening-only --output /home/c/ros_ws/log/wall_final_result.json \
  --ros-args -r __ns:=/red_standard_robot1 \
  -r /tf:=/red_standard_robot1/tf \
  -r /tf_static:=/red_standard_robot1/tf_static
```

不要同时运行手动比赛数据发布器。测试结束自动发送比赛结束。
默认入口继续使用原出生区开局测试点位。

本轮验证：编译通过，MPC 4 项 C++ 回归和决策 32 项测试通过；默认比赛流程约
26 秒完成，结果 `log/wall_default_result.json`。最终绕墙三段约 60 秒完成，
结果 `log/wall_final_result.json`，曾触发一次减速贴路径保护。0.5 秒采样的真值轨迹
到静态地图障碍的最小中心距离约 0.45 m（该离散统计不是连续碰撞证明）。
绕墙期间出现短暂 TF 过期，门控停车后恢复；定位偶发延迟仍需后续关注。


## 多点卡墙根因修复（2026-11-25）

此前只在出生区或相同朝向附近测试，未覆盖底盘转向后的完整运动链路。
本轮复现：第六个目标 `(7,10)` 前，底盘卡在约 `(6.52,6.67)`，
持续有速度输入，云台与底盘朝向明显不同。

修复链路统一为 `base_footprint`：

- MPC、Nav2 代价地图、行为节点和 odometry 使用底盘坐标。
- `fake_vel_transform.input_in_robot_frame=true` 时直通线速度，不依赖路径同步。
- 仿真 `chassis_controller.cmd_vel_in_chassis_frame=true` 时不再按云台编码器旋转。
  由 MPC 集成入口显式传入该选项；其他入口保留原缺省行为。
- 里程计差分使用传感器时间戳并将 twist 转到 child frame，避免仿真速度与墙钟混用。
- MPC 复用上周期输入前按底盘朝向变化旋转，保持热启动坐标一致。

手动导航入口（RViz 的 Nav2 Goal，无需比赛输入）：

```bash
cd /home/c/ros_ws
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 IGN_IP=127.0.0.1
ros2 launch sentry_decision mpc_simulation.launch.py navigation_mode:=manual
```

自动决策入口仍使用默认 `navigation_mode:=decision`。在自动模式手动发 goal
会被决策仲裁影响，因此切到手动模式后再测试 RViz。

可重复多点验收工具（使用 RViz 相同的 NavigateToPose 接口）：

```bash
python3 /home/c/ros_ws/src/sentry_decision/tools/multipoint_scenario.py \
  --output /home/c/ros_ws/log/multipoint_result.json \
  --ros-args -r __ns:=/red_standard_robot1 \
  -r /tf:=/red_standard_robot1/tf \
  -r /tf_static:=/red_standard_robot1/tf_static
```

默认 14 个目标，含出生区三点、L 形墙绕行、北侧与回程，分别记录 action 状态、
map 到达误差、Gazebo 真值误差、三层速度、底盘和云台 TF。成功要求 action
SUCCEEDED、map 误差 ≤0.20 m、真值误差 ≤0.30 m。失败立即保存诊断并停止后续点。
测试目标必须位于含膨胀层的可通行区域；例如 `(5,11)` 处代价值 253，不能作为
当前底盘的有效目标。

双向测试另发现地图漏掉低平台的台阶边缘：反向 `(7,10) → (7,5)`
曾卡在约 `(6.7,8.1)`，原图表示可通行，而实际碰撞网格有约 15 cm 平台。
`rmu_gazebo_simulator/tools/refine_rmuc2027_traversability.py` 按实际碰撞网格
确定性栅格化表面高度，将超过 4.5 cm 的高度突变及一格邻域补为障碍。
它保留原地图已有墙体。原图备份在 `log/multipoint_map_backup/`，不修改物理场地。
上游资源导入脚本现已自动执行同样的台阶边界修正。


## 仿真定位来源

本轮长距离闭环发现 small_gicp 的 map→odom 会发生约 0.27 m 漂移，曾导致
Nav2 报告成功但 Gazebo 真值距目标 0.35 m。为让导航/决策仿真结果可重复，
本入口默认 `localization_source:=ground_truth`。它按 LIO 时间戳插值 Gazebo
底盘真值，再计算 map→odom；Point-LIO、激光和地形感知仍运行，small_gicp
不再同时发布该 TF。启动日志明确提示此模式只用于仿真，不能用于实车。

需要测试原定位算法时显式使用 `localization_source:=lio`。该模式仍有上述
长距离漂移问题，不能把真值模式的导航验收当作 small_gicp 定位验收。


## 最新多点验收

真实 Gazebo + MPC 在真值定位模式完成 33/33 次目标导航：正向 14、反向 11、
底盘旋转约 70° 后 5、最终默认 ROS 域带 Gazebo/RViz 界面 3 次。
最大 Gazebo 实际到达误差 0.152 m，最大 map 误差 0.169 m。
反向台阶路线 `(7,10) → (7,5)` 和出生区绕墙均完成。
默认与绕墙版完整决策流程均通过，含开局、补给、回防、超时和比赛结束停车。
34 项 Python 单元/ROS/启动接线测试与 4 项 MPC C++ 测试通过。

逐点表和原始日志索引：`/home/c/ros_ws/log/MPC_NAVIGATION_VERIFICATION.md`。
轨迹：`/home/c/ros_ws/log/multipoint_verified_route.png`。
后台测试结果为 `log/multipoint_gt_{forward,reverse,rotated}_result.json`；
最终界面实例为 `log/multipoint_gui_result.json`；
决策流程为 `log/multipoint_decision_{final,wall}_result.json`。
已测路线覆盖 x≈2–7 m、y≈2–12 m，不等同于全场所有点或实车通过。


## 地图恢复

按用户要求，已恢复 `log/multipoint_map_backup/rmuc_2027_before_steps.pgm`
对应的原地图，并撤销导入脚本中自动追加台阶障碍的步骤。速度坐标等控制修复保留。
上述 33 点验收使用的是恢复前的台阶障碍地图，其结果不代表恢复后地图已通过同样验收。
台阶修正版保存在 `log/multipoint_map_backup/rmuc_2027_with_steps.pgm`。


## B 方案：原地图上的独立过洞层

已撤销之前直接清理 PGM、全局减小膨胀半径和起伏路区域覆盖的尝试。
原始 `rmuc_2027.pgm` SHA256 为
`48da965625b840853e319e16c7a373b8676c8816512697d24932ce704c5fcb2c`，
与 `log/multipoint_map_backup/rmuc_2027_before_steps.pgm` 完全一致。
RViz 的 Map 显示保留原图；Costmap 显示包含独立通道层，因此两者在洞口会不同。

仅北侧洞口采用 TunnelLayer：地图坐标 x=12.65–13.60、y=13.15–13.80。
顺序为静态地图 → 通道层 → 实时地形障碍 → 膨胀层。
覆盖限定在该仿真通道的静态投影，不会清除后续传感器障碍。
全局膨胀半径恢复为 0.70 m、衰减系数为 4。
MPC 使用含 padding 约 0.60×0.47 m 的矩形轮廓，预测检查平移和旋转。
入口先转正、再沿 y=13.5 居中，平移上限 0.20 m/s；受阻交给 Nav2 停车重规划。
该层是当前 Gazebo 场地的人工通道标注，不是三维净高检测，不可直接移植到实车。
起伏路本轮没有放行，物理台阶问题仍需单独处理。

关闭现有仿真后启动专用入口（MPC、手动导航、出生在洞口左侧）：

```bash
cd /home/c/ros_ws
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 IGN_IP=127.0.0.1
ros2 launch sentry_decision tunnel_simulation.launch.py
```

该入口默认不运行比赛决策，可在 RViz 使用 Nav2 Goal。
洞口两侧测试目标为 `(13.98,13.5)` 和 `(11.85,13.5)`。
右侧更远的 `(14.1,13.5)` 触及相邻平台入口，尚未通过，不能据此宣称全路段通行。
通常从出生区运行比赛决策仍使用 `mpc_simulation.launch.py`；
`pb2025_nav_bringup rmuc_2027_simulation.launch.py` 是原 PID 入口，不包含 MPC 对齐控制。

复现带偏角出生测试时添加：
`spawn_config:=/home/c/ros_ws/src/sentry_decision/config/tunnel_spawn_offset_test.yaml`。
反向出生配置为 `tunnel_spawn_reverse_test.yaml`。
验收明细和原始轨迹见 `/home/c/ros_ws/log/TUNNEL_B_VERIFICATION.md`。
所有本轮导航测试使用 Gazebo 真值定位，未验证 LIO 定位误差下的过洞能力。

最终配置在原图上通过 6/6 段：左侧偏角 .20 rad 出生连续往返两次、
右侧中心线偏角 .15 rad 出生往返一次，最大 Gazebo 真值误差 .123 m。
右侧早期贴墙 y=13.56 出生未通过，最终验收使用 y=13.50；任意贴墙姿态恢复未验证。
35 项 Python 和 6 项 C++ 检查通过；实时障碍注入后仍为致命代价254。
轨迹图：`/home/c/ros_ws/log/tunnel_b_verified_route.png`。
