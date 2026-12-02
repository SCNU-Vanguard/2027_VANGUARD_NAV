# 2027 哨兵行为树：北侧过洞、前哨巡逻与补给

本工程已同步 ros_ws 当天最终过洞依赖，完整编译和代价地图验证见 [移植说明](../../docs/ros_ws_20261201/README.md)。

本包替换旧 2026 UC 策略。当前场地文件名为 `rmuc_2027`，地图为 28×15 m，分辨率 0.05 m，原点 `(0,0)`；不再使用旧负坐标、开局三点、前哨血量切回防策略。

用户确认的任务：先到第一张截图红圈所在的外侧灰色通道，经北侧洞口到第二张截图的红方前哨附近，在白线内巡逻；发现敌人停车，瞄准后进行 Gazebo 仿真射击；低血量或低弹量沿去程返回 `(3,2)` 模拟补给。

**当前模型状态（2026-12-01 更新）：** `ros_ws` 已接入独立低矮模型 `low_profile_test`。最新 Gazebo 记录显示，北侧真实洞口正向目标 `(14.3,13.5)`、反向目标 `(11.85,13.5)` 均为 Nav2 `SUCCEEDED`，真值终点误差约 0.170 m、0.096 m。结果见 `log/visible_tunnel/low_north_full_forward.json` 和 `low_north_reverse.json`。这些是手动导航局部测试，尚不能替代本行为树完整“出生点→过洞→巡逻→补给”验收；该策略自身的到达阈值为 0.12 m，也比部分历史测试更严格。

`mpc_simulation.launch.py` 默认仍为 `robot_profile:=example`。使用已换好的低矮模型必须显式传入 `robot_profile:=low_profile_test`；该配置同时启用对应的低速及洞口 MPC 参数。旧 `example` 模型仍高于洞口，限制仅适用于旧高模型。低矮模型目前移除了 `ProjectileShooter`，能验证导航与停车逻辑，但不会生成仿真弹丸；整合低矮射击模型后才能完成同一模型上的全流程射击验收。
## 行为树与信息流

```mermaid
flowchart TD
  M[比赛状态 MatchState] --> B[新鲜度与定位检查]
  TF[map→base_footprint TF] --> B
  B --> P{反应式优先级树}
  P --> S[补给需求：反向路线→等待恢复]
  P --> E[发现敌人：停车→取消导航→瞄准→仿真射击]
  P --> O[去程未完成：前哨外侧→洞口→巡逻入口]
  P --> R[白线区域内往复巡逻]
  G[Gazebo 双方真值+静态地图遮挡+云台反馈] --> E
  O --> N[Nav2 NavigateThroughPoses]
  S --> N
  R --> N
  N --> MPC[MPC→fake_vel_transform]
  MPC --> V[速度门控→cmd_vel]
  P --> V
  E --> F[仅 Gazebo 射击桥]
```

Python `tree.py` 实现 `SUCCESS / FAILURE / RUNNING`。selector/sequence 每周期重新检查高优先级条件；动作被抢占时调用 halt；黑板保存路线与巡逻进度。策略树在 YAML 中可见，优先级为补给、敌人、去程、巡逻；配置校验禁止把停车/补给分支移到导航之后。

每次只下发一个 Nav2 点，收到 action `SUCCEEDED` 且当前新鲜 map 位置距目标不超过 0.12 m 才推进。仅进入到达半径不会跳点。取消请求的应答不视为 action 结束；旧 goal 终止前不发新 goal。失败有有限重试，耗尽后保持停车，可调用 `decision/reset_navigation`。

补给阈值为 HP≤120 或弹量<30，恢复要求 HP≥380 且弹量≥280。去程记录已完成路段，洞内被打断时先返回最近已确认入口，再逐点反向返回；巡逻区先回入口锚点。即使途中血量提前恢复，也继续返回补给点。补给完成后完整重新出发。比赛结束停车；新一局重置路线。

## 坐标与巡逻边界

全部点位统一在 `config/strategy_rmuc_2027_patrol.yaml`；仿真入口和独立决策节点共用这份配置，可通过 `strategy_file` 指定其他文件。坐标从当前 CAD 俯视图和导航地图提取，`docs/mission_map.png` 标出路线；截图红圈没有精确三维点，因此红圈点仍需在 Gazebo 近景核对。未宣称所有点均已通过动态导航验收。

| 点 | map 坐标 / m | 用途 |
|---|---|---|
| supply | 3.00, 2.00 | 用户指定的模拟补给点，不是裁判 RFID 补给区 |
| west_lower | 7.00, 5.00 | 西侧绕行引导 |
| west_upper | 7.00, 10.00 | 西侧通道引导 |
| outpost_front | 11.30, 12.30 | 第一张图红圈对应的外侧灰色通道 |
| tunnel_approach | 11.85, 13.50 | 洞口西侧接近 |
| tunnel_entry | 12.50, 13.50 | 入口中心线 |
| tunnel_exit | 13.98, 13.50 | 北侧出洞点 |
| east_clearance | 15.30, 13.50 | 出洞后的引导点 |
| patrol_anchor | 16.75, 12.20 | 红方前哨旁白线区域上臂入口 |
| patrol_a / b | 16.65 / 16.90, 12.20 | 保守的小范围往复巡逻 |

巡逻选取白线区域上臂的一小块中心位置区域，避免围绕前哨绕到台阶侧。polygon 是**底盘中心围栏**，不是整车外轮廓；向内留 0.16 m 余量。整车碰撞仍由现有 Nav2/MPC 轮廓检查。实车尺寸、白线精确边界和全车压线要求需重新标定。若要扩展巡逻范围，应同时调整 polygon 和 points，不能只把目标拖出白线。

巡逻时不仅检查点位，还检查当前位置和 Nav2 `plan` 的全部路径点；凸多边形内的线段也在围栏内。路径过期、越界、错误坐标系或无法对应当前目标时，速度门控关闭；当前位置越界也停车。此检查阻止规划绕出围栏，不能代替控制误差/刹车距离的实体围栏保证。去程和补给阶段允许离开巡逻区。洞口段减速倍率 0.16，保留既有静态地图、通道标注、实时障碍层和 MPC 碰撞检查。

## 敌人检测与射击

`simulation_enemy.py` 使用己方 `chassis_odometry_gt` 和敌方 `/blue_standard_robot1/chassis_odometry_gt`；缺失真值时输出未发现。检测范围 6 m、360°，静态占据图上射线被障碍或未知栅格挡住则不报告发现；这是仿真真值传感器，**不是相机视觉识别**，没有动态三维遮挡、弹道预测或命中保证。

发现敌人后云台使用 `robot_base/gimbal_cmd` 对准真值位置，并通过 `speed_monitor` 的真实 TF 朝向判断瞄准误差。只有目标新鲜（0.3 s）、置信度≥0.6、瞄准误差≤0.06 rad、连续停稳 0.3 s、运动反馈新鲜、Nav2 已终止且有弹量时，才每 0.25 s 发送一个仿真弹丸。目标消失立即停止射击，保留 1 s 停车观察后继续原任务。

决策输出 `decision/gazebo_shoot` (`std_msgs/Int32`)，由专用 `ros_gz_bridge` 单向桥接到 Gazebo `/<namespace>/small_shooter/shoot`。不发送串口或硬件射击命令，不依赖旧裁判适配器的弹量回调。射击需同时 `simulation_fire=true` 和 `use_sim_time=true`。独立 `decision.launch.py` 默认关闭射击。`decision/simulation_fire_request` 是 Bool 调试信号。

默认 Gazebo 只生成己方，因此不会凭空检测到敌人。双机器人演示使用下述 spawn 配置，敌人初始放在前哨旁；它不自动加入日常单车场景。比赛、HP 和弹量仍由测试工具注入，模拟补给工具仅在到达补给点后恢复数值。

## 编译与运行

```bash
cd /home/c/VANGUARD/2027_VANGUARD_NAV
source /opt/ros/humble/setup.bash
# 首次移植先按上方移植说明构建导航依赖；之后仅改决策时：
colcon build --packages-select sentry_decision_interfaces sentry_decision --symlink-install
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 IGN_IP=127.0.0.1
ros2 launch sentry_decision mpc_simulation.launch.py robot_profile:=low_profile_test
```

当前仿真默认使用 Gazebo 真值定位，Point-LIO 和地形感知仍运行；这不等于验证了 LIO 定位过洞能力。不要同时运行旧决策、手动 RViz goal 或其他底盘速度源。统一使用上面的 `sentry_decision mpc_simulation.launch.py`；手动导航加 `navigation_mode:=manual`，洞口附近出生使用 `tunnel_simulation.launch.py`。

另一个终端周期注入健康比赛数据（终止发布后输入超时停车）：

```bash
ros2 topic pub -r 10 /red_standard_robot1/decision/match_state \
  sentry_decision_interfaces/msg/MatchState \
  '{is_play: 4, own_hp: 400, bullet_allowance: 300, outpost_hp: 1500}'
```

`is_play=4` 表示运行；rmoss 裁判的 RUNNING=2 需要适配，不能原样接入。`mode`、`outpost_hp` 为兼容保留，新策略不据此切换回防。

复现敌人演示（先关闭已有仿真）：

```bash
ros2 launch sentry_decision mpc_simulation.launch.py \
  spawn_config:=/home/c/VANGUARD/2027_VANGUARD_NAV/src/sentry_decision/config/patrol_enemy_demo_spawn.yaml
```

配套场景工具持续发比赛数据，可用 `--hp 100` 或 `--ammo 10` 测试返回；`--auto-recover` 在 RESUPPLY 阶段恢复数值。工具不改变机器人或场地碰撞。低矮模型已完成北侧洞口局部往返测试，完整决策路线仍需联调。

```bash
python3 /home/c/VANGUARD/2027_VANGUARD_NAV/src/sentry_decision/tools/patrol_scenario.py --auto-recover
ros2 topic echo /red_standard_robot1/decision/status
ros2 topic info /red_standard_robot1/cmd_vel --verbose
```

状态包含 BT trace、去程/返程/巡逻索引、返程点列、导航错误和射击允许状态。默认最终速度应仅由 `sentry_velocity_gate` 发布。没有定位、比赛输入、目标观测或速度反馈时，按相应超时停止运动/射击。

## 验证

2026-12-01：移植后相关包编译通过，49 项 Python/ROS/资源完整性测试通过（含 ROS TF/action/停车射击接线和真值传感器遮挡/瞄准反馈）。已运行的 Nav2 双向规划 19/19 段成功，巡逻三段路径均在围栏内，原始结果见 `docs/route_planning_result.json`。规划检查未下发移动命令，不构成实际过洞验收。

纯策略、BT 抢占、洞内补给反向路线、补给恢复、巡逻边界、目标丢失、停稳/瞄准约束、异步取消竞争、速度超时，以及真实 ROS TF/action/topic 接线均有测试。测试文件不再包含旧进攻/回防期望。

```bash
source /home/c/VANGUARD/2027_VANGUARD_NAV/install/setup.bash
ROS_LOG_DIR=/tmp/sentry_bt_test_logs ROS_DOMAIN_ID=176 ROS_LOCALHOST_ONLY=1 \
SENTRY_ROS_TEST=1 python3 -m pytest /home/c/VANGUARD/2027_VANGUARD_NAV/src/sentry_decision/test -q
```

有效的过洞记录及复现实验见 [移植验证](../../docs/ros_ws_20261201/README.md)。旧版缺洞顶模型的“6/6 过洞”不能作为真实洞口通行证据。

手动验证工具：`tools/verify_visible_navigation.py` 验证实际过洞，`tools/multipoint_scenario.py` 验证多点导航并保存轨迹/代价地图。南侧、偏移和反向出生分别可通过 `spawn_config` 指定 `config/tunnel_spawn_south_test.yaml`、`tunnel_spawn_offset_test.yaml`、`tunnel_spawn_reverse_test.yaml`。静态地图一致性由测试检查，动态障碍保留统一使用仓库 `tools/validation/check_obstacle_retention.py`。
