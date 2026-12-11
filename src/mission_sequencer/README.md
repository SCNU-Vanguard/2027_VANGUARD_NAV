# mission_sequencer

一次性任务脚本（Python / ROS 2 Humble）：**跑到点 1 → 给云台发伸缩标志 1 → 等 3 s →
原地顺时针转 90° → 跑到点 2 → 给云台发伸缩标志 0 → 退出**。

每个环节都是阻塞式的：前一步没成功就立刻停，不会带着错误状态往下跑。

---

## 1. 时序

```
┌─ 1. follow_waypoints  ──► 目标点 1（nav2 waypoint_follower）      等到达
│
├─ 2. /gimbal_telec_state 连发 5 帧 1（默认 20 Hz，共 250 ms）
│
├─ 3. 等 3 s（wait_before_rotate）
│
├─ 4. /rotate_to_angle  ──► 顺时针 90°，等动作结束
│
├─ 5. follow_waypoints  ──► 目标点 2                                等到达
│
└─ 6. /gimbal_telec_state 连发 5 帧 0 ──► 退出（0 = 成功，1 = 有环节失败）
```

用到的接口（都是现成的，本包只做调用）：

| 用途 | 名字 | 类型 |
|---|---|---|
| 跑点 | `follow_waypoints`（nav2 的 `waypoint_follower`） | `nav2_msgs/action/FollowWaypoints` |
| 转向 | `rotate_to_angle` | `pb_rotate_to_angle/action/RotateToAngle` |
| 云台伸缩标志 | `/gimbal_telec_state` | `std_msgs/msg/UInt8`（0 伸头 / 1 缩头） |

---

## 2. 编译

```bash
cd ~/ros_ws
source /opt/ros/humble/setup.bash
export PATH=/usr/bin:$PATH        # 让安装出来的脚本 shebang 指到系统的 python3.10
colcon build --packages-select mission_sequencer \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

> 不加 `PATH=/usr/bin` 时，`mission_sequencer` 的 shebang 可能指向托管的 3.13，
> 起来会 `ModuleNotFoundError: rclpy`。装完可以自查：
> `head -1 install/mission_sequencer/lib/mission_sequencer/mission_sequencer`

---

## 3. 跑起来

### 3.1 仿真（机器人在 `red_standard_robot1` 命名空间下）

先起仿真 + 导航（另开终端，见仓库根的 `start_sim.sh`），再跑本脚本：

```bash
ros2 run mission_sequencer mission_sequencer --ros-args \
  -r __ns:=/red_standard_robot1 -p use_sim_time:=true
```

或者用 launch（参数都摊开了）：

```bash
ros2 launch mission_sequencer mission_sequence.launch.py \
  namespace:=red_standard_robot1 use_sim_time:=true
```

### 3.2 实车（launch 默认在根命名空间）

```bash
ros2 launch mission_sequencer mission_sequence.launch.py
# 或
ros2 run mission_sequencer mission_sequencer
```

### 3.3 改目标点 / 角度

目标点写在**参数**里，不用改代码：

```bash
ros2 run mission_sequencer mission_sequencer --ros-args \
  -p waypoint1_x:=2.0 -p waypoint1_y:=0.5 -p waypoint1_yaw_deg:=90.0 \
  -p waypoint2_x:=-1.0 -p waypoint2_y:=-2.0 -p waypoint2_yaw_deg:=0.0 \
  -p rotate_delta_deg:=45.0
```

默认值（按 `rmuc_2025` 仿真地图挑的，都落在离墙 >0.4 m 的空地上，**上实车前务必改**）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `waypoint1_x/y/yaw_deg` | `-1.85, 2.07, 0.0` | 目标点 1（map 坐标系） |
| `waypoint2_x/y/yaw_deg` | `1.85, -1.90, 90.0` | 目标点 2 |
| `rotate_delta_deg` | `90.0` | 顺时针（向右）转多少度 |
| `rotate_absolute_rad` | `''` | 填数值就直接当绝对角用，忽略 `rotate_delta_deg` |
| `wait_before_rotate` | `3.0` | 发完 telec=1 后等多久再转向 [s] |
| `telec_burst_count` / `telec_rate` | `5` / `20.0` | 到点时连发几帧、多少 Hz |
| `telec_value_arrive` / `telec_value_finish` | `1` / `0` | 到点 1 发什么、到点 2 发什么 |
| `frame_id` | `map` | 目标点坐标系 |
| `goal_timeout` | `300.0` | 单段导航最长等多久 [s] |
| `server_timeout` | `30.0` | 等动作服务器出现的最长时间 [s] |
| `rotate_timeout` | `60.0` | 转向动作最长等多久 [s] |
| `map_frame` / `base_frame` | `map` / `base_footprint` | 算"当前角"用的 TF |
| `arrive_fallback` | `true` | 是否启用 TF 到达兜底（见第 9 节） |
| `arrive_radius` | `0`（=自动） | 到达半径 [m]。**0 = 自动跟随 nav2 的 `xy_goal_tolerance`**；填正数强制指定 |
| `arrive_radius_auto` | `true` | 自动读 `controller_server` 的 `general_goal_checker.xy_goal_tolerance` |
| `arrive_radius_fallback` | `0.15` | 读不到 nav2 参数时用的值 |
| `controller_node` | `controller_server` | 读参数的节点（自动拼命名空间） |
| `arrive_hold` | `1.0` | 需在到达半径内停稳多久 [s] |
| `feedback_watchdog` | `8.0` | goal 接受后多久没反馈就进入"待定"（不直接判死）[s] |
| `feedback_watchdog_grace` | `30.0` | TF 在目标附近时，看门狗最多放宽到多久 [s] |
| `telec_hold_during_rotate` | `false` | 见下面第 6 节 |

---

## 4. 关于"顺时针 90°"是怎么算出来的

`RotateToAngle` 要的是**绝对角**，而且**顺时针为正**（跟 ROS 的 yaw 反号）。
所以本脚本默认不是"填个 90 就完事"，而是：

1. 用 `map -> base_footprint` 的 TF 取当前 yaw；
2. 换到动作端约定：`current = -yaw`；
3. 目标 = `wrap(current + radians(rotate_delta_deg))`。

举例：机器人朝 map 的 +x（yaw=0）→ 目标是 `+1.5708 rad`；当前 yaw=0.3 →
目标 `1.2708 rad`。日志里会打印 `转向目标：1.2708 rad（当前 -0.3000 rad + +90.0°）`，
方便核对。

要自己给绝对角（比如固定回 0°，或跟视觉约定的角度对齐）：

```bash
ros2 run mission_sequencer mission_sequencer --ros-args -p rotate_absolute_rad:=0.2617994
```

这时不再需要 TF。仿真里如果没有 `base_footprint`（常是 `gimbal_yaw_fake`），
就用 `-p base_frame:=gimbal_yaw_fake`，或者干脆用绝对角模式。

---

## 5. 离线干跑（不启 nav2 也能验证）

包里带了一个替身节点 `fake_mission_stack`：它起 `follow_waypoints` / `rotate_to_angle`
两个**假动作服务器**、发一条静态 TF，并订阅 `/gimbal_telec_state` 记录每一帧。
用来在没有仿真/实车的时候验证"名字、顺序、收尾"对不对。

```bash
# 终端 1
ros2 run mission_sequencer fake_mission_stack --ros-args \
  -p base_yaw_rad:=0.3 -p lifetime:=40.0

# 终端 2
ros2 run mission_sequencer mission_sequencer --ros-args \
  -p wait_before_rotate:=0.5 -p server_timeout:=10.0
```

终端 1 退出时会打印报告，形如：

```
目标点（按顺序）：[(-1.85, 2.07, 0.0), (1.85, -1.9, 90.0)]
转向目标（rad）：[1.2708]
telec 共 10 帧：[1, 1, 1, 1, 1, 0, 0, 0, 0, 0]
```

已验证（2026-12）：

- 完整序列跑通，退出码 0；5×1 在转向之前、5×0 在到达点 2 之后，顺序和帧数都对；
- 相对转角：当前 yaw=0.3 rad → 目标 1.2708 rad；
- 无动作服务器：`server_timeout` 到点后报错退出，退出码 1，并打印排查清单。

---

## 6. 关于 telec=1 要不要"持续发"

本脚本按你的要求做：**到点 1 后只发 5 帧 1，然后等 3 s 再转向**。

要注意下游怎么理解这个标志：

- 走 `ROS2_LIBXR` 的 `RMSerialDriver` 时，`/gimbal_telec_state` **收到即转发**，
  不周期重发；所以 5 帧 1 足够（多发几帧只是防丢，不承担心跳作用）。
- 但 `sp_vision` 的 `sentry_debug_mpc_ros` 把 `/gimbal_telec_state` 当**带 500 ms
  超时的心跳**：只有它是 1 时才把累加的云台角度下发给下位机，超时就按 0 处理。
  如果链路上有这一段，5 帧只覆盖 250 ms，等完 3 s 再转向时标志早就过期了。

碰到后一种情况就打开：

```bash
ros2 run mission_sequencer mission_sequencer --ros-args -p telec_hold_during_rotate:=true
```

它会在转向期间按 `telec_rate` 持续补发 1，转完立刻停（没替你延长 hold，需要的话把
`wait_before_rotate` 调大，或参考 `pb_rotate_to_angle_client` 的 `hold_before_zero`）。

---

## 7. 常见问题

| 现象 | 原因 / 处理 |
|---|---|
| `等不到 follow_waypoints 动作服务器` | nav2 没起 / 命名空间不对（仿真要 `-r __ns:=/red_standard_robot1`）/ `waypoint_follower` 没 active |
| `等不到 rotate_to_angle 动作服务器` | nav2 启动时带了 `use_rotate_to_angle:=False`；或单独跑时没起 `rotate_to_angle_server` |
| 点到了但车"绕不过去"，`missed_waypoints` 非空 | 目标点在障碍物里 / 代价地图没更新，改坐标 |
| `拿不到 map -> base_footprint 的 TF` | 仿真帧名多半是 `gimbal_yaw_fake`，用 `-p base_frame:=...`；或用 `rotate_absolute_rad` |
| 转了 90° 但方向反了 | 说明下位机的 yaw_dot 符号与动作端假设不一致（动作端已经取过一次反），用 `-p rotate_delta_deg:=-90.0` 反向验证 |
| 云台标志最后停在 1 | 脚本在转向失败时会提前退出（不发 0）。收尾保险：`ros2 topic pub --once /gimbal_telec_state std_msgs/msg/UInt8 "{data: 0}"` |

---

## 8. 文件

见文末第 10 节。

---

## 9. 「到达目标点后卡住」是怎么修的

症状：跑完第二段导航后，日志每秒刷一行

```
[INFO] 导航中：正在前往第 1 个点
[INFO] 导航中：正在前往第 1 个点
```

而且永远不往下走（第 6 步的 `telec=0` 不发，节点也不退）。

原因有两层：

1. **`waypoint_follower` 的 result 迟迟不来。** 它的 `execute` 要等底层
   `NavigateToPose` 真的返回才 `succeed()`；如果 BT 收尾卡住（代价地图还在更新、
   controller 没退出），车其实已经停在目标点，但动作层永远不返回结果。
2. **旧实现的到达判据只有 result。** `_goto` 在等 result 期间只有 feedback 回调，
   而没有 result 就一直等到 `goal_timeout`（默认 300 s）——于是只剩反馈日志在刷。

修复（三层，按命中顺序）：

| 机制 | 作用 |
|---|---|
| **TF 到达兜底**（主修复） | 等 result 的同时，每 100 ms 读一次 `map -> base_footprint`；位置进入 `arrive_radius`（0 = 自动取 nav2 的 `xy_goal_tolerance`）并保持 `arrive_hold`（1 s）就判到达，cancel 该 goal 并继续下一步。车真到了就绝不会卡住。 |
| **反馈看门狗** | goal 被接受后 `feedback_watchdog` 秒内一帧反馈都没有 → 说明这个 goal 被"没人执行"的同名服务器抢答了（客户端只认第一个响应），立刻 cancel 并报错，而不是傻等 300 s。 |
| **反馈日志带上下文** | 日志改成 `[目标点2 #2] 导航中：...（反馈）`，不会再出现"第 2 段导航却显示前往第 1 个点"的错觉——单点任务里 `current_waypoint` 恒为 0 是正常的。 |

**到达半径不写死**，自动跟随 nav2：本工程两份参数差得很远——
仿真 `xy_goal_tolerance = 0.15`，实车 `0.02`。写死任何一个都不对（0.2 比仿真门槛还宽，
等于车离目标 19 cm 就宣布"到了"；0.02 在仿真里又太严）。所以启动时会向
`controller_server` 的 `get_parameters` 服务要
`general_goal_checker.xy_goal_tolerance`，兜底判据与 nav2 的"到点"门槛保持一致：

```
[INFO] 到达兜底半径 = 0.150 m（自动读取 /controller_server 的 general_goal_checker.xy_goal_tolerance）
```

读不到（nav2 没起 / 换了 goal checker 插件）才回退到 `arrive_radius_fallback`（0.15）
并打 WARN。想手动指定：`-p arrive_radius:=0.05`；关掉兜底只信 result：
`-p arrive_fallback:=false`。

回归脚本（同时跑正常与卡住两种模式）：

```bash
bash src/mission_sequencer/scripts/verify.sh
```

`fake_mission_stack` 加了个 `stick_after_arrive:=true` 开关，专门模拟
"车到位但 result 永不返回"，用来验证兜底确实生效：

```
[INFO] 目标点2: 位置已进入 0.15 m（距目标 0.00 m），稳定 1.0 s 后判到达
[INFO] 目标点2: TF 确认到达（距目标 0.00 m）
[WARN] 目标点2: 动作还没返回结果，但 TF 显示已在目标点 0.15 m 内并停稳 1.0 s，按到达处理并继续
```

---

## 10. 文件

| 文件 | 内容 |
|---|---|
| `mission_sequencer/mission_sequencer.py` | 主节点：六步时序 + 参数 + 到达兜底 |
| `mission_sequencer/actions.py` | "发 goal 就阻塞等结果"的封装（重发 / 超时 / 看门狗 / probe） |
| `mission_sequencer/fake_mission_stack.py` | 离线干跑用的假服务器（含"卡住"模式开关） |
| `mission_sequencer/ghost_action_server.py` | 复现"重复动作服务器抢答"的回归工具 |
| `launch/mission_sequence.launch.py` | 把参数摊成 launch 参数 |
| `scripts/verify.sh` | 正常 + 卡住两种模式的回归脚本 |
