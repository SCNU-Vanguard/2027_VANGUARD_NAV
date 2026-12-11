# waypoint_mission_sender

把**硬编码在代码里**的一串导航目标点，一次性发给 nav2 的 `waypoint_follower`
（`nav2_msgs/action/FollowWaypoints` 动作），由 waypoint_follower 依次导航到每个点。

```
waypoint_mission_sender  --FollowWaypoints-->  waypoint_follower  --NavigateToPose-->  bt_navigator
```

一次 `send_goal` 带走整条任务，不需要自己写“到达一个再发下一个”的循环；
waypoint_follower 到达每个点后会执行 `waypoint_task_executor_plugin`
（本工程配置为 `WaitAtWaypoint`，停 200 ms），然后自动去下一个点。

## 目录结构

```
waypoint_mission_sender/
├── CMakeLists.txt
├── package.xml
├── launch/
│   └── waypoint_mission.launch.py   # 带 namespace / use_sim_time / frame_id 参数
├── src/
│   └── waypoint_mission_sender.cpp  # ← 目标点硬编码在这个文件开头
└── README.md
```

## 改目标点

打开 `src/waypoint_mission_sender.cpp`，只改这一处（文件里第 1 节）：

```cpp
static const std::vector<WaypointSpec> kWaypoints = {
  {4.0,  4.0,   0.0, "西北开阔区"},
  {6.0,  1.0, -90.0, "西侧通道口"},
  ...
};
```

字段含义：`x`（米）、`y`（米）、`yaw_deg`（度，0 = map 的 +x 方向，逆时针为正）、
`note`（只用于日志）。坐标系默认 `map`，可在启动时用 `frame_id:=` 改。

> 当前这 6 个点是按 `rmuc_2025` 仿真地图挑的，离墙都 > 0.4 m。
> 换地图或上实车前必须按实际场地改坐标，否则点可能落在障碍物里。

## 编译

```bash
cd ~/ros_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select waypoint_mission_sender --symlink-install
source install/setup.bash
```

## 运行

先起仿真 + 导航栈（`./start_sim.sh` 已经包含 nav2，`waypoint_follower` 由
`pb2025_nav_bringup/launch/navigation_launch.py` 启动）：

```bash
# 1) 仿真：Gazebo + 导航（等数据闸门通过再起导航）
./start_sim.sh

# 2) 发任务（仿真机器人默认在 red_standard_robot1 命名空间下）
ros2 launch waypoint_mission_sender waypoint_mission.launch.py \
    namespace:=red_standard_robot1 use_sim_time:=true
```

实车（导航 launch 默认在根命名空间）：

```bash
MODE=reality ./start_sim.sh
ros2 launch waypoint_mission_sender waypoint_mission.launch.py
```

也可以直接跑节点：

```bash
ros2 run waypoint_mission_sender waypoint_mission_sender --ros-args -r __ns:=/red_standard_robot1
```

单独用节点时必须自己对齐 `use_sim_time`（`-p use_sim_time:=true`），
否则 `PoseStamped` 的时间戳和 TF 对不上，nav2 会报 TF 超时。

## 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `frame_id` | `map` | 目标点坐标系，须等于 nav2 `global_costmap.global_frame` |
| `server_timeout` | `30.0` | 等待 `follow_waypoints` 动作服务器的秒数 |
| `send_delay` | `1.0` | 启动后延迟多久再发 goal（等 nav2 激活） |
| `max_retries` | `1` | 有 missed 点时最多再发几轮（只重发没到的点） |
| `retry_delay` | `2.0` | 两轮之间的间隔 |
| `max_rejected_attempts` | `10` | goal 被拒（节点还没 active）时重发次数 |
| `rejected_retry_delay` | `1.0` | goal 被拒后重试间隔 |

## 输出与退出码

- 启动时打印目标点表格，并在 `mission_path`（`nav_msgs/Path`，transient_local）上发布整条路径，
  可在 RViz 里加 Path 显示先确认走位。
- 收到 feedback 时打印“正在前往第 N/M 个点 → #k (x, y) 备注”。
- 结果里的 `missed_waypoints` 会映射回原始点号打印出来，然后只重发这些点。
- 退出码：`0` = 所有点到达；`1` = 有没到的点、动作服务器不存在、goal 连续被拒等。

## 常见问题

| 现象 | 原因 / 处理 |
| --- | --- |
| `等不到 follow_waypoints 动作服务器` | nav2 没起，或命名空间不对。`ros2 action list \| grep follow_waypoints` 确认；仿真在 `/red_standard_robot1/follow_waypoints` |
| `goal 被拒绝` | `waypoint_follower` 还没切到 active，或参数文件里没有这个节点。`ros2 lifecycle get /<ns>/waypoint_follower` |
| 某个点一直 `missed` | 点落在障碍物/未知区域，规划失败。把坐标挪开，或用 RViz 的 Publish Point 量一下空地 |
| 所有点都没到、日志刷 TF 警告 | `use_sim_time` 和 nav2 不一致，见上面“运行”一节 |
| 任务跑完想再来一遍 | 节点是一次性的，重新 `ros2 launch`/`ros2 run` 即可 |
