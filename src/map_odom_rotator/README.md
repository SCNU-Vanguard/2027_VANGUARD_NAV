# map_odom_rotator

用键盘循环检测按键，微调 `map -> odom` 这个 TF 的**偏航角（yaw）**，用于手动对齐地图 / 调试导航。

| 按键 | 效果 |
|------|------|
| `q` | 逆时针转 1°（yaw 增大） |
| `e` | 顺时针转 1°（yaw 减小） |
| `r` | 复位到启动时的初始偏角（默认 180°） |
| `Ctrl-C` | 退出 |

「度 → 弧度」的换算由节点内部完成（`math.radians`），使用者只跟「度」打交道，
每次按键叠加 `step_deg`（默认 1.0°= 0.0174533 rad）。

---

## 1. 编译

```bash
cd ~/ros_ws
colcon build --packages-select map_odom_rotator --symlink-install
source install/setup.bash
```

## 2. 运行

### 方式 A：直接 `ros2 run`（推荐，键盘直接可用）

```bash
ros2 run map_odom_rotator map_odom_rotator
```

启动后终端会打印按键说明，直接按 `q` / `e` 即可，每按一次日志打一行累计偏角。

仿真环境记得加仿真时钟（否则时间戳对不上导航栈）：

```bash
ros2 run map_odom_rotator map_odom_rotator --ros-args -p use_sim_time:=true
```

### 方式 B：`ros2 launch`

```bash
ros2 launch map_odom_rotator map_odom_rotator.launch.py use_sim_time:=true
ros2 launch map_odom_rotator map_odom_rotator.launch.py step_deg:=0.5 publish_rate:=100.0
```

> `ros2 launch` 默认不把终端 stdin 转给节点，键盘可能收不到。此时改用方式 C。

### 方式 C：用话题触发（launch / 远程 / 脚本里都适用）

节点同时订阅 `~/key`（`std_msgs/String`），`data` 里的每个字符都会当成一次按键：

```bash
ros2 topic pub --once /map_odom_rotator/key std_msgs/String "{data: q}"
ros2 topic pub --once /map_odom_rotator/key std_msgs/String "{data: qqq}"   # 连按 3 次
ros2 topic pub --once /map_odom_rotator/key std_msgs/String "{data: e}"
```

## 3. 参数

| 参数 | 默认 | 说明 |
|------|------|------|
| `map_frame` | `map` | 父坐标系 |
| `odom_frame` | `odom` | 子坐标系 |
| `step_deg` | `1.0` | 每次按键转多少**度** |
| `publish_rate` | `50.0` | 重发 `map->odom` 的频率（Hz） |
| `initial_offset_deg` | `180.0` | 启动时的初始偏角（度）；`r` 键复位到此值 |
| `follow_external` | `true` | 是否跟随外部发布的 `map->odom` 作为基准 |
| `startup_timeout` | `3.0` | 启动时等待外部基准的秒数 |
| `use_sim_time` | `false` | 仿真时必须与导航栈一致 |

监控用话题：`/map_odom_rotator/offset_deg`（`std_msgs/Float64`，当前累计偏角，单位度）。
按键时立即发布一次，另有 1 Hz 定时重发，方便 `ros2 topic echo` 或 rviz 曲线监控：

```bash
ros2 topic echo /map_odom_rotator/offset_deg
```

## 4. 验证

```bash
# 另开一个终端，边按键边看
ros2 run tf2_ros tf2_echo map odom
```

输出里的 `RPY (degree)` 第三项就是 yaw，按 3 次 `q` 应该正好 +3.000°。

## 5. 实现要点

1. **只叠偏角，不自我累积。**
   节点从 `/tf` 里抓「别人发的」`map->odom` 作为**基准**（用消息时间戳过滤掉自己发的回环消息），
   每次广播时计算 `T_new = Rz(offset) · T_base`。
   偏角永远叠在外部基准上，而不是叠在自己上一次的输出上，所以连按 100 次也不会漂，
   外部定位（small_gicp / slam_toolbox）跳变时也能自动跟上，只是保持那个固定偏角。
2. **平移保持不变，只转旋转分量。**
   即 `translation` 原样透传，`rotation` 左乘一个绕 z 轴的旋转四元数。
   对平面 `map->odom`（roll=pitch=0）来说，等价于 `yaw_new = yaw_base + offset`。
3. **高频重发。**
   默认 50 Hz，远高于定位模块的更新率，保证 nav2 / costmap 随时能查到变换。
4. **启动时如果没有任何人发 `map->odom`**，节点以单位变换为基准自己开始发布（打 WARN）。

## 6. ⚠️ 一个坐标系只能有一个父节点

`map->odom` 这条边**只能有一个发布者**。本工作空间里
`pb2025_sentry_nav/pb2025_nav_bringup/launch/localization_launch.py`
会用 `static_transform_publisher` 发一个**静态**单位 `map->odom`
（`static_transform_publisher_map2odom`，条件 `UnlessCondition(use_relocalization)`）。

tf2 把静态变换单独存在静态缓存里，它会**盖掉**本节点发的动态 TF，表现为「按了键但转不动」。
节点订阅了 `/tf_static` 做检测，一旦发现冲突会持续打印 ERROR 提示。

**解决：先停掉那个静态发布者，再启动本节点。**

```bash
# 临时：只杀掉发 map->odom 的那个静态发布进程
pkill -f "static_transform_publisher.*--child-frame-id odom"
```

永久方案二选一：

- 编辑 `localization_launch.py`，注释掉 `ld.add_action(start_static_map_to_odom_node)`；
- 或给它加一个 launch 参数控制（例如 `publish_static_map_odom:=false`）。

如果定位模块本身就在发 `map->odom`（`use_relocalization:=True` 走 small_gicp，或 SLAM 模式），
那它是**动态** TF，不与本节点冲突——本节点会自动跟随它的基准，叠加你的偏角。

## 7. 常见问题

| 现象 | 原因 / 处理 |
|------|------------|
| 按 `q`/`e` 没反应，日志里 `键盘输入：不可用（stdin 不是 TTY）` | 用了 `ros2 launch` 或重定向了 stdin。改用 `ros2 run`，或用 `~/key` 话题触发。 |
| 按键有日志但 `tf2_echo` 角度不变 | 有静态 `map->odom` 发布者，见第 6 节。 |
| 角度在跳、一会儿对一会儿不对 | 同域里有多个节点在发 `map->odom`（比如上一次没退干净）。`pkill -f "[m]ap_odom_rotator/map_odom_rotator"` 后重开。 |
| 日志 `暂缓广播 map->odom（/clock 尚未发布）` | `use_sim_time:=true` 但 `/clock` 还没来，等仿真起来就自动开始发。 |
| nav2 报 TF 超时 | 检查 `use_sim_time` 是否与导航栈一致。 |

## 8. 测试

```bash
colcon test --packages-select map_odom_rotator && colcon test-result --verbose
# 或直接跑离线数学测试
cd src/map_odom_rotator && python3 -m pytest test/ -q
```
