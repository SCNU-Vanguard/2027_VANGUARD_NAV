# map_pose_printer

实时打印 `map -> base_footprint` 的相对位姿，用来确认定位是否收敛、起点是否落在地图上的正确位置。

输出格式（每帧一行，终端里原地刷新）：

```
map->base_footprint  pos=(1.234, -0.567, 0.000) m  yaw=-92.3 deg
```

## 编译

```bash
cd ~/ros_ws
colcon build --symlink-install --packages-select map_pose_printer
source install/setup.bash
```

`--symlink-install` 下改 Python 代码不用重编译，直接重跑即可。

## 运行

```bash
ros2 run map_pose_printer print_map_pose
ros2 run map_pose_printer print_map_pose --ros-args -p rate:=20.0
ros2 run map_pose_printer print_map_pose --ros-args -p base_frame:=base_link
ros2 run map_pose_printer print_map_pose --lines        # 强制每帧换行
```

或用 launch（仿真时记得 `use_sim_time:=true`）：

```bash
ros2 launch map_pose_printer print_map_pose.launch.py rate:=20.0 use_sim_time:=true
```

把位姿落到文件里：

```bash
ros2 run map_pose_printer print_map_pose --lines | tee pose.log
```

## 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `map_frame` | `map` | 父坐标系 |
| `base_frame` | `base_footprint` | 子坐标系 |
| `rate` | `10.0` | 输出频率 Hz，必须 > 0 |
| `timeout` | `0.05` | 单次 TF 查询超时秒数 |
| `newline` | `false` | 每帧换行；stdout 非终端时自动为 true |

短选项 `-m/-b/-r/--timeout/--lines` 仍然可用，它们只用于填默认值；
`--ros-args -p` 和 launch 传参优先级更高，会覆盖短选项。

## 没输出怎么办

节点在 3 秒内查不到 TF 会打一条 warn，分两种情况：

- `TF 链不连通`（`ConnectivityException`）——定位/建图没起来，`map` 帧是孤立的。检查 small_gicp / point_lio 是否已初始化、`ros2 run tf2_ros tf2_echo map odom` 是否有输出。
- `帧不存在`（`LookupException`）——`map_frame` / `base_frame` 写错了。`ros2 run tf2_ros tf2_monitor` 或 `ros2 topic echo /tf_static --once` 确认帧名。
