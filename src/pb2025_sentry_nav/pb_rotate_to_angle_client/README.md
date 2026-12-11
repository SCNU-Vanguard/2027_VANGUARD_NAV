# pb_rotate_to_angle_client

配合 `pb_rotate_to_angle` 使用：**输入一个角度 → 先把 `/gimbal_telec_state` 置 1 →
再调用 `/rotate_to_angle` 动作 → 动作结束后发 0**。

角度约定与动作端一致：单位**度**，`0°` 指向 map 的 `+x` 轴，**顺时针（向右）为正**。

---

## 1. 为什么要这个包

视觉端（`sp_vision` 的 `sentry_debug_mpc_ros`）对 `/gimbal_telec_state`
（`std_msgs/msg/UInt8`）的处理是：

```cpp
// 只有 telec_state == 1 时才把累加的 /gimbal_angle_cmd 下发给下位机，否则下发 0
uint8_t gimbal_telec_state = ros2_publisher->get_gimbal_telec_state();
float gimbal_yaw_angle = (gimbal_telec_state == 1)
                           ? ros2_publisher->get_gimbal_yaw_angle_rad()
                           : 0.0f;
```

而 getter 带 **500 ms 超时**：

```cpp
if (gimbal_telec_state_ == 0) return 0;
if ((now - last_gimbal_telec_time_).seconds() > 0.5) return 0;
```

所以：

1. **不能只发一次 1**，必须在整个动作期间持续发（本包默认 10 Hz）；
2. **不能动作一结束就立刻发 0**，动作刚结束时可能还有最后几帧角度增量在途，
   提前切 0 会让下位机收到一个 0 角度。本包留了 `hold_before_zero`（默认 2 s）缓冲；
3. 结束时要连发几帧 0（`zero_burst`），避免单帧丢失。

---

## 2. 编译

```bash
cd ~/ros_ws
source /opt/ros/humble/setup.bash
export PATH=/usr/bin:$PATH          # 让安装出来的脚本 shebang 指到系统的 python3.10
colcon build --packages-select pb_rotate_to_angle_client
source install/setup.bash
```

> 不加 `PATH=/usr/bin` 时，`rotate_angle_client` 的 shebang 可能指向托管 3.13，
> 起来会 `ModuleNotFoundError: rclpy`。装完可以自查：
> `head -1 install/pb_rotate_to_angle_client/lib/pb_rotate_to_angle_client/rotate_angle_client`

---

## 3. 用法

### 3.1 交互模式（推荐）

```bash
ros2 run pb_rotate_to_angle_client rotate_angle_client
```

终端里一行一个角度：

```
目标角度 [deg] (0=map+x, 顺时针为正, c=取消, q=退出) > 90
  已排队: +90.0 deg
[INFO] 目标 +90.0 deg -> telec=1，等待动作服务器
[INFO] 发送目标 +90.0 deg 到 /rotate_to_angle
[INFO] 目标已接受，开始转动
[INFO] 转动中: 当前 +12.3 deg | 误差 +77.7 deg | 累计云台 +12.3 deg
...
[INFO] 动作结束 status=4 success=True timed_out=False final=+89.4 deg residual=+0.6 deg msg="reached target"
[INFO] 到位，保持 telec=1 2.00s 后发 0
[INFO] telec -> 0
```

- 支持一行多个：`30, 60 90` 会依次排队执行；
- `c` / `cancel` 取消当前动作（云台停在当时角度，不会回零）；
- `q` / `quit` / `exit` 退出；**Ctrl+C** 也会先取消动作、补发 0 再退出。

### 3.2 单次模式（脚本 / launch）

```bash
ros2 run pb_rotate_to_angle_client rotate_angle_client --ros-args \
  -p target_angle_deg:=-45.0
```

跑完一次（含发 0）自动退出，退出码 0；动作失败也退出码 0，结果看日志。

```bash
ros2 launch pb_rotate_to_angle_client rotate_once.launch.py target_angle_deg:=90.0
```

---

## 4. 一次旋转的时序

```
t0        telec=1 心跳开始（10 Hz）
          │
          ├─ arm_delay (2s)：让视觉端先吃进 1，并等云台伸到位
          │
          ├─ send_goal /rotate_to_angle ──► 动作端闭环
          │        │
          │        ├─ 45 Hz 角度增量 → /gimbal_angle_cmd
          │        │        └─► 视觉端累加，只有 telec=1 才下发下位机
          │        │
          │        └─ SUCCEEDED / ABORTED(超时) / CANCELED
          │                 │
          ├─────────────────┘
          │
          ├─ hold_before_zero (2s)：继续发 1，把最后几帧增量送完
          │
          └─ 连发 zero_burst (5) 帧 0 → 空闲 / 退出
```

失败路径（服务器没起、目标被拒、超时、取消）同样会走完 "保持 → 发 0"，
保证不会把云台标志留在 1。

---

## 5. 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `target_angle_deg` | `nan` | 设为数值即单次模式；不设则进交互模式 |
| `action_name` | `rotate_to_angle` | 动作名（nav2 带 namespace 时改成 `<ns>/rotate_to_angle`） |
| `telec_topic` | `/gimbal_telec_state` | 云台伸缩标志话题 |
| `telec_rate` | `10.0` | 心跳频率 [Hz]，必须高于 2 Hz（否则触发视觉端 500 ms 超时） |
| `arm_delay` | `2.0` | 置 1 后等多久再发目标 [s]；云台伸展慢就加大 |
| `hold_before_zero` | `2.0` | 动作结束后继续发 1 的时长 [s] |
| `zero_burst` | `5` | 结束时连发几帧 0 |
| `response_timeout` | `1.5` | 发出目标后多久没收到接受/拒绝响应就重发 [s] |
| `max_send_attempts` | `8` | 最多发几次（含首次）。动作服务器刚启动、本机还没发现它时，请求会被 DDS 静默丢弃，靠这个重试兜底 |
| `job_timeout` | `30.0` | 目标被接受后的硬超时 [s]（动作端自身是 8 s） |
| `linger_on_exit` | `0.3` | 退出前继续发 0 的时长 [s] |
| `feedback_period` | `0.5` | 反馈日志限频 [s] |

示例：

```bash
ros2 run pb_rotate_to_angle_client rotate_angle_client --ros-args \
  -p target_angle_deg:=180.0 -p arm_delay:=1.0 -p telec_rate:=20.0
```

---

## 6. 常见问题

| 现象 | 原因 / 处理 |
|---|---|
| `动作服务器连续 8 次在 1.5s 内没有响应` | 服务器确实没起，或 `action_name` 与 namespace 不匹配。**偶发**出现多半是服务器刚启动、本机还没发现它（请求被 DDS 静默丢弃），会自动重发，不用管 |
| 日志说目标已接受但车不动 | 动作端 `map -> base_footprint` TF 不存在，看动作端日志的 `cannot lookup transform` |
| 车转了但云台/下位机没收到角度 | 视觉端没跑、`/gimbal_telec_state` 没被订阅、或 `telec_rate` 低于 2 Hz |
| 结束时角度被拉回 0 | `hold_before_zero` 太小，最后一帧增量没送达就被切 0；加到 0.5~1.0 试 |
| `rclpy` 导入失败 | 编译时没加 `PATH=/usr/bin`，shebang 指错 python，重新编译 |
| 交互模式下按 `q` 丢弃了排队目标 | 设计如此，`q` 立即退出；要连续执行就别提前按 `q` |

自查命令：

```bash
ros2 topic info /gimbal_telec_state -v     # 类型应是 std_msgs/msg/UInt8
ros2 topic hz   /gimbal_telec_state        # 动作期间应约 10 Hz
ros2 topic echo /gimbal_telec_state        # 动作期间 1，结束后 0
ros2 action info /rotate_to_angle -t       # Action servers 应为 1
```

---

## 7. 已验证场景（2026-12）

- 无动作服务器：重发 8 次（每次 1.5 s）后报"没有响应"，随后发 0 退出，退出码 0；
- 客户端先起、动作服务器 3 s 后才起：前两次请求被丢，第 3 次被接受，正常转到目标
  （残差在容差内），验证了重发机制；
- 静态 TF + 真动作服务器：目标被接受、反馈正常打印、8 s 超时后结果解析正确，
  `/gimbal_telec_state` 收到 90 帧 `1`（9 s @10 Hz）后 9 帧 `0`；
- 交互模式连续两个角度（30 → -45）+ `q` 退出，队列与收尾均正常。

---

## 8. 已知限制

1. 只做客户端，不保证当前没有导航任务在跑；发目标前请自行确认没有
   `navigate_to_pose` 在执行，否则 `cmd_vel` 与云台转动会互相打架。
2. 不做角度限位，机械限位需要上游（或下位机）自己保护。
3. 结束不回零：云台停在最后角度。
4. 交互模式要求 stdin 是终端；通过 launch/脚本使用时请用 `target_angle_deg`。
