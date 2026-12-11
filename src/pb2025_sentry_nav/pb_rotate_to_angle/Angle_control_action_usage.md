# `rotate_to_angle` 动作使用指南

让车体转到 map 坐标系下的指定 yaw。角度使用**弧度**、**0 rad 指向 map 的 +x 轴**、**顺时针（向右）为正**。

- 动作名：`/rotate_to_angle`
- 动作类型：`pb_rotate_to_angle/action/RotateToAngle`
- 输出话题：`/target_euler`（`gimbal_interfaces/msg/HostGimbalTarget`，仅 `yaw_dot` 非零，单位 rad/s）
- 工作方式：只用 `map -> base_footprint` 的 yaw 做闭环，速度 PI 输出经 USB 串口 `target_euler` 发给下位机

---

## 1. 编译

```bash
cd ~/ros_ws
source /opt/ros/humble/setup.bash
export PATH=/usr/bin:$PATH          # 关键，见下方说明
colcon build --packages-select pb_rotate_to_angle pb2025_nav_bringup \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

> **为什么要 `PATH=/usr/bin`**：本机的默认 `python3` 是托管的 3.13，ROS 的
> `rosidl_adapter` 依赖 `em` 包但 3.13 环境里没有，编译会报
> `ModuleNotFoundError: No module named 'em'`。加上这两个参数走系统的 3.10 即可。

---

## 2. 启动

### 2.1 随导航一起启动（默认，推荐）

节点已经挂在 nav2 的 launch 里，**默认会启动**，不需要额外做什么：

```bash
# 实车
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py

# 仿真
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=rmuc_2025
```

不想要这个动作时关掉：

```bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py use_rotate_to_angle:=False
```

### 2.2 单独启动（调试 / 不跑导航时）

```bash
ros2 run pb_rotate_to_angle rotate_to_angle_server --ros-args \
  --params-file install/pb2025_nav_bringup/share/pb2025_nav_bringup/config/reality/nav2_params.yaml
```

只想临时改几个参数，不必动 yaml（未指定的参数取默认值）：

```bash
ros2 run pb_rotate_to_angle rotate_to_angle_server --ros-args \
  -p kp:=1.2 -p ki:=0.2 -p max_speed:=60.0 -p timeout:=15.0
```

> 单独启动时不会有 nav2 的 `map -> odom` 之类 TF，必须自己保证 TF 树存在，否则每次 goal 都会
> 立刻被拒绝（见 5.1）。

### 2.3 确认起来了

```bash
ros2 action list | grep rotate          # 应看到 /rotate_to_angle
ros2 action info /rotate_to_angle       # 能看到 1 个 action server
ros2 node list | grep rotate            # rotate_to_angle_server
```

启动日志里应有一行：

```
rotate_to_angle server ready | map -> base_footprint | target_euler 'target_euler' | kp=0.800 ki=0.150 max_speed=40.0 rad/s tol=2.00 rad timeout=8.0 s rate=50.0 Hz
```

参数有没有加载成功，看这一行就知道。

---

## 3. 发目标角度

### 3.1 命令行

```bash
# 转到 map 的 90°（逆时针 90°，即向左）
ros2 action send_goal /rotate_to_angle pb_rotate_to_angle/action/RotateToAngle \
  "{target_angle_rad: 1.5707963}" --feedback

# 转到 -45°（顺时针 45°，即向右）
ros2 action send_goal /rotate_to_angle pb_rotate_to_angle/action/RotateToAngle \
  "{target_angle_rad: -0.7853982}"

# 查看接口定义
ros2 interface show pb_rotate_to_angle/action/RotateToAngle
```

`--feedback` 会持续打印当前角、误差、已发出的累计云台角。命令行 Ctrl+C 相当于 cancel。

### 3.2 Python 客户端

```python
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from pb_rotate_to_angle.action import RotateToAngle


class Rotator(Node):
    def __init__(self):
        super().__init__("rotate_client")
        self._client = ActionClient(self, RotateToAngle, "rotate_to_angle")

    def rotate(self, target_rad: float) -> bool:
        if not self._client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("action server not available")
            return False

        goal = RotateToAngle.Goal()
        goal.target_angle_rad = float(target_rad)

        send_future = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
        rclpy.spin_until_future_complete(self, send_future)

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("goal rejected")
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = result_future.result().result

        self.get_logger().info(
            f"success={result.success} timed_out={result.timed_out} "
            f"final={result.final_angle_rad:.1f}rad residual={result.residual_error_rad:.1f}rad "
            f"msg='{result.message}'"
        )
        return result.success

    def _on_feedback(self, msg):
        fb = msg.feedback
        self.get_logger().debug(f"error={fb.error_rad:.1f} gimbal_cmd={fb.commanded_gimbal_yaw_rad:.1f}")


def main():
    rclpy.init()
    node = Rotator()
    try:
        node.rotate(1.5707963)
    finally:
        node.destroy_node()
        rclpy.shutdown()
```

> `spin_until_future_complete` 只能用在脚本主流程里；如果要在回调里发 goal，请改用
> `add_done_callback`，否则会死锁。

### 3.3 取消

```bash
# 客户端里
goal_handle.cancel_goal_async()
```

取消后动作返回 `CANCELED`，云台停在当时的角度，不会回零。

---

## 4. 结果怎么判

| 字段 | 含义 |
|---|---|
| `success` | 是否在容差内到位 |
| `timed_out` | 是否因为超时结束 |
| `final_angle_rad` | 结束时的实测角度 |
| `residual_error_rad` | 目标 − 实测（已归一化到 [-180,180)） |
| `message` | 结束原因的文字说明 |

三种结束状态：

- `SUCCEEDED` + `success=true` → 到位
- `ABORTED` + `timed_out=true` → 超时未到位（角度可能只转了一部分）
- `ABORTED` + `message` 含 `cannot lookup transform` → 帧名配错，车根本没动
- `CANCELED` → 被调用方取消

---

## 5. 参数调整

全部在 `config/reality/nav2_params.yaml`（仿真用 `config/simulation/`）的
`rotate_to_angle_server` 段。**参数只在节点启动时读取，`ros2 param set` 改了不生效，需重启节点。**

| 参数 | 默认 | 作用 | 什么时候改 |
|---|---|---|---|
| `kp` | 0.8 | 比例增益，误差 1 rad 对应 0.8 rad/s | 转得太肉 / 目标附近来回摆 |
| `ki` | 0.15 | 积分增益，消静差 | 总是差几弧度转不到位 |
| `integral_limit` | 10.0 | 积分项输出限幅 [rad/s] | 有过冲时调小 |
| `max_speed` | 40.0 | 最大转动速度 [rad/s] | 想转快点/稳一点 |
| `control_frequency` | 50.0 | 控制/发布频率 [Hz] | 一般不动 |
| `tolerance` | 2.0 | 到位判据 [rad] | 精度不够 / 老是在目标附近抖 |
| `timeout` | 8.0 | 超时 [s] | 大角度转不到位就超时 |
| `transform_timeout` | 0.05 | 单次 TF 查询超时 [s] | 一般不动 |
| `map_frame` / `base_frame` | `map` / `base_footprint` | 闭环反馈 TF | 实车帧名不是 `base_footprint` 时 |
| `target_topic` | `target_euler` | 输出话题名 | 串口桥订阅的话题名 |

**调参顺序建议**

1. 先定 `max_speed`：想要的最大角速弧度，比如 1 rad/s 就填 1。
2. 再调 `kp`：从 0.5 开始，每次 ±30%。太小会"慢慢爬"，太大会在目标附近反复越过。
3. 最后调 `ki`：只在稳定差几弧度时加，0.05 → 0.1 → 0.2，过冲就回退。
4. `timeout` 按最坏情况估：`最大角度差 / max_speed × 2`，例如 3.14/1 = 3.14 s，给到 6~8 s。

---

## 6. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| goal 一发出就 `ABORTED`，日志 `cannot lookup transform` | `map -> base_frame` 不存在 / 帧名不对 | `ros2 run tf2_ros tf2_echo map base_footprint` 确认；不对就改 `base_frame` |
| 一直转/一直发数，最后超时 | 云台没真正执行（下位机没接、没累加） | 对照 [`GIMBAL_ANGLE_CMD_SPEC.md`](./GIMBAL_ANGLE_CMD_SPEC.md) 检查接收端 |
| 转到目标附近来回摆 | `kp` 太大，或执行延迟大 | 降 `kp`、加大 `tolerance`、降 `control_frequency` |
| 停在离目标 3~5° 的地方不动 | 静摩擦/死区，P 项不够 | 加 `ki`（0.2 起），或加 `kp` |
| 方向反了 | 接收端符号理解反 | 确认"正 = 顺时针 = 向右"；或车体 yaw 定义与 map 不符 |
| `SUCCEEDED` 但车实际朝向不对 | 反馈帧不是车体朝向（比如用了 `gimbal_yaw_fake`） | 换 `base_frame` |
| 话题在 50 Hz 跳但车不动 | 话题没人订阅 / 下位机忽略了小增量 | `ros2 topic info /target_euler -v` 看订阅者数 |
| 仿真里跑不动 | 仿真模型里没有 `base_footprint` 帧 | 仿真请把 `base_frame` 改成 `gimbal_yaw` 或 `gimbal_yaw_fake` |

---

## 7. 已知限制

1. **参数不支持热更新**：改 yaml 或 `-p` 后需重启节点（单独跑也就一两秒）。
2. **不管导航**：动作执行时如果 nav2 正在规划/跟随路径，`cmd_vel` 和云台转动会互相打架。
   要么保证当前没有导航任务，要么在发 goal 前先取消当前的 `navigate_to_pose`。
3. **只闭环 yaw**：车在前进/横移时也能跑，但车体的平移会同时改变 yaw，可能引起额外修正。
   建议静止状态下使用。
4. **没有机械限位保护**：如果云台有物理限位，需要在接收端或上游限制目标角度。
5. **不做回零**：动作结束后云台停在最后角度。
6. **不能直接用在 Nav2 行为树里**：如果要在 BT 里当节点用，需要再写一个
   `nav2_behavior_tree::BtActionNode` 插件包装（需要的话可以再加）。

---

## 8. 相关文件

| 文件 | 内容 |
|---|---|
| `action/RotateToAngle.action` | 动作接口定义 |
| `src/rotate_to_angle_server.cpp` | 节点实现（PI + TF 闭环 + 增量发布） |
| `GIMBAL_ANGLE_CMD_SPEC.md` | 给下位机接收端的 `/target_euler` 话题规范 |
| `../pb2025_nav_bringup/config/reality/nav2_params.yaml` | 实车参数（`rotate_to_angle_server` 段） |
| `../pb2025_nav_bringup/config/simulation/nav2_params.yaml` | 仿真参数 |
| `../pb2025_nav_bringup/launch/navigation_launch.py` | 节点加载位置 |
