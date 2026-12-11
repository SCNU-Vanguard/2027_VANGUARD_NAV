# `target_euler` 消息与串口映射

`gimbal_interfaces/msg/HostGimbalTarget` 的字段顺序与 USB SharedTopic 固件载荷 `HostGimbalTarget` 一致，共 9 个 `float32`：

```text
float32 rol, pit, yaw
float32 rol_dot, pit_dot, yaw_dot
float32 rol_ddot, pit_ddot, yaw_ddot
```

角度使用 rad，角速度使用 rad/s，加速度使用 rad/s²。`rotate_to_angle_server` 在动作期间发布该消息，仅设置 `yaw_dot`，其余字段为零。动作控制器内部按顺时针为正；发布给下位机前会对 `yaw_dot` 取反，以匹配下位机的符号约定。串口节点订阅 ROS `target_euler`，映射到 LibXR SharedTopic 同名话题并通过 USB 发往下位机。

快速检查：

```bash
ros2 interface show gimbal_interfaces/msg/HostGimbalTarget
ros2 topic info /target_euler -v
ros2 topic echo /target_euler
```
