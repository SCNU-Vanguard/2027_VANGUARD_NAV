# ROS2 ↔ 云台板 LibXR SharedTopic 串口桥

把云台板（MCU）的 SharedTopic 接口接到 ROS2 导航栈上：一条物理串口（云台板第二个 USB CDC，
`usb_otg_hs_cdc2`）上复用多个逻辑话题，话题名映射成 CRC32 作为线上标识，两端按名字绑定。

导航只用到两件事：

- **下行**：`/cmd_vel` → `chassis_data`，`/gimbal_telec_state` → `gimbal_telec_state`；
- **上行**：`gimbal_quat` → 云台 yaw/pitch → `chassis → gimbal_yaw → gimbal_pitch` 的 TF。
  导航的 `robot_base_frame` 就是 `gimbal_yaw`，`sensor_scan_generation` / `loam_interface`
  都要查 `front_mid360 → gimbal_yaw`，这条 TF 缺了导航就起不来。

接口依据：`云台板-SharedTopic接口.md`；`/cmd_vel` 的轴向关系对齐 `auto_aim_debug_mpc_rosdebug.cpp`。

```
nav2 ─/cmd_vel────────────► ┐                                     ┌─► chassis_data       (12B)
决策 ─/gimbal_telec_state─► ├─ RMSerialDriver ─ LibXR::Topic ────┴─► gimbal_telec_state (1B)
                            │   (映射 + 20Hz 刷新)                        │
                            │                                   SharedTopicClient → UART → 云台板
云台板 ─UART─► SharedTopic ─┴─► gimbal_quat ─┬─► /tf  chassis→gimbal_yaw→gimbal_pitch
                                             └─► serial/gimbal_joint_state (JointState)
                       └─► gimbal_gyro / gimbal_accl / robot_game_ref（登记但不解码）
```

## 依赖版本（重要）

串口帧格式由 libxr 的 `Topic::PackedData` 定义，**不同版本的帧头不兼容**。
本包依赖的三个子模块版本必须与云台板固件 `xrobot.lock` 完全一致，
具体 commit、差异说明和离线获取方法见 [`DEPS.md`](DEPS.md)。

## 构建

```bash
colcon build --packages-up-to ros2_libxr
source install/setup.bash
```

两个坑：

- 本包要求 **C++20**（libxr 用了 `std::same_as`），已在 `CMakeLists.txt` 里显式设置。
- 若系统 PATH 里存在非系统 Python（例如 conda / 自带的 python 3.13），`rosidl` 生成消息时
  会因为找不到 `em`、`catkin_pkg` 而失败。指定系统 Python 再构建：

  ```bash
  colcon build --packages-up-to ros2_libxr \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
  ```

## 运行

```bash
ros2 launch ros2_libxr ros2_libxr_launch.py
# 临时换串口 / 翻轴（只有显式传的才覆盖 yaml）
ros2 launch ros2_libxr ros2_libxr_launch.py serial_device:=/dev/ttyACM1 vy_sign:=1.0
```

实车导航时由工作区根目录的 `start_sim.sh` 在 `MODE=reality` 下自动拉起（先起桥再接 nav2），
日志写到 `log/start_sim/serial_bridge.log`。只有显式设置了这些环境变量才会覆盖 yaml：

```bash
MODE=reality SERIAL_DEVICE=/dev/serial/by-id/usb-QDU-...-if02 VY_SIGN=1 ./start_sim.sh
MODE=reality GIMBAL_TF=false ./start_sim.sh   # 云台 TF 交给 robot_state_publisher 发
```

## 参数

配置文件：`config/ros2_libxr.yaml`

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `serial_device` | `""` | 串口路径；非空时优先，按路径打开。写死的 by-id 路径失效时会被自动纠正 |
| `serial_vid` / `serial_pid` | `1D50` / `6199` | 按 USB 描述符查找；也用来判断「板子插没插」 |
| `serial_interface` | `""` | USB 控制接口名；复合设备有两个 CDC，用它挑第二个口 |
| `serial_id_hint` | `QDU-Future_MainCtrl` | by-id 里认板子的产品名片段，换过序列号的同型号板子也能找到 |
| `serial_if_suffix` | `-if02` | 共享话题所在 CDC 的接口后缀（by-id 里表现为 `-if02`） |
| `serial_wait_timeout_sec` | `15.0` | 找不到串口多久后补一次带排查清单的 ERROR；`<=0` 只保留每秒 WARN |
| `baudrate` | `115200` | CDC ACM 实际不生效，但 LibXR 要求合法值 |
| `tx_rate_hz` | `20.0` | 新鲜 `/cmd_vel` 期间 `chassis_data` 刷新频率 |
| `cmd_vel_timeout` | `0.25` | `/cmd_vel` 超时后停止刷新，交由固件超时清零 |
| `gimbal_pub_rate_hz` | `50.0` | 云台 TF / joint_states 发布频率 |
| `vy_sign` | `-1.0` | `vy = vy_sign * linear.y`，与 `auto_aim_debug` 的 `(vx, -vy)` 一致 |
| `w_sign` | `1.0` | `w = w_sign * angular.z` |
| `yaw_sign` / `pitch_sign` | `1.0` / `1.0` | 关节角方向，实车反了取 `-1` |
| `yaw_offset_rad` / `pitch_offset_rad` | `0.0` | 零位补偿（云台上电时不正对底盘前方） |
| `zero_on_start` | `true` | 第一帧姿态当作 0 位，让 `gimbal_yaw` 上电瞬间与底盘对齐 |
| `publish_gimbal_tf` | `true` | 直接发 `chassis→gimbal_yaw→gimbal_pitch` 的 `/tf` |
| `publish_static_tf` | `true` | 发 `base_footprint→chassis`、`chassis→front_mid360` 两条静态 TF |
| `publish_joint_state` | `true` | 发 `serial/gimbal_joint_state`（给 `robot_state_publisher` 用） |
| `base_frame` / `chassis_frame` / `gimbal_*_frame` / `lidar_frame` | 见 yaml | 坐标系名，必须与 URDF、nav2 参数一致 |
| `chassis_z` / `gimbal_yaw_z` / `gimbal_pitch_z` | `0.08094` / `0.131` / `0.181` | 关节安装高度 |
| `lidar_mount_xyz` / `lidar_mount_rpy` | `[0.05576,-0.15689,0.13361]` / `[-0.2618,0,3.1416]` | 雷达固连在底盘上的安装位姿 |
| `cmd_vel_topic` / `gimbal_telec_state_topic` | `/cmd_vel` / `/gimbal_telec_state` | ROS 侧输入话题名 |

> 串口没插时节点**不会卡住**：它照常起来（静态 TF、话题都在），并且每秒打一条
> `Cannot find UART device: ..., retrying...`，后面会直接告诉你板子在不在 USB 上
> （`USB 上没有 1D50:6199：板子没插` / `板子在线：... 已枚举成 /dev/ttyACM1，只是路径不对`）。
> 插好板子后 1 s 内自动建桥，不用重启节点。等 `serial_wait_timeout_sec`（默认 15 s）
> 之后还会补一次带排查清单的 ERROR。

## 话题 / TF 接口

### 上位机 → 云台板（收到 ROS 消息时转发）

| ROS2 订阅 | 消息 | LibXR 话题 | 载荷 | 映射 |
| --- | --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | `chassis_data` | `HostChassisTarget{vx,vy,w}` 12B | `vx = linear.x`、`vy = vy_sign·linear.y`、`w = w_sign·angular.z` |
| `/gimbal_telec_state` | `std_msgs/UInt8` | `gimbal_telec_state` | `uint8_t` 1B | `0` 伸头 / `1` 缩头，收到即转发 |

两个下行话题都只在收到对应 ROS 消息时转发，不再由节点定时重发或自动补发零值。
`chassis_data` 按 `tx_rate_hz` 周期刷新，但只要 `/cmd_vel` 在 `cmd_vel_timeout` 窗口内持续更新才发送；超时后停止刷新，由固件的 100 ms 超时保护清零。`/gimbal_telec_state` 仍仅在收到 ROS 消息时转发，不周期重发。

### 云台板 → 上位机

| LibXR 话题 | 载荷 | 输出 |
| --- | --- | --- |
| `gimbal_quat` | `QuaternionPayload{x,y,z,w}` 16B（Eigen 系数序） | `/tf` `chassis→gimbal_yaw→gimbal_pitch` + `serial/gimbal_joint_state` |
| `gimbal_gyro` / `gimbal_accl` | `Vector3Payload` 12B | 无（只登记，不解码） |
| `robot_game_ref` | 117B | 无（只登记，不解码） |

后三个话题**必须登记**（哪怕不解码）：LibXR 的解析器遇到未登记的话题会 `ResetParser`
重新找帧头，固件持续发这些包时每帧都会让解析器失步重同步，有概率连带丢掉 `gimbal_quat`。

### 四元数 → TF 的换算

线上四元数是云台板 AHRS 的姿态（`x,y,z,w` 顺序）：roll/pitch 相对重力，yaw 相对上电朝向，
**不是「相对底盘」的关节角**。所以默认 `zero_on_start=true`，把第一帧当零位，
让 `gimbal_yaw` 上电瞬间与底盘对齐；随后按 ZYX 分解出 yaw / pitch，填进两条动态 TF：

| 父子帧 | 平移 | 旋转 |
| --- | --- | --- |
| `chassis → gimbal_yaw` | `(0, 0, gimbal_yaw_z)` | 绕 z 转 `yaw` |
| `gimbal_yaw → gimbal_pitch` | `(0, 0, gimbal_pitch_z)` | 绕 y 转 `pitch` |

静态 TF（`publish_static_tf`）补齐 URDF 里固定不动的那部分，数值与
`pb2025_robot_description/resource/xmacro/pb2025_sentry_robot.sdf.xmacro` 一致：

| 父子帧 | 平移 | 旋转 |
| --- | --- | --- |
| `base_footprint → chassis` | `(0, 0, 0.08094)` | 无 |
| `chassis → front_mid360` | `(0.05576, -0.15689, 0.13361)` | `(-15°, 0, 180°)`（半圆球朝右外） |

默认配置（`publish_gimbal_tf=true`）下本节点独占这条链，不需要 `robot_state_publisher`；
实车 launch 的 `use_robot_state_pub` 默认就是 `False`，正好对上。

⚠️ **不要两边同时发**：如果开了 `robot_state_publisher`（`use_robot_state_pub:=true`，
它会从 `serial/gimbal_joint_state` 经 `joint_state_publisher` 拿关节角，再自己发
`chassis→gimbal_yaw`），必须设 `publish_gimbal_tf:=false`（`GIMBAL_TF=false`），
同时建议 `publish_static_tf:=false`，否则 `chassis→front_mid360` 会和 URDF 的
`/tf_static` 撞车。同一对父子帧有两个发布者时 TF 会抖、`/tf_static` 会报 conflicting。

### 已知限制

AHRS 的 yaw 是「相对上电朝向」的绝对角，底盘自身旋转时它不会跟着底盘转。所以
`gimbal_yaw` 严格说是「云台相对上电时刻的姿态」，不是「云台相对底盘的关节角」。
在没有底盘 IMU 的情况下，这是单靠云台板能拿到的最好估计：云台左右摆动时导航 base 帧
会正确跟随，但底盘原地大角度自转时，`odom→gimbal_yaw` 里的航向会有二次计入。
真要做到严格解耦，需要底盘侧的 yaw（轮速/底盘 IMU）再做一次差分。

## 与固件联调必须确认的三件事

1. **两边的共享话题表要能对上**（`bsp-dev-mc02/User/xrobot.yaml`）：

   ```yaml
   # 云台板收：必须包含这 2 个，否则 SharedTopic 按名字 Find 失败
   - module: xrobot-org/SharedTopicClient
     args:
       - topic_configs: '{"chassis_data", "gimbal_telec_state"}'

   # 云台板发：必须包含这 4 个（上位机全部登记）
   - module: xrobot-org/SharedTopic
     args:
       - topic_configs: '{"gimbal_quat", "gimbal_gyro", "gimbal_accl", "robot_game_ref"}'
   ```

   话题名必须**逐字一致**：线上标识是名字的 CRC32，改一个字母就收不到。
   注意本节点**不再发** `target_euler` / `fire_notify`，固件那边收不到是正常的。

2. **底盘要动还要求 CMD 处于 `CMD_AUTO_CTRL`**：接口文档写明「左拨杆上位为 RELAX，
   当前固件仅开放导航相关输入，尚未接到导航动作状态机」，`chassis_data` 只是喂给底盘目标。

3. **确认轴系**：上位机发的是机体系（x 前、y 左）。若实车「往前走变横移」，改 `vy_sign`
   参数即可（`-1` 与参考实现一致），不要动代码。

## 先验串口：`gimbal_quat` 到底收到没有

上车第一步不要急着起导航，先用串口探针确认板子真的在发、且四元数是对的。
这个脚本不依赖 ROS / libxr / pyserial，只用标准库裸读串口：

```bash
python3 src/ROS2_LIBXR/tools/probe_serial.py            # 自动挑在发帧的那个口
python3 src/ROS2_LIBXR/tools/probe_serial.py /dev/ttyACM1
python3 src/ROS2_LIBXR/tools/probe_serial.py --selftest  # 不接硬件，验解析器
```

它会打印「每个话题收到多少帧 / 速率 / 载荷长度」，再单独判决 `gimbal_quat`：
模长是否接近 1、有没有 NaN、欧拉角多少。判据是拿节点同一套 CRC 和
Euler 公式算的，所以探针说对了，节点就一定解得出来。

```
话题                    帧数      速率  载荷长度  备注
gimbal_quat               50    50.0Hz        16
gimbal_gyro               50    50.0Hz        12
robot_game_ref            10    10.0Hz       117
坏帧：头 CRC 0，帧尾 CRC 0，丢弃 0 字节

gimbal_quat：50 帧，50.0 Hz
  末帧 (x,y,z,w) = ( 0.000000,  0.000000,  0.382683,  0.923880)
  模长 min=1.000000 max=1.000000
  末帧欧拉角（ZYX）：roll= 0.00°  pitch= 0.00°  yaw= 45.00°
✅ 收到正确的四元数
```

注意两点：打开 CDC 口会拉 DTR，部分固件会复位一次，**前 1~3 秒没数据是正常的**；
板子有两个 CDC，共享话题挂在 `usb_otg_hs_cdc2`，Linux 上通常是 `ttyACM1` 而不是 `ttyACM0`。

探针通过后再起节点看 TF：

```bash
ros2 run ros2_libxr ros2_libxr_node --ros-args -p serial_device:=/dev/ttyACM1
ros2 run tf2_ros tf2_echo chassis gimbal_yaw
ros2 topic echo /serial/gimbal_joint_state
```

## 自检（不接硬件）

```bash
# 1) 帧往返 + 映射/姿态解算单测（全部 PASS 才算过）
bash src/ROS2_LIBXR/tools/build_selftest.sh

# 2) 端到端：用伪终端冒充云台板，验证 /cmd_vel 真的变成串口帧、gimbal_quat 真的变成 TF
#    （需要 /dev/pts）
python3 src/ROS2_LIBXR/tools/pty_bridge_selftest.py
```

实测输出（libxr `5161373`）：

```
载荷尺寸：chassis_data=12 telec=1 quat=16 vec3=12 referee=117
chassis_data         帧长  29（头 17 + 载荷 12）  crc32=0x4149F404  PASS
gimbal_telec_state   帧长  18（头 17 + 载荷  1）  crc32=0xE4CB29E8  PASS
gimbal_quat          帧长  33（头 17 + 载荷 16）  crc32=0xBD0471CC  PASS
robot_game_ref       帧长 134（头 17 + 载荷117）  crc32=0x33DD3798  PASS

1 直传 vx、vy 取反、w 直传                     PASS
2 cmd_vel 超时归零                             PASS
...
10 上电零位：40°→0，55°→15°                    PASS
12 190° 归一化到 -170°                         PASS
ALL PASS
```

帧结构（`PACK_BASE_SIZE = 17`）：

| 偏移 | 长度 | 字段 |
| --- | --- | --- |
| 0 | 1 | 前缀 `0x5A` |
| 1 | 3 | 载荷长度（小端 24 位） |
| 4 | 4 | 话题名 CRC32（小端；= `zlib.crc32(name) ^ 0xFFFFFFFF`） |
| 8 | 6 | 微秒时间戳（小端 48 位） |
| 14 | 1 | 协议版本 |
| 15 | 1 | 头部 CRC8 |
| 16 | N | 载荷 |
| 16+N | 1 | 载荷 CRC8 |

## 新增话题

两端各改两处，**话题名必须逐字一致**：

- 接收（云台板 → ROS2）：`CreateTopic<T>(name)` → 名字加进 `CreateBridge()` 的 `SharedTopic`
  列表 → 注册回调，在回调里 store / publish。
- 发送（ROS2 → 云台板）：`CreateTopic<T>(name)` → 名字加进 `SharedTopicClient` 列表 →
  在 `PublishTx()` 里 `topic.Publish(data)`。

`T` 必须与固件侧 `CreateTopic<T>` 的类型完全一致（决定载荷字节数），否则接收端 `Server`
会因长度不符丢弃整帧。载荷结构体统一写在 `include/ros2_libxr/gimbal_board_types.hpp`，
用 `[[gnu::packed]]` + `static_assert` 锁死尺寸。

## 排错

| 现象 | 排查 |
| --- | --- |
| 只有 `Cannot find UART device` | 在等串口；`lsusb`、`ls -l /dev/ttyACM* /dev/serial/by-id/` |
| 串口有字节，云台板不响应 | 话题名不一致（对比 CRC32）、或固件没登记该话题 |
| 车往侧面走 | `vy_sign` / `w_sign` 符号不对 |
| 车不动但串口在发 | CMD 不在 `CMD_AUTO_CTRL`，或 `HostData` 100 ms 超时清零（桥没持续发） |
| nav2 报 `Timed out waiting for transform from gimbal_yaw_fake to odom` | 桥没起 / 串口没打开 → 没有 `chassis→gimbal_yaw`；或 `publish_gimbal_tf=false` 但没起 RSP |
| 云台朝向反了 / 偏 90° | `yaw_sign` 取反，或 `yaw_offset_rad` 补零位 |
| TF 抖动、`TF_REPEATED_DATA` | `robot_state_publisher` 和 `publish_gimbal_tf` 同时在发 `gimbal_yaw` |
| `ros2 topic hz /cmd_vel` 有频率，串口没字节 | 桥没起，或 `/cmd_vel` 被 namespace 改写 |
