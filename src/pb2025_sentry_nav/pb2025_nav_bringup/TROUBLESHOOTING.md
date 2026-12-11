# 现实导航启动问题与处理记录

本文按本次排查中遇到的问题逐项记录症状、原因、处理变更和验证状态。重点区分已由日志或命令验证的修复，以及必须在机器人上重新启动后才能确认的运行状态。

## 1. 构建时找不到 ROS 2 / PCL 头文件

- **症状**：执行工作区构建时，出现 Nav2 头文件、`pcl_ros` 的 transforms 头文件等找不到的错误；之后执行 overlay 的 `setup.bash` 也无法正常使用。
- **原因**：构建 overlay 前没有先加载 ROS 2 Humble 的环境，colcon 无法正确找到 `/opt/ros/humble` 下的包和依赖。
- **处理**：先 source ROS 发行版环境，再从工作区根目录构建；构建成功后 source 工作区 overlay。

  ```bash
  source /opt/ros/humble/setup.bash
  colcon build --symlink-install
  source install/setup.bash
  ```

- **验证状态**：后续工作区构建成功。以后在新终端中也要先 source ROS，再 source 工作区 overlay。

## 2. 启动时找不到 `pb2025_robot_description`

- **症状**：launch 报错，提示找不到包 `pb2025_robot_description`。
- **原因**：导航 bringup 在运行时使用机器人描述包，但导航包清单没有声明对应的运行依赖。
- **处理变更**：在 [`pb2025_nav_bringup/package.xml`](package.xml) 中添加 `pb2025_robot_description` 的 `exec_depend`，并重新构建工作区。
- **验证状态**：包缺失错误解除，启动继续进入后续依赖检查。

## 3. 机器人描述转换时报 `No module named 'xmacro'`

- **症状**：机器人描述 launch 在 Python 导入阶段报错，无法导入 `xmacro`。
- **原因**：当前 Python 环境缺少 xmacro；该模块用于机器人描述中的 SDF/xmacro 转换流程。
- **处理**：用运行 ROS launch 的同一个 Python 解释器安装用户级模块：

  ```bash
  python3 -m pip install --user xmacro
  ```

  同时更新了 [`pb2025_robot_description/README.md`](../../pb2025_robot_description/README.md) 的安装说明，明确使用 `python3 -m pip` 和同一 Python 解释器。
- **验证状态**：xmacro 导入错误解除。

## 4. 缺少 `joint_state_publisher` 包

- **症状**：机器人描述 launch 提示找不到 `joint_state_publisher`。
- **原因**：工作区中没有该 ROS 包，而机器人描述 launch 需要它。
- **处理变更**：将 `joint_state_publisher` 仓库的 `feat-offset-timestamp` 分支加入工作区 [`joint_state_publisher`](../../joint_state_publisher)，并在 [`pb2025_robot_description/package.xml`](../../pb2025_robot_description/package.xml) 添加 `joint_state_publisher` 和 `robot_state_publisher` 两项运行依赖；随后重新构建。
- **验证状态**：缺包错误解除，机器人描述节点能够继续启动并展开模型描述。

## 5. MVS 相机 SDK 的库路径破坏 ROS 节点加载

- **症状**：Point-LIO 出现 `libusb_set_option` 未定义符号错误并以退出码 127 退出；此前还观察到 `GLIBC_PRIVATE`/pthread ABI 错误。最新一次启动日志也记录了 Point-LIO 立即退出，后续进程异常和 launch 清理失败。
- **原因**：shell 环境中的 `LD_LIBRARY_PATH` 将 `/opt/MVS/lib/64`、`/opt/MVS/lib/32` 放在 ROS/系统库前面。MVS SDK 自带的 `libusb` 与 PCL/ROS 所需版本不兼容，导致运行时动态链接器选错库。`ldd -r` 曾确认 Point-LIO 的 `libpcl_io` 解析到了 MVS 的 `libusb`，并报告缺少 `libusb_set_option`。
- **处理变更**：在 [`rm_navigation_reality_launch.py`](launch/rm_navigation_reality_launch.py) 添加启动期环境过滤：只从该导航 launch 子树继承的 `LD_LIBRARY_PATH` 中移除 `/opt/MVS` 目录，保留其他 ROS、系统和用户路径。没有改写系统的 MVS SDK 安装，也没有全局删除相机相关环境变量。
- **验证状态**：
  - 过滤后的 `ldd -r` 使用系统 `libusb`，不再报告此前的未定义符号。
  - Python 语法编译通过。
  - 对 MVS 路径过滤逻辑的断言测试通过，确认 ROS/自定义路径保留。
  - `ros2 launch ... --show-args` 成功解析。
  - 尚未在应用该修复后重新运行完整的真实导航，因此 Point-LIO 是否稳定存活、后续进程异常是否完全消除，仍需现场启动确认。

## 6. 雷达网卡没有地址，初始时无法确认雷达 IP

- **症状**：雷达已接线，但主机侧以太网接口没有 IPv4 地址，无法直接访问雷达。
- **处理**：临时通过 NetworkManager 将 `enp44s0` 配置为 `192.168.1.50/24`，不配置默认网关；随后发现 Livox 雷达地址为 `192.168.1.142`，并通过 ping 确认可达。雷达/主机地址配置记录在 [`mid360_user_config.json`](config/reality/mid360_user_config.json)。
- **验证状态**：雷达曾成功初始化，Livox 数据流曾以约 20 Hz 点云、约 200 Hz IMU 被观察到。
- **注意**：该地址是为雷达直连网段临时设置的。本次排查没有确认 NetworkManager 是否已恢复网卡原配置；完成雷达使用后应按现场网络配置恢复该连接，避免影响原网络。

## 7. 重复启动导航造成 lifecycle transition 错误

- **症状**：日志出现 map_server、controller_server 等节点的 lifecycle 切换失败或 “No transition matching 1” 一类错误。
- **原因**：同一 ROS domain 内同时运行了两份导航 launch，它们都使用 `/nav2_container`，从而重复装载组件并对同一 lifecycle 节点重复执行状态转换。
- **处理**：停止多余的验证实例，只保留一个导航 launch；检查 ROS graph，确保不再残留第二份 Nav2 container/组件。源码核对未发现 launch 自身重复装载 action，因此没有为此修改 launch 源码。
- **验证状态**：单实例验证时 localization/navigation lifecycle 组件各加载一次并进入 active；随后停止验证实例，避免与用户终端中的实例冲突。
- **操作建议**：排查时先确认旧 launch 已停止，再启动一次；不要通过反复启动相同 launch 来“重试”。

## 8. Nav2 local costmap 等待 `odom -> gimbal_yaw_fake`，TF 树缺失

- **症状**：`local_costmap` 重复报告等待 `odom` 到 `gimbal_yaw_fake` 的 transform 超时；当时 `tf2_echo` 也无法找到 `odom`、`map`、`base_footprint` 等预期 frame。
- **原因**：启动日志确认 Point-LIO 在初始化阶段就因上一节的动态库冲突以退出码 127 结束，因此里程计/TF 链的源头未正常工作。现实参数中 [`nav2_params.yaml`](config/reality/nav2_params.yaml) 配置了 Point-LIO、`loam_interface` 和 `fake_vel_transform` 的里程计/frame 关系：Nav2 local costmap 使用 `odom` 与 `gimbal_yaw_fake`，而 fake velocity transform 订阅 `odometry` 并配置 `gimbal_yaw`/`gimbal_yaw_fake`。Point-LIO 未运行时，下游缺少这些数据/变换是预期结果。
- **相关配置**：[`localization_launch.py`](launch/localization_launch.py) 启动 Point-LIO；在 `use_relocalization:=False` 时还会发布静态 `map -> odom`。这个静态变换不能替代 Point-LIO 提供的 odometry，也不能代替 `odom -> gimbal_yaw_fake`。
- **处理**：本次针对已确认的上游根因，修复了现实导航 launch 的 MVS 动态库路径过滤；没有额外添加静态 `odom -> base` 或 `odom -> gimbal_yaw_fake` 变换，因为那会掩盖里程计未工作的事实并产生不真实的机器人位姿。
- **验证状态**：过滤器的单元式检查和 launch 参数解析通过，但修复后的完整导航尚未重启验证。`odom` TF 恢复及 `local_costmap` 激活仍是待确认项。
- **重启后的核对步骤**：只启动一份真实导航实例，先确认 `point_lio` 存活，再检查 odometry topic 和 TF：

  ```bash
  ros2 node list
  ros2 topic list | grep -E 'odometry|aft_mapped_to_init|cloud_registered'
  ros2 topic hz /odometry
  ros2 run tf2_ros tf2_echo odom gimbal_yaw_fake
  ros2 lifecycle get /controller_server
  ```

  如果实际 topic 在 namespace 下，按 `ros2 topic list` 输出使用对应完整名称。要确认 costmap 是否越过 transform 等待错误，并确认 navigation lifecycle 最终 active。

## 9. RViz GLSL shader 错误

- **症状**：RViz 输出 GLSL shader link 错误；某次完整启动日志中 RViz 进程也以信号退出。
- **可能原因**：OpenGL/OGRE 与图形驱动、显示服务器或远程/无头运行环境不兼容。现有证据不足以认定这是导航 TF 问题的根因。
- **处理/隔离方法**：可以临时用 `use_rviz:=False` 单独验证导航节点和 TF；之后在有可用图形会话的桌面环境中单独检查 RViz 的 OpenGL/驱动。此问题在本次对话中没有完成修复。

  ```bash
  ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py world:=rmuc_2024 slam:=False use_robot_state_pub:=True use_rviz:=False
  ```

## 本次修复与待办汇总

- **已处理**：构建前加载 ROS 环境；补齐机器人描述运行依赖；安装并记录 xmacro；加入 `joint_state_publisher` 及相关运行依赖；现实导航启动过滤 MVS 库目录；识别雷达地址并临时配置直连网段；确认重复 lifecycle 错误来自同时运行的两份 launch。
- **已完成的检查**：MVS 路径过滤后动态库检查、launch Python 语法编译、过滤逻辑断言、launch 参数解析均通过。
- **现场仍需确认**：单实例重新启动后的 Point-LIO 存活、`/odometry` 实际频率、`odom -> gimbal_yaw_fake` TF、Nav2 local costmap/lifecycle 激活；RViz GLSL/OpenGL 问题；临时网卡配置是否已恢复。
