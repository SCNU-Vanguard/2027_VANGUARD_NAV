> 2026-12-01 已移植 ros_ws 的最终过洞方案（独立代价层、0.28 m 洞口膨胀、雷达偏移修复、低矮模型与 MPC）。当前工程的编译、运行和验证入口见 [移植说明](docs/ros_ws_20261201/README.md)。

# 2027_VANGUARD_NAV

SCNU-Vanguard 2027 赛季哨兵 / 步兵导航工作空间，基于 ROS 2 Humble、Gazebo 和 Navigation2。

本项目以**深圳北理莫斯科大学北极熊战队的 `pb2025_sentry_nav` 导航栈**为主体，保留 Point-LIO、坐标适配、地形分析和全向底盘控制链路，接入**东北大学 T-DT 的 Z-Localization 定位后端**，增强先验地图定位、定位质量评估与丢失恢复能力，并加入本队的仿真、地图对齐和接口适配。

本文依据当前仓库源码整理，核对日期：2026-11-22。这里的“东大”指东北大学。

> 当前融合组合是 **Point-LIO 前端 + Z-Localization 后端 + 深北莫 Nav2 导航链路**，通过 `use_zloc:=True` 启用。当前仓库没有 ZLIO 前端包、`zlio_legacy_bridge.py` 或 `use_zlio` 切换参数；旧文档中的 ZLIO 前端命令不适用于本版本。当前三维先验地图包也不完整，运行前须补齐地图资产。

## 1. 阅读导航

- [方案来源与模块分工](#2-方案来源与模块分工)
- [整体架构与数据流](#3-整体架构与数据流)
- [坐标系与融合接口](#4-坐标系与融合接口)
- [东北大学定位后端](#5-东北大学定位后端)
- [深北莫感知规划与控制链路](#6-深北莫感知规划与控制链路)
- [本项目的适配与调优](#7-本项目的适配与调优)
- [目录结构](#8-目录结构)
- [环境与编译](#9-环境与编译)
- [地图准备](#10-地图准备)
- [启动与模式切换](#11-启动与模式切换)
- [运行检查与故障定位](#12-运行检查与故障定位)
- [哨兵决策树](#125-哨兵决策树)
- [当前边界与后续工作](#13-当前边界与后续工作)
- [参考文档与开源来源](#14-参考文档与开源来源)

## 2. 方案来源与模块分工

| 层次 | 模块 | 来源及职责 |
| --- | --- | --- |
| 导航框架 | `pb2025_sentry_nav`、`pb2025_nav_bringup` | 深北莫：组织 ROS 2 节点、Nav2、仿真 / 实车入口及命名空间 |
| 激光惯性里程计 | `point_lio` | 沿用深北莫集成的 Point-LIO 分支；原算法来自 HKU-MARS，负责局部运动估计 |
| 坐标适配 | `loam_interface` | 深北莫：把 Point-LIO 的点云和里程计转换到导航使用的 `odom` 系 |
| 车体状态输出 | `sensor_scan_generation` | 深北莫：生成车体里程计、`odom→base_footprint` TF 和传感器系点云 |
| 地形感知 | `terrain_analysis`、`terrain_analysis_ext` | 沿用深北莫集成的地形分析链路，估计地面与障碍物相对高度 |
| 导航插件 | `pb_nav2_plugins` | 深北莫：提供 `IntensityVoxelLayer`、`BackUpFreeSpace` 等插件 |
| 路径跟踪 | `pb_omni_pid_pursuit_controller` | 深北莫：面向全向底盘的前视点 PID 跟踪控制器 |
| 速度参考系 | `fake_vel_transform` | 深北莫：适配云台扫描及底盘自旋场景中的速度坐标变换 |
| 原全局定位 | `small_gicp_relocalization` | 深北莫原有组合中的先验点云配准模块，保留为可选方案 |
| 新全局定位 | Z-Localization `backend` | 东北大学 T-DT：先验子图匹配、描述子检索、因子图、状态评估与重定位 |
| 集成适配 | `zloc_bridge`、启动文件、场地参数及地图工具 | 本项目：连接现有导航接口和东北大学后端，处理 TF 兜底、自车点云和地图对齐 |
| 仿真基础设施 | `rmu_gazebo_simulator`、`rmoss_*`、机器人描述包 | 沿用上游仿真和通用组件，并包含本地修改 |

“融合”主要发生在全局定位层：保持导航前端及下游感知、控制接口，替换产生 `map→odom` 的后端。当前只运行一个 Point-LIO 前端，后端通过 ROS 话题接收它的输出。

Nav2、Point-LIO、地形分析及各插件还依赖其他开源算法和工程工作；“沿用深北莫集成”表示采用其工程组合，具体原创归属以各子包说明和许可证为准。

## 3. 整体架构与数据流

```mermaid
flowchart TD
    A[雷达点云与 IMU] --> B[Point-LIO 局部里程计]
    B --> C[loam_interface 坐标适配]
    C --> D[lidar_odometry 与 registered_scan]
    D --> E[Z-Localization 后端]
    P[三维关键帧先验地图包] --> E
    E --> F[map 到 odom 全局校正与定位状态]
    D --> G[sensor_scan_generation 车体状态]
    D --> H[cloud_self_filter 自车点云过滤]
    H --> I[terrain_analysis 与 terrain_analysis_ext]
    I --> J[IntensityVoxelLayer 代价地图]
    Q[二维栅格地图] --> J
    F --> K[Nav2 Theta Star 全局规划与行为树]
    G --> K
    J --> K
    K --> L[Omni PID Pursuit 路径跟踪]
    L --> M[速度平滑与 fake_vel_transform]
    M --> N[底盘速度指令]
```

各部分围绕以下问题协作：

1. **局部运动估计**：Point-LIO 根据雷达和 IMU 估计相对运动，提供连续里程计和配准点云。
2. **全局定位**：东北大学后端将当前扫描与先验地图匹配，约束累计漂移，并输出定位质量。
3. **环境感知**：地形分析区分局部地面和突出障碍，再生成代价地图。
4. **规划与执行**：Nav2 生成全局路径，全向控制器跟踪路径，再输出底盘可使用的速度指令。

二维地图与三维地图分别供规划和定位使用，必须表达在同一个 `map` 坐标系中。下游导航通过 TF 获取全局位姿，不直接使用三维先验地图包做路径搜索。

## 4. 坐标系与融合接口

### 4.1 坐标系职责

| 坐标系 | 含义 | 主要关系 |
| --- | --- | --- |
| `map` | 赛场全局地图坐标系 | 固定目标点、二维地图和三维先验地图共同使用 |
| `odom` | 局部里程计参考系 | 连续运动由前端估计，全局校正通过 `map→odom` 接入 |
| `lidar_odom` | Point-LIO 原始局部参考系 | 经 `loam_interface` 转换到导航 `odom` 系 |
| `base_footprint` | 车体基准坐标系 | `sensor_scan_generation` 发布 `odom→base_footprint` |
| `front_mid360` | 雷达坐标系 | 安装关系由机器人描述和外参配置给出 |
| `gimbal_yaw` | 当前导航链路使用的云台参考系 | `odometry` 表达其在 `odom` 中的状态 |
| `gimbal_yaw_fake` | 导航速度控制的虚拟参考系 | 由 `fake_vel_transform` 维护，供控制和代价地图使用 |

全局车体位置由以下关系得到：

```text
map ──全局定位校正──> odom ──局部车体状态──> base_footprint
```

雷达、底盘、云台等实际关节关系由机器人描述及相应状态发布节点提供。

### 4.2 Point-LIO 到导航的适配

`loam_interface` 订阅 `aft_mapped_to_init` 与 `cloud_registered`，根据车体和雷达的安装关系完成坐标转换，输出：

- `lidar_odometry`：`nav_msgs/msg/Odometry`，`header.frame_id=odom`、`child_frame_id=front_mid360`，描述雷达位姿。
- `registered_scan`：`sensor_msgs/msg/PointCloud2`，点坐标已经位于 `odom` 系。

`sensor_scan_generation` 同步这两个话题后，计算车体与云台参考系状态，发布 `odom→base_footprint`、`odometry`，并将点云转回雷达系输出为 `sensor_scan`。

实现见 [loam_interface.cpp](src/pb2025_sentry_nav/loam_interface/src/loam_interface.cpp) 和 [sensor_scan_generation.cpp](src/pb2025_sentry_nav/sensor_scan_generation/src/sensor_scan_generation.cpp)。

### 4.3 东北大学后端通过 legacy 接口接入

当前 [zloc_backend.yaml](src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/zloc_backend.yaml) 的关键设置如下：

```yaml
common:
  frontend: legacy
  map_frame: map
  odom_frame: odom
  sensor_frame: front_mid360
  odom_topic: /red_standard_robot1/lidar_odometry
  sync_odom_topic: /red_standard_robot1/lidar_odometry
  cloud_topic: /red_standard_robot1/registered_scan
  input_cloud_in_local_frame: false
  odom_cloud_sync:
    max_interval: 0.1
```

- `frontend: legacy`：分别接收标准里程计和点云，兼容当前 Point-LIO 链路。
- `sensor_frame` 必须对应输入里程计的 `child_frame_id`。
- `input_cloud_in_local_frame: false`：输入为 `odom` 系点云，后端据同帧位姿将其还原到传感器系。
- 同步容差为 `0.1 s`；该值是仿真配置，实车需依据传感器时间同步质量重新评估。

用 `T_A_B` 表示将 B 系坐标变换到 A 系，融合关系为：

```text
T_map_odom = T_map_sensor × inverse(T_odom_sensor)
T_map_body = T_map_odom × T_odom_body
```

前端提供 `T_odom_sensor`，后端通过先验图估计 `T_map_sensor`，再求出全局校正。前端局部里程计不会因每次地图匹配而被直接重写。

### 4.4 TF 来源与命名空间

`use_zloc:=True` 时，[localization_launch.py](src/pb2025_sentry_nav/pb2025_nav_bringup/launch/localization_launch.py) 关闭 small_gicp 和原静态 `map→odom`，启动东北大学后端及 TF 兜底节点。同时配置关闭 `output.legacy` 兼容输出，避免额外发布 `map→base_footprint`，与既有 TF 链冲突。

默认机器人命名空间为 `/red_standard_robot1`。启动组会将 `/tf`、`/tf_static` 重映射到机器人命名空间；手动运行 TF 工具时也要使用相同映射。

后端输入话题在当前 YAML 中使用绝对路径。修改 `namespace` 时，需要同时修改后端话题配置；仅修改启动参数不会自动重写这些路径。多机器人部署还需核对全局输出话题和 TF 隔离。

## 5. 东北大学定位后端

### 5.1 从配准模块扩展到定位系统

| 能力 | 原 small_gicp 组合 | 当前接入的 Z-Localization 后端 |
| --- | --- | --- |
| 正常跟踪 | 当前点云与先验 PCD 做 GICP 配准 | 根据预测位姿选择先验局部子图，进行点到面配准 |
| 初始化 | 配置初值、上一结果或人工位姿提示 | 支持出生点提示、描述子检索及几何验证 |
| 全局候选搜索 | 原集成主要依赖局部配准初值 | Scan Context 候选检索与重定位验证 |
| 观测验收 | 主要依赖配准收敛结果 | 检查支持率、空间覆盖、残差、可观测性和统计一致性 |
| 时间约束 | 主要由前端和上一配准结果提供 | GTSAM 因子图融合里程计、地图观测等约束 |
| 质量输出 | 主要输出全局变换 | 输出状态、可信标记、车体位姿和协方差等信息 |

以上比较针对本仓库集成方式，不能推广为所有 GICP 定位系统的能力差异。

### 5.2 子图、描述子与因子图

正常跟踪时，后端根据预测位置取附近关键帧组成目标子图，累计近期点云作为源扫描。当前覆盖参数为：

```yaml
tracking:
  target_radius: 12.0
  target_keyframes: 16
  source:
    max_time: 0.3
```

初始化与恢复时，Scan Context 根据扫描的空间分布召回候选位置，再通过配准验证。当前配置使用 Scan Context；上游支持的其他描述子并不代表本项目已逐一验证。

后端通过 GTSAM/iSAM2 融合轨迹约束，并用 NIS（归一化创新平方）和卡方检验评估观测与预测的一致性。对于长走廊等弱约束场景，还会分析不同方向的可观测性，避免把缺乏几何支撑的方向当作高精度观测。

### 5.3 状态机与冻结输出

| 状态 | 含义 | `pose_trusted` |
| --- | --- | --- |
| `INITIALIZING` | 等待建立初始全局位置 | `false` |
| `NORMAL` | 正常定位 | `true` |
| `OBS_DEGRADED` | 观测与预测出现冲突，暂时继续信任位姿 | `true` |
| `SUSPECT` | 定位可疑，尝试恢复 | `false` |
| `LOST` | 定位丢失，等待或尝试重定位 | `false` |

状态通过 `/red_standard_robot1/backend_node/localization_state` 发布，类型为 `std_msgs/msg/String`，采用分号分隔的 `key=value` 字段，例如：

```text
status=NORMAL;pose_trusted=true;tf_frozen=false;tf_published=true;...
```

**当前代码中，不可信状态不等于停止发布 TF。** 已有可信位姿时，后端会冻结最后可信的全局传感器位姿，并根据新的局部里程计计算对应的 `map→odom`，满足时间与代次条件时仍可发布 TF。尚无可用全局位姿时则不能提供该输出。

冻结全局位姿和保持 `map→odom` 数值不变是两种不同操作。实现以 [pose_output.cpp](src/z-localization/src/backend/src/pose_output.cpp) 与 [publisher_state.cpp](src/z-localization/src/backend/apps/publisher_state.cpp) 为准，部分旧说明中“进入 SUSPECT/LOST 就不发 TF”的描述已不准确。

### 5.4 当前启用范围

当前导航入口以 `mode=localization` 启动后端，使用先验地图定位。配置中 `uwb.enabled: false`，没有接入 UWB。上游的 ZLIO 协调重置、完整建图入口等能力，也不能直接视为当前 Point-LIO 组合已完成的功能。

## 6. 深北莫感知、规划与控制链路

### 6.1 地形分析与障碍物代价

`registered_scan` 经自车点云过滤后进入 `terrain_analysis` 和 `terrain_analysis_ext`。地形分析根据局部地面估计点的相对高度，将结果写入点云 `intensity` 字段，供 `IntensityVoxelLayer` 筛选障碍物。

这里的 intensity 用于表达地形相对高度，不能按原始雷达反射强度解释。当前代价层配置的 intensity 筛选范围为 `0.1～2.0`，用于提取相应相对高度的障碍点；坡面可通行性还取决于地面估计、车高及高度范围等参数。

当前仿真参数包括：

| 参数 | 当前值 | 用途 |
| --- | --- | --- |
| 局部代价地图参考系 | `odom` | 随车滚动的局部障碍表示 |
| 全局代价地图参考系 | `map` | 融合静态地图与地形障碍 |
| 地图分辨率 | `0.05 m` | 代价地图栅格尺寸 |
| 局部地图大小 | `5 × 5 m` | 局部障碍处理范围 |
| 局部 / 全局更新频率 | `10 / 5 Hz` | 代价地图更新频率 |
| `robot_radius` | `0.285 m` | 当前采用的圆形碰撞模型参数 |
| `inflation_radius` | `0.5 m` | 障碍附近的膨胀代价范围 |

圆形半径参数不代表已覆盖车体所有外缘。更换模型或验证窄通道时，需要按实际轮廓重新检查 footprint 与碰撞余量。

### 6.2 全局规划与恢复

当前 `GridBased` 规划器实际使用 `nav2_theta_star_planner/ThetaStarPlanner`。Theta* 在栅格搜索中利用视线连接减少折线，结合代价地图选择路径。

单目标行为树按 `3 Hz` 请求重新规划；规划或跟踪失败时，可以清除对应代价地图，并通过恢复分支执行清图和后退。当前后退插件配置见参数文件，行为触发顺序见 [单目标行为树](src/pb2025_sentry_nav/pb2025_nav_bringup/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml)。

### 6.3 全向底盘跟踪与速度变换

`pb_omni_pid_pursuit_controller` 根据路径前视点误差计算平移速度，支持全向底盘横移。当前控制频率为 `20 Hz`，平移 PID 为 `4.2 / 0.1 / 0.3`，前视距离随速度调整，并约束在 `0.5～1.0 m` 范围。

当前 `enable_rotation: false`、`use_rotate_to_heading: false`，控制器不主动要求车体朝向路径方向。目标位置容差为 `0.7 m`，航向容差为 `6.28 rad`；这是当前导航参数，不能据此宣称具备厘米级终点停靠精度。

控制输出经过速度平滑和 `fake_vel_transform`。后者维护虚拟速度参考系，把导航指令转换到实际控制参考系，并支持叠加自旋速度。当前仿真 `init_spin_speed: 0.0`，避免没有实际自旋反馈时持续附加旋转指令。

完整参数见 [仿真 nav2_params.yaml](src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml)。

## 7. 本项目的适配与调优

### 7.1 倾斜雷达与重力方向

当前仿真配置按雷达约 `−15°` 横滚安装处理。Point-LIO 的重力参考设置为：

```yaml
gravity: [0.0, 2.5390148, -9.4757324]
gravity_init: [0.0, 2.5390148, -9.4757324]
```

该设置结合 `loam_interface` 的安装坐标转换，使水平机器人对应水平的导航参考系。后端同时使用 `body.rotation`、`body.offset` 将传感器位姿转换为车体位姿。这些值来自当前机器人描述的理论安装关系，实车需要重新标定。

地形点云已位于 `odom` 系，代价地图观测源也设置为 `sensor_frame: odom`，避免再次按倾斜雷达系变换点云。

### 7.2 二维 / 三维地图与对称场地

当前 RMUC 2026 配置记录的世界系到地图系水平平移为 `(+10.40, −0.05) m`。据此设置出生点提示：

```yaml
startup_hint:
  enabled: true
  force_until_matched: true
  x: 0.30
  y: -0.05
  z: 0.512
  yaw_deg: 0.0
```

该提示描述传感器初始位姿，其中 `z=0.512 m` 是当前配置使用的雷达高度。场地具有对称结构，描述子可能找到几何相似的镜像区域；出生点提示用于约束初始化，`suspect_search_radius: 10.0` 则限制可疑状态下的局部恢复搜索。

这些值属于当前场地和出生位置。换场地、出生点、模型或雷达安装时，必须重新核对，不能沿用为通用参数。

### 7.3 仿真配准参数

| 参数 | 当前值 | 作用 |
| --- | --- | --- |
| `prior_map.voxel_resolution` | `0.15 m` | 先验地图体素参数 |
| `registration.voxel_resolution` | `0.20 m` | 配准体素参数，避免过粗体素损失平面结构 |
| `registration.min_correspondence_ratio` | `0.3` | 最低对应点支持比例 |
| `registration.min_coverage_sectors` | `3` | 最低空间覆盖扇区数 |
| `registration.max_iterations` | `32` | 配准最大迭代次数 |
| `registration.measurement_translation_std_floor` | `0.03 m` | 配准测量平移噪声下限 |
| `registration.measurement_rotation_std_floor_deg` | `0.5°` | 配准测量旋转噪声下限 |

这些参数针对现有仿真扫描和合成先验图调试，不能直接代表实车最优配置。使用实测地图后，应重新评估观测质量门槛，配置注释建议先参考上游支持率 / 覆盖门槛 `0.5 / 6`。

### 7.4 自车点云剔除

[cloud_self_filter.py](src/zloc_bridge/scripts/cloud_self_filter.py) 读取 `registered_scan` 与 `lidar_odometry`，按输入里程计位置的水平距离过滤 `0.34 m` 内的点，输出 `registered_scan_filtered`，供两路地形分析使用。

它用于减少车身围板形成的随车障碍点，属于近距离几何过滤。当前代码以雷达里程计位置作为圆心，未按完整车体轮廓建模；修改传感器偏置或车身尺寸时需要重查过滤范围。

### 7.5 TF 兜底

[map_odom_fallback.py](src/zloc_bridge/scripts/map_odom_fallback.py) 根据后端状态中的 `tf_published` 与状态新鲜度决定是否接管：

- 后端正常发布时停止兜底，并缓存收到的变换。
- 后端持续未发布时，以 `20 Hz` 重发缓存的 `map→odom`。
- 从未缓存变换时，以单位变换兜底。
- 默认状态超时 `2.0 s`、接管去抖 `0.6 s`、交还去抖 `0.3 s`。

该节点用于保持 TF 链可用，**不提供新的全局定位观测**。重发缓存变换与后端冻结全局传感器位姿的语义不同；上层仍应检查 `pose_trusted`，不能把 TF 存在作为定位可信的判据。

## 8. 目录结构

```text
2027_VANGUARD_NAV/
├── src/
│   ├── pb2025_sentry_nav/          # 导航、Point-LIO、地形感知、Nav2 插件
│   │   └── pb2025_nav_bringup/
│   │       ├── launch/             # 仿真、实车、定位与导航启动文件
│   │       ├── config/             # Nav2 与后端场景配置
│   │       ├── behavior_trees/     # 单目标 / 多目标行为树
│   │       ├── map/                # 二维地图及 YAML
│   │       └── pcd/                # 先验点云与地图包目录
│   ├── z-localization/             # 东北大学定位项目的本地保留部分
│   │   ├── config/backend.yaml     # 后端基础参数
│   │   └── src/
│   │       ├── backend/            # 定位后端与离线地图工具
│   │       ├── localization_interfaces/
│   │       └── livox_ros_driver2/   # 已用 COLCON_IGNORE 忽略，避免重名
│   ├── zloc_bridge/                # TF 兜底、自车点云过滤与诊断工具
│   ├── sentry_decision/            # YAML 决策树、Nav2 目标管理与最终速度门控
│   ├── sentry_decision_interfaces/ # 标准比赛输入和决策输出消息
│   ├── pb2025_robot_description/   # 机器人描述
│   ├── rmu_gazebo_simulator/       # 场地、生成机器人及仿真启动
│   ├── rmoss_core/                 # RoboMaster 通用组件
│   ├── rmoss_gazebo/               # 仿真插件与桥接
│   ├── rmoss_gz_resources/         # 模型资源
│   ├── rmoss_interfaces/           # 消息与服务
│   ├── chassis_cmd_world/          # 世界参考系底盘速度测试工具
│   └── sdformat_tools/             # SDF 工具
├── docs/                           # 分析、集成及历史调试记录
├── .deps/deb/                      # 本地依赖安装包
├── docs/                           # 场地资料与说明
├── start.sh                        # 历史命令笔记，含旧路径和过期片段
└── stop_all.sh                     # 按范围清理导航 / 仿真进程
```

仓库不包含 `build/`、`install/`、`log/` 和录包等运行产物。部分地图元数据已跟踪，但大型点云与关键帧点云未完整随仓库提供。

## 9. 环境与编译

### 9.1 依赖

- Ubuntu 22.04、ROS 2 Humble。
- 与仓库仿真包匹配的 Gazebo / ros_gz 环境。
- Navigation2、SLAM Toolbox、PCL、Eigen，以及各子包声明的 ROS 依赖。
- Z-Localization 后端需要 GTSAM `4.2.x`，以及 yaml-cpp、nanoflann、TBB 等依赖。
- 编译 small_gicp 方案时，还需准备 [small_gicp 上游库](https://github.com/koide3/small_gicp)，方法见 [深北莫构建说明](src/pb2025_sentry_nav/README.md)。

`.deps/deb/` 中提供了适用于 Jammy / amd64 的 GTSAM 4.2 deb，可在匹配的系统上使用；其他架构应准备对应版本。旧文档中的 `/home/l/ros_ws` 和解包库路径属于原开发环境，需要替换为本机实际路径。

### 9.2 编译工作空间

在本仓库根目录执行；若克隆位置不同，先进入实际目录：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

检查 rosdep 的失败项并补齐依赖后再编译。上游 C++ 库或本地手动安装依赖不一定由 rosdep 自动完成。

构建后可检查关键包是否可见：

```bash
ros2 pkg prefix pb2025_nav_bringup
ros2 pkg prefix point_lio
ros2 pkg prefix backend
ros2 pkg prefix localization_interfaces
ros2 pkg prefix zloc_bridge
```

`z-localization` 自带的 Livox 驱动已被忽略，实际使用导航侧驱动，避免同名包冲突。不要直接删除该 `COLCON_IGNORE`。

## 10. 地图准备

### 10.1 两类地图的用途

| 地图资产 | 用途 | 当前注意事项 |
| --- | --- | --- |
| 二维 `.yaml` + `.pgm` | Nav2 静态地图 | RMUC 2026 配置分辨率为 `0.05 m`，原点为 `[-3.6, -7.6, 0]` |
| 三维关键帧地图包 | Z-Localization 先验定位 | 须包含关键帧索引、各关键帧点云与匹配的描述子 |
| 单张先验 `.pcd` | small_gicp 等旧组合 | 与后端地图包不是同一种输入资产 |

当前 `pcd/simulation/rmuc_2026_bundle/` 只包含 `keyframes.txt` 和 `sc_descriptors.bin`，缺少 `clouds/` 关键帧点云。**现有目录存在不等于地图完整，须恢复完整地图包或重新生成后再启动定位。**

典型 Scan Context 地图包结构为：

```text
rmuc_2026_bundle/
├── keyframes.txt
├── clouds/                 # 与关键帧索引对应的局部点云，必须补齐
├── sc_descriptors.bin
└── map.pcd                 # 可选的全局显示点云
```

### 10.2 地图制作与坐标对齐

可从 Point-LIO 建图结果、实测并清理的点云或场地几何采样得到全局 PCD，再完成：

1. 清理动态残影与噪声，核对地面高度。
2. 将三维点云对齐到二维栅格地图的 `map` 系。
3. 使用后端 `build_pcd_map_bundle` 生成关键帧子图及描述子。
4. 核对地图包覆盖范围、采样姿态和描述子配置。

工具使用见 [东北大学地图流程](src/z-localization/README.md) 和 [后端参数说明](src/z-localization/src/backend/docs/parameters.md)。其中引用 ZLIO / bringup 的建图命令需要完整上游前端，本仓库应使用现有 Point-LIO 获取点云，再按离线工具流程处理。

当前运行配置的 `common.scan_context.lidar_height` 为 `0.5`，生成地图包时的 Scan Context 参数须与运行参数一致。历史文档中的其他高度和范围只是特定示例。

若将新增地图放入包目录并依赖 install 空间访问，需要重新安装资源：

```bash
colcon build --packages-select pb2025_nav_bringup --symlink-install
source install/setup.bash
```

`--symlink-install` 不保证构建后新增文件自动出现在安装目录；也可通过 `zloc_prior_map` 直接指定完整地图包的绝对路径。

## 11. 启动与模式切换

### 11.1 融合模式：Point-LIO + 东北大学后端

先补齐上一节要求的地图。以下两个终端均从仓库根目录执行。

终端 1，加载环境并启动仿真：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
```

场地由 [gz_world.yaml](src/rmu_gazebo_simulator/rmu_gazebo_simulator/config/gz_world.yaml) 选择，当前为 `rmuc_2026`。导航入口的 `world` 参数只选择导航地图等资源，不会自动切换已启动的 Gazebo 场地。

终端 2，待仿真开始输出传感器数据后启动导航：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2026 \
  slam:=False \
  use_zloc:=True \
  zloc_config:="$PWD/src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/zloc_backend.yaml" \
  zloc_prior_map:="$PWD/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/simulation/rmuc_2026_bundle"
```

这里显式使用源码配置路径，便于相对 `extends` 找到 `z-localization/config/backend.yaml`。若地图包放在其他位置，修改 `zloc_prior_map`。

在 RViz 核对机器人、实时点云与地图贴合后，再下发导航目标。定位诊断也应确认 `pose_trusted=true`。

### 11.2 模式选择

以下为仿真顶层入口在 `slam:=False` 时的组合：

| `use_zloc` | `use_relocalization` | 定位来源 |
| --- | --- | --- |
| `True` | 任意 | Point-LIO + Z-Localization，附带 TF 兜底；关闭 small_gicp 与原静态变换 |
| `False` | `True` | Point-LIO + small_gicp，当前需使用非组合模式 |
| `False` | `False` | Point-LIO + 静态单位 `map→odom`，没有先验地图全局纠偏 |

仿真顶层两个开关默认均为 `False`。因此省略 `use_zloc` 并不会自动切回 small_gicp。

切回 small_gicp 时，需要准备单张先验 PCD，并显式使用非组合模式，因为当前启动文件只在非组合分支中创建 small_gicp 节点：

```bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2026 slam:=False \
  use_zloc:=False use_relocalization:=True use_composition:=False \
  prior_pcd_file:="$PWD/src/pb2025_sentry_nav/pb2025_nav_bringup/pcd/simulation/rmuc_2026.pcd"
```

上面的 PCD 路径需替换为已准备好的实际文件。仿真参数文件中的 small_gicp 参数块目前被注释，启用前应检查并配置匹配的初值和场地参数。

只验证局部里程计和导航接口时，可使用静态全局变换模式：

```bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
  world:=rmuc_2026 slam:=False \
  use_zloc:=False use_relocalization:=False
```

该模式把 `map` 与 `odom` 设为重合，起点必须与地图定义一致，且运动中没有先验图纠漂。

`slam:=True` 时启动另一条建图分支，不会进入本文的 Z-Localization 定位分支。不能用 `slam:=True use_zloc:=True` 表示东北大学后端建图。

### 11.3 关键启动参数

| 参数 | 仿真顶层默认值 | 说明 |
| --- | --- | --- |
| `namespace` | `red_standard_robot1` | 机器人命名空间；后端绝对输入话题需同步修改 |
| `world` | `rmuc_2025` | 导航地图资源名；本文显式使用 `rmuc_2026` 以匹配当前仿真场地 |
| `slam` | `False` | 是否选择建图分支 |
| `use_zloc` | `False` | 是否启用东北大学定位后端 |
| `use_relocalization` | `False` | 未启用 zloc 时是否选择 small_gicp |
| `use_composition` | `True` | 是否采用 Nav2 组件容器 |
| `use_sim_time` | `True` | 使用仿真时间 |
| `zloc_config` | `config/simulation/zloc_backend.yaml`（包内） | 后端场景配置，示例显式传入源码绝对路径 |
| `zloc_prior_map` | `pcd/simulation/rmuc_2026_bundle`（包内） | 后端地图包，默认值不随 `world` 自动变化 |
| `map` | 根据 `world` 选择的二维地图 YAML | Nav2 静态地图 |
| `prior_pcd_file` | 根据 `world` 选择的单张 PCD | 旧定位组合使用，与 `zloc_prior_map` 不同 |

切换方案前应停止原导航进程，避免旧定位节点和新节点同时广播 TF。正常退出后如有残留，可使用 `./stop_all.sh nav` 清理导航相关进程；该脚本按进程模式匹配，不适合在共享多个导航会话时直接使用。

## 12. 运行检查与故障定位

### 12.1 检查数据与定位状态

```bash
ros2 node list
ros2 topic hz /red_standard_robot1/velodyne_points
ros2 topic hz /red_standard_robot1/lidar_odometry
ros2 topic hz /red_standard_robot1/registered_scan
ros2 topic echo /red_standard_robot1/backend_node/localization_state --once
```

融合模式应能看到 Point-LIO、`backend_node` 和 `map_odom_fallback`，而不应同时启动 small_gicp。组合模式下部分导航节点运行于 `/red_standard_robot1/nav2_container` 中，可进一步检查：

```bash
ros2 component list /red_standard_robot1/nav2_container
```

定位状态需结合 `status`、`pose_trusted` 与点云贴合情况判断。`tf_published` 描述某次状态发布对应的 TF 行为，不能单独替代定位可信标记。

### 12.2 检查 TF 与点云

TF 工具须使用机器人相同的话题映射：

```bash
ros2 run tf2_ros tf2_echo map base_footprint --ros-args \
  -r /tf:=/red_standard_robot1/tf \
  -r /tf_static:=/red_standard_robot1/tf_static
```

在 RViz 中检查二维地图、车体姿态、地形代价图及实时 map 系点云 `/localization/lio_world_cloud`。后者在当前配置中启用，但初始化或不可信状态下不发布，暂时看不到时先检查定位状态。

### 12.3 常见问题

| 现象 | 优先检查 |
| --- | --- |
| `Prior map does not exist` 或地图加载失败 | `zloc_prior_map` 路径，以及 `clouds/`、索引和描述子是否完整 |
| 后端长期 `INITIALIZING` | 雷达 / IMU、前端输出、同步时间、地图支持率、出生点提示 |
| 车和点云出现在对称半场 | 场地对称歧义、启动提示和地图坐标定义 |
| 车体或代价地图倾斜 | 雷达安装角、重力配置、外参及点云参考系是否一致 |
| 车周围总有一圈障碍 | 自车点云过滤是否运行，过滤半径与模型是否匹配 |
| 收到目标后持续自转 | `init_spin_speed`、`cmd_spin` 来源及速度参考系 |
| TF 可查但定位不可信 | 查看 `pose_trusted`，区分后端冻结输出和缓存 TF 兜底 |
| 容器存在但缺少导航节点 | 容器组件是否加载、旧进程是否占用名称、依赖是否完整 |
| 切回 small_gicp 后没有配准 | 同时检查 `use_relocalization:=True`、`use_composition:=False` 和单张 PCD |
| 修改命名空间后后端无输入 | 后端 YAML 中绝对话题仍指向原机器人 |
| 更换场地后无法定位 | 二维地图、三维包、Gazebo 场地、出生提示和外参需共同匹配 |

桥接包还提供 `grab_scan.py`、`inspect_map_bundle.py` 和 `zloc_pose_check.py` 等诊断工具；具体使用见集成文档。`fake_lio_publisher.py` 是离线注入工具，不是正式运行中的传感器来源。

### 12.5 哨兵决策树

当前已替换为 **2027 北侧过洞、红方前哨白线巡逻、发现敌人停车及 Gazebo 仿真射击、返回出生点模拟补给** 的行为树，旧 2026 决策脚本已移出活动工程。

本仓库已具备独立运行的 2027 过洞链路，入口：

```bash
cd /home/c/VANGUARD/2027_VANGUARD_NAV
source install/setup.bash
ros2 launch sentry_decision mpc_simulation.launch.py robot_profile:=low_profile_test
```

详细策略、点位、真值敌人演示、补给测试及车高限制见 [决策包 README](src/sentry_decision/README.md)。默认示例车高于真实洞口。2026-12-02 已使用 `low_profile_test` 完成出生点、北侧双向过洞、前哨 3 轮巡逻、低血量返程补给及恢复重启的可视化仿真复测；使用真值定位，未验证实车或敌人射击。

## 13. 当前边界与后续工作

1. **当前未保留 ZLIO 前端。** `docs/ZLIO_FRONTEND_SWITCH.md` 等记录包含历史实现和实验，不能直接照用其中的 `use_zlio` 或 `frontend` 启动命令。
2. **实车顶层入口尚未透传 `use_zloc`。** `rm_navigation_reality_launch.py` 当前仍主要组织原导航链路。实车接入需补齐参数、传感器时间同步、外参及实测地图验证。
3. **定位质量联动需使用决策集成入口。** 新增决策节点及速度门控已接入 `pose_trusted`，原导航入口和旧脚本不自动获得该能力；门控自身失效仍需下位机超时停车保障。TF 连通只说明接口可用。
4. **Point-LIO 的协调重置未完成对接。** 上游面向 ZLIO 的会话与重置服务不能直接假设适用于当前组合。
5. **地图资产不完整。** 当前克隆不能仅凭已有地图包元数据完成先验定位，须补齐关键帧点云。
6. **比赛输入和下位机协议需联调。** 新决策包提供标准消息与可选旧串口适配器；外部 `rm_serial_driver_nav_msgs` 不随本仓库提供。所用前哨的阵营、`mode=2` 含义、点位和阈值需实车确认。
7. **性能记录有测试条件限制。** `docs/` 中部分精度和耗时来自合成扫描、静止场景或历史运行，不能作为实车比赛中的稳定精度承诺。新决策包已完成编译、核心测试、ROS 接口验证，以及低矮模型的完整 Gazebo 单车路线复测；实车与敌人射击仍未验收。

后续应优先完成完整地图部署、实车入口与标定、比赛与下位机协议联调，再用统一录包评估漂移、重定位成功率、控制误差和计算开销。

## 14. 参考文档与开源来源

### 14.1 当前实现入口

- [哨兵决策树配置与使用](src/sentry_decision/README.md)
- [定位启动与方案选择](src/pb2025_sentry_nav/pb2025_nav_bringup/launch/localization_launch.py)
- [仿真顶层启动](src/pb2025_sentry_nav/pb2025_nav_bringup/launch/rm_navigation_simulation_launch.py)
- [导航节点组织](src/pb2025_sentry_nav/pb2025_nav_bringup/launch/navigation_launch.py)
- [后端场景参数](src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/zloc_backend.yaml)
- [Nav2、地形与前端参数](src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/nav2_params.yaml)
- [东北大学后端接口与工具](src/z-localization/src/backend/README.md)

### 14.2 分析与历史记录

- [定位集成分析](docs/LOCALIZATION_INTEGRATION_ANALYSIS.md)
- [定位替换方案比较](docs/LOCALIZATION_REPLACEMENT_OPTIONS.md)
- [Z-Localization 后端集成交接](docs/ZLOC_INTEGRATION_HANDOFF.md)
- [后端使用及 small_gicp 对比](docs/ZLOC_USAGE_AND_COMPARISON.md)
- [Point-LIO 与 ZLIO 前端评估](docs/POINT_LIO_VS_ZLIO.md)
- [ZLIO 前端切换历史记录](docs/ZLIO_FRONTEND_SWITCH.md)
- [窄通道精度分析](docs/NARROW_PASSAGE_ACCURACY.md)

历史记录保留了方案演进、调试参数与原环境路径；若与本文和当前源码冲突，以现有实现为准。

### 14.3 致谢与许可证

- [深圳北理莫斯科大学北极熊战队 pb2025_sentry_nav](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav)
- [深北莫 RoboMaster 仿真项目](https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator)
- [东北大学 T-DT Z-Localization 项目说明](src/z-localization/README.md)
- [HKU-MARS Point-LIO](https://github.com/hku-mars/Point-LIO)
- [Navigation2](https://github.com/ros-navigation/navigation2)
- [small_gicp](https://github.com/koide3/small_gicp)、[GTSAM](https://github.com/borglab/gtsam) 及各子包列出的依赖项目。

本仓库整合了多个开源项目，并包含本地修改。深北莫导航主体及 `zloc_bridge` 等包声明 Apache-2.0，Z-Localization 后端声明 GPL-2.0-only，Point-LIO 等子包另有各自许可证。请保留各来源的许可证和版权说明，分发时按实际组件及组合方式履行对应义务。
