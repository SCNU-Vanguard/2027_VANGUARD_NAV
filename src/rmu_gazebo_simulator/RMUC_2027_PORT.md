# RMUC 2027 本地移植

当前默认使用优化运行网格，约 178 万显示面；全细节原始网格保留用于几何核对。
X=3..25 m、Z≤0.8 m 的主要行驶地形保持原 CAD 三角面，其余区域采用误差检查和原面补回。
原 PGM/PCD 不变。性能与验证详见 `/home/c/ros_ws/log/FIELD_PERFORMANCE_OPTIMIZATION.md`；下文的 707 万面为完整参考版本。

一键启动 Gazebo、机器人、Nav2 和 RViz2：

```bash
cd /home/c/VANGUARD/2027_VANGUARD_NAV
source /opt/ros/humble/setup.bash
source install/setup.bash
export IGN_IP=127.0.0.1
ros2 launch sentry_decision mpc_simulation.launch.py robot_profile:=low_profile_test navigation_mode:=manual
```

以下为移植初期的独立 PID 启动方式；当前 MPC 过洞验证使用上面的统一入口：

```bash
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py world:=rmuc_2027 gz_extra_args:=-r
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=rmuc_2027
```

旧地图仍可通过两个启动命令的同名 `world` 参数选择。2027 导航默认不自旋；需要时发布 `/red_standard_robot1/cmd_spin`（`example_interfaces/msg/Float32`）。

资源来自 https://github.com/diaofenyuan/RMUC_2027map_unity ，提交 `f55769a94578362f84e7cd25fe0b3f5fc5e11a8a`，几何 SHA-256：`794d1736e76f3092f08aa268097fc1cfa3e39cd4d6a034b86b19f72229681076`。

- 采用上游 PLY 的 Field 米制坐标（X/Y 保持、Z 向上），无需 Unity 换基。名义比赛区 28 × 15 m。
- 全场保留原 CAD 的 7,069,063 个非退化三角面、39 种材质，不再进行 1 cm 顶点合并和强制减面。两侧的凸台、洞口、坡道、起伏路面都使用源模型几何。旧 OBJ/MTL 是历史中间文件，运行时使用 `cad_*.stl`。
- 碰撞保留 7,062,586 个原始三角面，仅过滤所有顶点都距解析地面不足 1 mm 的面；两块实体斜板保持中线 Z=0、双侧 1.5° 倾斜。碰撞按 2 m 网格分为 112 个空间块，只重新分组，不移动顶点或裁切三角面。
- 栅格 560 × 300、0.05 m、原点 (0,0)，由 CAD 表面采样生成；平缓地面/坡道可行驶，突变台阶和车体高度障碍标为占用。二维图不能表达隧道多层关系，复杂地形仍依赖实时地形层。
- 点云 532,456 点，5 cm 体素采样，已在 map 坐标系。2027 的 GICP 使用 5 mm / 0.2° 收敛阈值匹配简化 CAD 分辨率；偶发单次不收敛时保留上次变换。2027 参数通过 `prior_pcd_frame: map` 避免旧雷达系点云转换；旧地图默认保持 `lidar_odom`。
- 机器人出生点 (3,2)，定位初值与地面坡度一致。2027 使用独立低速导航及底盘积分参数；保留原有传感器、地形分析、云台、裁判系统和旧场地入口。
- 修复灯条插件删除/重建视觉对象引发的 Fortress 渲染崩溃；补齐裁判脚本 shebang；初始化速度转换角度；Fortress 时钟桥使用 ignition.msgs.Clock；RViz 使用仿真时间和临时资源覆盖解决 Mesa sampler 绑定问题，不修改系统 ROS 文件。
- CAD 正反面法向均用于导航栅格的地面/台阶判断。机器人不能爬直立台阶，目标应选择可达区域；静态地图、碰撞与实时地形层共同约束路径。

## 本机验证

- Release 编译通过，SDF 与 Python/YAML 语法检查通过。
- 地图服务加载 560×300 栅格；Gazebo 激光、IMU、1920×1080 相机、registered_scan 和 odometry 连续输出，Nav2 生命周期全部激活。
- 从 (3,2) 依次导航到 (3,3)、(2,3)、(3,2)，三个 NavigateToPose 均返回 SUCCEEDED。第一段真实终点约 (2.97,2.87)，在 0.15 m 目标容差内。验证日志保存在工作区 log/rmuc2027_nav_final_*.log。
- 验证覆盖出生区域平地往返；未逐条验证全场坡道、隧道与动态避障，不将地图移植等同于全场实车验收。

重新生成模型资源：安装 numpy，在下载完整上游 LFS PLY 后运行（默认保留现有 PGM/PCD）：

```bash
python3 src/rmu_gazebo_simulator/tools/import_rmuc2027.py --source /path/to/RMUC_2027map_unity
```

只有显式传入 `--regenerate-navigation` 才会重新生成 PGM/PCD，届时还需 scipy、Pillow；当前场地修复没有使用此参数。

编译：

```bash
colcon build --symlink-install --packages-select rmoss_gz_plugins rmu_gazebo_simulator fake_vel_transform small_gicp_relocalization pb2025_nav_bringup --cmake-args -DCMAKE_BUILD_TYPE=Release -DFETCHCONTENT_UPDATES_DISCONNECTED=ON
```

上游资产来源和许可边界保留在模型目录的 `UPSTREAM_README.md`；其 `map_ready=false` 属性保持不变。本地仿真地图不作为实车标定真值。

## 全场双侧几何恢复（2026-11-27）

旧顶点合并和减面会丢失低矮凸台、删除洞顶并扭曲坡面。此前的洞口/出洞路面局部补丁现由全场原始几何取代，重新导入也使用完整几何。

逐材质、逐三角面核对显示与碰撞资源，以及 112 个碰撞块的完整性，顶点误差为 0；原 PGM 的 SHA-256 保持 `48da965625b840853e319e16c7a373b8676c8816512697d24932ce704c5fcb2c`。Gazebo 加载、实际相机渲染和 MPC 出生区三点往返通过。全细节版本的内存与运行开销比旧简化模型大，空场实时率不能代表带机器人与传感器时的速度。

原始洞口中心净高约 25 cm，当前示例机器人过高，专用通道放行保持禁用。实际龟哨模型接入后再验收过洞；此前缺洞顶网格的 6/6 结果不能代表真实洞口通行。本轮短程测试也不代表坡道和隧道全场通行验收。

详细结果：`/home/c/ros_ws/log/FIELD_GEOMETRY_REPAIR.md`。
