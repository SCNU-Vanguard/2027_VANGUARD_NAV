#include "ros2_libxr/ros2libxr.hpp"

#include <geometry_msgs/msg/transform_stamped.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <string>
#include <system_error>
#include <vector>

namespace rm_serial_driver
{

RMSerialDriver::RMSerialDriver(const rclcpp::NodeOptions & options)
: Node("rm_serial_driver", options)
{
  // ---- 串口选择：serial_device 非空时按路径打开，否则按 VID/PID(+控制接口名) 查找 ----
  serial_device_ = this->declare_parameter<std::string>("serial_device", "");
  serial_vid_ = this->declare_parameter<std::string>("serial_vid", "1D50");
  serial_pid_ = this->declare_parameter<std::string>("serial_pid", "6199");
  serial_interface_ = this->declare_parameter<std::string>("serial_interface", "");
  // 板子换过序列号 / 换过 USB 口时，写死的 by-id 路径会永久失效；用产品名片段在本机
  // 重新找同族设备，避免「明明插着却一直 Cannot find UART device」。
  serial_id_hint_ = this->declare_parameter<std::string>("serial_id_hint", "QDU-Future_MainCtrl");
  // 共享话题挂在第二个 CDC（usb_otg_hs_cdc2），by-id 名里是 -if02
  serial_if_suffix_ = this->declare_parameter<std::string>("serial_if_suffix", "-if02");
  // 等串口多久后打一次带排查步骤的告警；<=0 表示一直安静重试（节点不会卡住）
  serial_wait_timeout_sec_ = this->declare_parameter<double>("serial_wait_timeout_sec", 15.0);
  baudrate_ = this->declare_parameter<int>("baudrate", 115200);

  // 云台 TF / joint_states 的发布频率。云台转得比底盘快，单独给一个更高的频率，
  // 否则导航 base 帧（gimbal_yaw）会明显滞后。
  gimbal_pub_rate_hz_ = this->declare_parameter<double>("gimbal_pub_rate_hz", 50.0);

  // ---- chassis_data 周期刷新：仅在 /cmd_vel 新鲜时重复下发 ----
  tx_rate_hz_ = this->declare_parameter<double>("tx_rate_hz", 20.0);
  cmd_vel_timeout_ = this->declare_parameter<double>("cmd_vel_timeout", 0.25);

  // ---- /cmd_vel → chassis_data 的轴向与符号 ----
  // vx = linear.x，vy = vy_sign * linear.y，w = w_sign * angular.z。
  // 默认 vy_sign = -1，与 auto_aim_debug 里的 (vx, -vy) 一致。
  tx_cfg_.vy_sign = this->declare_parameter<double>("vy_sign", -1.0);
  tx_cfg_.w_sign = this->declare_parameter<double>("w_sign", 1.0);

  // ---- gimbal_quat → 云台关节角 ----
  angle_cfg_.yaw_sign = this->declare_parameter<double>("yaw_sign", 1.0);
  angle_cfg_.pitch_sign = this->declare_parameter<double>("pitch_sign", 1.0);
  angle_cfg_.yaw_offset_rad = this->declare_parameter<double>("yaw_offset_rad", 0.0);
  angle_cfg_.pitch_offset_rad = this->declare_parameter<double>("pitch_offset_rad", 0.0);
  // 上电时 AHRS 的 yaw 是任意的，第一帧作为 0 位可以让 gimbal_yaw 与底盘对齐
  angle_cfg_.zero_on_start = this->declare_parameter<bool>("zero_on_start", true);

  // ---- 输出开关与坐标系名 ----
  publish_gimbal_tf_ = this->declare_parameter<bool>("publish_gimbal_tf", true);
  publish_static_tf_ = this->declare_parameter<bool>("publish_static_tf", true);
  publish_joint_state_ = this->declare_parameter<bool>("publish_joint_state", true);

  base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
  chassis_frame_ = this->declare_parameter<std::string>("chassis_frame", "chassis");
  gimbal_yaw_frame_ = this->declare_parameter<std::string>("gimbal_yaw_frame", "gimbal_yaw");
  gimbal_pitch_frame_ = this->declare_parameter<std::string>("gimbal_pitch_frame", "gimbal_pitch");
  lidar_frame_ = this->declare_parameter<std::string>("lidar_frame", "front_mid360");

  // 安装尺寸默认取自 pb2025_robot_description 的 pb2025_sentry_robot.sdf.xmacro
  chassis_z_ = this->declare_parameter<double>("chassis_z", 0.08094);
  gimbal_yaw_z_ = this->declare_parameter<double>("gimbal_yaw_z", 0.131);
  gimbal_pitch_z_ = this->declare_parameter<double>("gimbal_pitch_z", 0.181);
  lidar_mount_xyz_ = this->declare_parameter<std::vector<double>>(
    "lidar_mount_xyz", std::vector<double>{0.05576, -0.15689, 0.13361});
  lidar_mount_rpy_ = this->declare_parameter<std::vector<double>>(
    "lidar_mount_rpy", std::vector<double>{-0.26179939, 0.0, 3.14159265});

  const auto cmd_vel_topic = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
  const auto telec_state_topic =
    this->declare_parameter<std::string>("gimbal_telec_state_topic", "/gimbal_telec_state");

  LibXR::PlatformInit();

  // 1) 本地 Topic 必须先建好：SharedTopic / SharedTopicClient 构造时会按名字 Find，
  //    找不到就进致命错误，所以这里的顺序不能挪到桥接器之后。
  //    接收端（云台板 → 上位机）
  gimbal_quat_topic_ = LibXR::Topic::CreateTopic<QuaternionPayload>("gimbal_quat");
  //    gyro / accl / 裁判包导航不消费，但固件照发。不登记的话 LibXR 解析器
  //    每遇到这些帧都会 ResetParser 重新找帧头，有概率连带丢掉 gimbal_quat。
  (void)LibXR::Topic::CreateTopic<Vector3Payload>("gimbal_gyro");
  (void)LibXR::Topic::CreateTopic<Vector3Payload>("gimbal_accl");
  (void)LibXR::Topic::CreateTopic<RefereePackRaw>("robot_game_ref");
  //    发送端（上位机 → 云台板）
  chassis_data_topic_ = LibXR::Topic::CreateTopic<HostChassisTarget>("chassis_data");
  target_euler_topic_ = LibXR::Topic::CreateTopic<rm_serial_driver::HostGimbalTarget>("target_euler");
  telec_state_topic_ = LibXR::Topic::CreateTopic<GimbalTelecState>("gimbal_telec_state");

  // 2) 串口：只尝试一次，不阻塞。设备不在时节点照样起来（TF / 话题都在），
  //    由下面的 1 Hz 重试定时器补建话题桥 —— 否则 LinuxUART 构造函数里的
  //    「等设备出现」死循环会把整个节点卡在构造阶段，导航栈只能干等。
  serial_search_start_ = std::chrono::steady_clock::now();
  serial_ready_ = this->OpenSerial();

  // 3) RamFS 只用于挂 shared_topic:<uart> 调试命令
  ramfs_ = std::make_unique<LibXR::RamFS>("ros2_libxr");

  // 4) 先建 ROS2 输出，再启动 LibXR 接收线程：SharedTopic 一旦构造就可能立刻收到
  //    数据并调用回调，回调里若访问未初始化的 publisher 会崩。
  joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "serial/gimbal_joint_state", rclcpp::QoS(rclcpp::KeepLast(10)));
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

  // 5) 收发器（构造时启动 LibXR 串口接收线程）；串口没就绪就先跳过
  if (serial_ready_)
  {
    this->StartBridge();
  }
  else
  {
    this->serial_retry_timer_ = this->create_wall_timer(
      std::chrono::seconds(1), std::bind(&RMSerialDriver::OnSerialRetry, this));
  }

  // 6) ROS2 输入
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    cmd_vel_topic, rclcpp::SensorDataQoS(),
    std::bind(&RMSerialDriver::OnCmdVel, this, std::placeholders::_1));

  gimbal_telec_state_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
    telec_state_topic, rclcpp::QoS(rclcpp::KeepLast(10)),
    std::bind(&RMSerialDriver::OnGimbalTelecState, this, std::placeholders::_1));
  target_euler_sub_ = this->create_subscription<gimbal_interfaces::msg::HostGimbalTarget>(
    "target_euler", rclcpp::QoS(1),
    std::bind(&RMSerialDriver::OnTargetEuler, this, std::placeholders::_1));

  // 7) 静态 TF（URDF 里 chassis→livox 这类固定安装关系）
  if (publish_static_tf_)
  {
    this->PublishStaticTf();
  }

  // 8) 先发一帧零位云台 TF，让导航在串口出数据之前就能拿到 gimbal_yaw 这个坐标系
  if (publish_gimbal_tf_)
  {
    this->PublishGimbalFrames(0.0, 0.0, this->now());
  }

  // chassis_data 只在最近收到 /cmd_vel 且仍处于新鲜窗口时周期重发；
  // 超时后停止发送，让固件自身的超时保护接管。
  if (tx_rate_hz_ <= 0.0)
  {
    RCLCPP_WARN(this->get_logger(), "tx_rate_hz 必须 > 0，回退到 20 Hz");
    tx_rate_hz_ = 20.0;
  }
  tx_timer_ = this->create_wall_timer(
    std::chrono::duration<double>(1.0 / tx_rate_hz_),
    std::bind(&RMSerialDriver::PublishChassisTx, this));

  if (gimbal_pub_rate_hz_ <= 0.0)
  {
    RCLCPP_WARN(this->get_logger(), "gimbal_pub_rate_hz 必须 > 0，回退到 50 Hz");
    gimbal_pub_rate_hz_ = 50.0;
  }
  gimbal_timer_ = this->create_wall_timer(
    std::chrono::duration<double>(1.0 / gimbal_pub_rate_hz_),
    std::bind(&RMSerialDriver::PublishGimbal, this));

  RCLCPP_INFO(
    this->get_logger(),
    "云台板话题桥就绪：%s → chassis_data（vy_sign=%.0f, w_sign=%.0f），"
    "%s → gimbal_telec_state；gimbal_quat → %s（yaw_sign=%.0f, 上电零位=%s, %.0f Hz），"
    "chassis_data %.0f Hz（cmd_vel 超时 %.2f s 停发）",
    cmd_vel_topic.c_str(), tx_cfg_.vy_sign, tx_cfg_.w_sign, telec_state_topic.c_str(),
    gimbal_yaw_frame_.c_str(), angle_cfg_.yaw_sign, angle_cfg_.zero_on_start ? "是" : "否",
    gimbal_pub_rate_hz_, tx_rate_hz_, cmd_vel_timeout_);

  // 启动小结里明确写出串口状态：一眼能看出「插了」还是「没插」
  if (bridge_ready_)
  {
    RCLCPP_INFO(this->get_logger(), "串口状态：已连接 %s", resolved_serial_device_.c_str());
  }
  else
  {
    RCLCPP_WARN(
      this->get_logger(),
      "串口状态：未连接（%s 不存在）。节点已正常运行，每秒重试并在连上后自动建桥；"
      "插好板子不用重启节点",
      serial_device_.empty() ? "自动识别未找到云台板" : serial_device_.c_str());
  }
}

RMSerialDriver::~RMSerialDriver()
{
  // 先停定时器，避免退出阶段还在发布
  tx_timer_.reset();
  gimbal_timer_.reset();
  if (serial_retry_timer_)
  {
    serial_retry_timer_->cancel();
    serial_retry_timer_.reset();
  }

  // SharedTopic 的接收线程是死循环，没有停止接口；进程退出阶段直接放掉对象，
  // 避免析构顺序和接收线程竞争（LibXR 的约定就是这些对象活到进程结束）。
  shared_topic_rx_.release();
  shared_topic_tx_.release();
  ramfs_.release();
  uart_.release();
}

std::string RMSerialDriver::DetectSerialById()
{
  const std::string base = "/dev/serial/by-id";
  std::error_code ec;
  if (!std::filesystem::exists(base, ec))
  {
    return {};  // 没有 udev 的 by-id 目录（容器里常见），交给 VID/PID 兜底
  }

  std::vector<std::string> candidates;
  for (const auto & entry : std::filesystem::directory_iterator(base, ec))
  {
    if (ec)
    {
      break;
    }
    const std::string name = entry.path().filename().string();
    if (name.rfind("usb-", 0) != 0)
    {
      continue;  // pci-... / platform-... 不是 USB 串口
    }
    if (!serial_id_hint_.empty() && name.find(serial_id_hint_) == std::string::npos)
    {
      continue;
    }
    std::error_code link_ec;
    if (!std::filesystem::exists(entry.path(), link_ec))
    {
      continue;  // 悬空链接：设备已经拔了
    }
    candidates.push_back(entry.path().string());
  }

  if (candidates.empty())
  {
    return {};
  }

  // 一个复合设备会枚举出多个 CDC（-if00 / -if02 …），共享话题只在 isf_suffix 那个口上。
  std::sort(
    candidates.begin(), candidates.end(),
    [this](const std::string & a, const std::string & b)
    {
      const bool a_pref = !serial_if_suffix_.empty() && a.find(serial_if_suffix_) != std::string::npos;
      const bool b_pref = !serial_if_suffix_.empty() && b.find(serial_if_suffix_) != std::string::npos;
      if (a_pref != b_pref)
      {
        return a_pref;  // 首选口排前面
      }
      return a < b;
    });

  if (candidates.size() > 1)
  {
    std::string all;
    for (const auto & c : candidates)
    {
      all += c + " ";
    }
    RCLCPP_WARN(
      this->get_logger(),
      "by-id 下匹配 \"%s\" 的设备有 %zu 个，选 %s（用 serial_device / serial_id_hint 可指定）：%s",
      serial_id_hint_.c_str(), candidates.size(), candidates.front().c_str(), all.c_str());
  }

  return candidates.front();
}

std::string RMSerialDriver::ResolveSerialDevice()
{
  std::error_code ec;

  // 1) 显式路径且真的存在：直接用，不改用户的选择
  if (!serial_device_.empty() && std::filesystem::exists(serial_device_, ec))
  {
    resolved_serial_device_ = serial_device_;
    return serial_device_;
  }

  // 2) 空路径，或写死的 by-id 路径已失效（换板子 / 换 USB 口 / 换机器后
  //    序列号不同，链接永远不存在）：按产品名在本机重新找同族设备
  const bool by_id_configured = serial_device_.rfind("/dev/serial/by-id/", 0) == 0;
  if (serial_device_.empty() || by_id_configured)
  {
    const std::string detected = this->DetectSerialById();
    if (!detected.empty())
    {
      if (!serial_device_.empty() && detected != serial_device_)
      {
        RCLCPP_WARN(
          this->get_logger(),
          "配置的串口 %s 不存在（板子换了序列号/口？），自动改用 %s；"
          "要固定下来就把 serial_device 改成这个路径",
          serial_device_.c_str(), detected.c_str());
      }
      resolved_serial_device_ = detected;
      return detected;
    }
  }

  // 3) 还是没找到，且没指定路径 / 指定的是 by-id：按 USB VID/PID 兜底。复用 libxr 的
  //    udev 枚举，它是即时返回的，不会像 LinuxUART 的构造函数那样卡住等设备。
  if ((serial_device_.empty() || by_id_configured) && !serial_vid_.empty() &&
      !serial_pid_.empty())
  {
    std::string path;
    if (LibXR::LinuxUART::FindUSBTTYByVidPid(serial_vid_, serial_pid_, serial_interface_, "",
                                             path))
    {
      if (by_id_configured && path != serial_device_)
      {
        RCLCPP_WARN(
          this->get_logger(),
          "by-id 里没有匹配 \"%s\" 的链接（udev 没建 / 产品名不符），"
          "按 VID:PID %s:%s 改用 %s",
          serial_id_hint_.c_str(), serial_vid_.c_str(), serial_pid_.c_str(), path.c_str());
      }
      resolved_serial_device_ = path;
      return path;
    }
  }

  return {};
}

bool RMSerialDriver::FindAnyBoardTty(std::string & path)
{
  // 只用来回答「板子到底插了没插」：不加控制接口过滤，任何一路 CDC 都算板子在线
  if (serial_vid_.empty() || serial_pid_.empty())
  {
    return false;
  }
  return LibXR::LinuxUART::FindUSBTTYByVidPid(serial_vid_, serial_pid_, "", "", path);
}

bool RMSerialDriver::OpenSerial()
{
  if (uart_)
  {
    return true;  // 已经开过了（重试定时器可能重入）
  }

  const std::string device = this->ResolveSerialDevice();
  if (device.empty())
  {
    const double waited = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - serial_search_start_).count();

    // 每秒都要说话：否则「串口没插」和「节点卡死」在日志上看起来一样。
    // 并且用 udev 当场探一下板子，直接区分「没插」和「插了但路径不对」。
    std::string online_tty;
    const bool board_online = this->FindAnyBoardTty(online_tty);
    if (board_online)
    {
      RCLCPP_WARN(
        this->get_logger(),
        "Cannot find UART device: %s, retrying... [已等 %.0f s] | 板子在线：%s:%s 已枚举成 %s，"
        "只是配置的路径不存在 —— 把 serial_device 改成 %s，或删掉它让节点自动识别",
        serial_device_.c_str(), waited, serial_vid_.c_str(), serial_pid_.c_str(),
        online_tty.c_str(), online_tty.c_str());
    }
    else
    {
      RCLCPP_WARN(
        this->get_logger(),
        "Cannot find UART device: %s, retrying... [已等 %.0f s] | USB 上没有 %s:%s："
        "板子没插 / 没供电 / USB 线是充电线（lsusb 里应有这个 ID）",
        serial_device_.c_str(), waited, serial_vid_.c_str(), serial_pid_.c_str());
    }

    // 等够时间再补一次能照着做的排查清单（只打一次，不刷屏）
    if (!serial_timeout_warned_ && serial_wait_timeout_sec_ > 0.0 &&
        waited >= serial_wait_timeout_sec_)
    {
      serial_timeout_warned_ = true;
      RCLCPP_ERROR(
        this->get_logger(),
        "已经 %.0f s 没找到云台板串口（serial_device=\"%s\"，%s）。节点继续运行并每秒重试，"
        "TF/话题照发不影响导航启动。按顺序查：\n"
        "  1) lsusb | grep -i 1d50      # 没输出 = 板子没插 / 没供电 / USB 线是充电线\n"
        "  2) ls /dev/serial/by-id/     # 为空 = cdc_acm 没绑定，看 dmesg | tail\n"
        "  3) ls -l /dev/ttyACM*        # 有节点但 by-id 不同 → 把 serial_device 改成它\n"
        "  4) groups | grep dialout     # 不在 dialout 组则没权限（sudo usermod -aG dialout $USER）\n"
        "  5) 远程/容器里跑：确认 USB 透传进去了（容器内 lsusb 也要能看到 %s:%s）",
        waited, serial_device_.c_str(),
        board_online ? "板子在线、路径不符" : "板子不在线", serial_vid_.c_str(),
        serial_pid_.c_str());
    }
    return false;
  }

  RCLCPP_INFO(
    this->get_logger(),
    "找到串口 %s @ %d（%s）", device.c_str(), baudrate_,
    device == serial_device_ ? "与配置一致" : "自动识别：配置的 " + serial_device_ + " 不可用");
  // 走到这里的路径一定存在，LinuxUART 构造函数不会进「等设备出现」的死循环；
  // 之后的拔插/打不开由它自己的 I/O 线程重连。
  uart_ = std::make_unique<LibXR::LinuxUART>(
    device.c_str(), static_cast<unsigned int>(baudrate_), LibXR::UART::Parity::NO_PARITY, 8, 1);
  resolved_serial_device_ = device;
  return true;
}

void RMSerialDriver::StartBridge()
{
  if (this->serial_retry_timer_)
  {
    this->serial_retry_timer_->cancel();
    this->serial_retry_timer_.reset();
  }

  this->CreateBridge();
  bridge_ready_ = true;

  // 串口迟到时启动那一帧零位 TF 可能已经发旧了，这里补一帧
  if (publish_gimbal_tf_)
  {
    this->PublishGimbalFrames(0.0, 0.0, this->now());
  }

  RCLCPP_INFO(
    this->get_logger(), "串口话题桥已就绪：%s", resolved_serial_device_.c_str());
}

void RMSerialDriver::OnSerialRetry()
{
  if (bridge_ready_)
  {
    return;
  }
  if (!this->OpenSerial())
  {
    return;
  }
  serial_ready_ = true;
  this->StartBridge();
}

void RMSerialDriver::CreateBridge()
{
  // 接收：云台板固件的发送话题表必须在这里一字不差
  shared_topic_rx_ = std::make_unique<SharedTopic>(
    *uart_, *ramfs_, "uart_client", 256,
    std::initializer_list<SharedTopic::TopicConfig>{
      {"gimbal_quat"}, {"gimbal_gyro"}, {"gimbal_accl"}, {"robot_game_ref"}});

  // 发送：云台板固件的接收话题表必须在这里一字不差
  shared_topic_tx_ = std::make_unique<SharedTopicClient>(
    *uart_, 16,
    std::initializer_list<SharedTopicClient::TopicConfig>{
      {"chassis_data"}, {"gimbal_telec_state"}, {"target_euler"}});

  gimbal_quat_cb_ = LibXR::Topic::Callback::Create(&RMSerialDriver::HandleGimbalQuat, this);
  gimbal_quat_topic_.RegisterCallback(gimbal_quat_cb_);
}

void RMSerialDriver::PublishChassisTx()
{
  HostChassisTarget chassis{};
  {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    if (!cmd_vel_received_ ||
      (std::chrono::steady_clock::now() - last_cmd_vel_) >=
        std::chrono::duration<double>(cmd_vel_timeout_))
    {
      return;
    }
    TxMappingInput in = tx_input_;
    in.cmd_vel_fresh = true;
    chassis = BuildTx(in, tx_cfg_).chassis;
  }
  chassis_data_topic_.Publish(chassis);
}

void RMSerialDriver::PublishGimbal()
{
  GimbalJointState joint;
  {
    std::lock_guard<std::mutex> lock(attitude_mutex_);
    if (!quat_received_)
    {
      return;  // 串口还没收到 gimbal_quat，保持启动时发的那一帧零位 TF
    }
    EulerAngles euler;
    if (!QuatToEuler(last_quat_.x, last_quat_.y, last_quat_.z, last_quat_.w, euler))
    {
      return;
    }
    if (!UpdateGimbalJointState(euler, angle_state_, angle_cfg_, joint_))
    {
      return;
    }
    joint = joint_;
  }

  const auto stamp = this->now();

  if (publish_joint_state_)
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = stamp;
    msg.name = {"gimbal_yaw_joint", "gimbal_pitch_joint"};
    msg.position = {joint.yaw, joint.pitch};
    joint_state_pub_->publish(msg);
  }

  if (publish_gimbal_tf_)
  {
    this->PublishGimbalFrames(joint.yaw, joint.pitch, stamp);
  }
}

void RMSerialDriver::PublishGimbalFrames(
  double yaw, double pitch, const rclcpp::Time & stamp)
{
  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  transforms.reserve(2);

  // chassis → gimbal_yaw：装高 gimbal_yaw_z，绕 z 转 yaw
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = chassis_frame_;
    t.child_frame_id = gimbal_yaw_frame_;
    t.transform.translation.x = 0.0;
    t.transform.translation.y = 0.0;
    t.transform.translation.z = gimbal_yaw_z_;
    const double half = 0.5 * yaw;
    t.transform.rotation.x = 0.0;
    t.transform.rotation.y = 0.0;
    t.transform.rotation.z = std::sin(half);
    t.transform.rotation.w = std::cos(half);
    transforms.push_back(t);
  }

  // gimbal_yaw → gimbal_pitch：装高 gimbal_pitch_z，绕 y 转 pitch
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = gimbal_yaw_frame_;
    t.child_frame_id = gimbal_pitch_frame_;
    t.transform.translation.x = 0.0;
    t.transform.translation.y = 0.0;
    t.transform.translation.z = gimbal_pitch_z_;
    const double half = 0.5 * pitch;
    t.transform.rotation.x = 0.0;
    t.transform.rotation.y = std::sin(half);
    t.transform.rotation.z = 0.0;
    t.transform.rotation.w = std::cos(half);
    transforms.push_back(t);
  }

  tf_broadcaster_->sendTransform(transforms);
}

void RMSerialDriver::PublishStaticTf()
{
  std::vector<geometry_msgs::msg::TransformStamped> transforms;

  // base_footprint → chassis：URDF 里的 base_to_chassis，只有 z 偏移
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->now();
    t.header.frame_id = base_frame_;
    t.child_frame_id = chassis_frame_;
    t.transform.translation.x = 0.0;
    t.transform.translation.y = 0.0;
    t.transform.translation.z = chassis_z_;
    t.transform.rotation.w = 1.0;
    transforms.push_back(t);
  }

  // chassis → lidar：雷达与底盘固连（不随云台转），半圆球朝车体右侧、外倾 15°，
  // 因此 rpy = (-15°, 0, 180°)。数值与 URDF 保持完全一致。
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = this->now();
    t.header.frame_id = chassis_frame_;
    t.child_frame_id = lidar_frame_;
    if (lidar_mount_xyz_.size() == 3)
    {
      t.transform.translation.x = lidar_mount_xyz_[0];
      t.transform.translation.y = lidar_mount_xyz_[1];
      t.transform.translation.z = lidar_mount_xyz_[2];
    }
    const double roll = lidar_mount_rpy_.size() == 3 ? lidar_mount_rpy_[0] : 0.0;
    const double pitch = lidar_mount_rpy_.size() == 3 ? lidar_mount_rpy_[1] : 0.0;
    const double yaw = lidar_mount_rpy_.size() == 3 ? lidar_mount_rpy_[2] : 0.0;

    // 静态安装角固定，直接按 ZYX 合成四元数，省掉 tf2 依赖
    const double cr = std::cos(0.5 * roll);
    const double sr = std::sin(0.5 * roll);
    const double cp = std::cos(0.5 * pitch);
    const double sp = std::sin(0.5 * pitch);
    const double cy = std::cos(0.5 * yaw);
    const double sy = std::sin(0.5 * yaw);
    t.transform.rotation.x = sr * cp * cy - cr * sp * sy;
    t.transform.rotation.y = cr * sp * cy + sr * cp * sy;
    t.transform.rotation.z = cr * cp * sy - sr * sp * cy;
    t.transform.rotation.w = cr * cp * cy + sr * sp * sy;
    transforms.push_back(t);
  }

  if (!transforms.empty())
  {
    static_tf_broadcaster_->sendTransform(transforms);
    RCLCPP_INFO(
      this->get_logger(), "静态 TF：%s → %s → %s", base_frame_.c_str(),
      chassis_frame_.c_str(), lidar_frame_.c_str());
  }
}

void RMSerialDriver::OnCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
    !std::isfinite(msg->angular.z))
  {
    return;
  }
  std::lock_guard<std::mutex> lock(tx_mutex_);
  tx_input_.linear_x = msg->linear.x;
  tx_input_.linear_y = msg->linear.y;
  tx_input_.angular_z = msg->angular.z;
  last_cmd_vel_ = std::chrono::steady_clock::now();
  cmd_vel_received_ = true;
}

void RMSerialDriver::OnTargetEuler(const gimbal_interfaces::msg::HostGimbalTarget::SharedPtr msg)
{
  rm_serial_driver::HostGimbalTarget target{
    msg->rol, msg->pit, msg->yaw, msg->rol_dot, msg->pit_dot, msg->yaw_dot,
    msg->rol_ddot, msg->pit_ddot, msg->yaw_ddot};
  target_euler_topic_.Publish(target);
}

void RMSerialDriver::OnGimbalTelecState(const std_msgs::msg::UInt8::SharedPtr msg)
{
  GimbalTelecState state = msg->data != 0 ? 1 : 0;
  telec_state_topic_.Publish(state);
}

void RMSerialDriver::HandleGimbalQuat(
  bool /*in_isr*/, RMSerialDriver * self,
  const LibXR::Topic::MessageView<QuaternionPayload> & msg)
{
  if (msg.data == nullptr)
  {
    return;
  }

  // 线上按 Eigen 系数顺序 (x, y, z, w) 传输；解算放到定时器线程里做，
  // 接收线程只存一份最新值，避免在串口回调里做浮点运算和 TF 打包。
  std::lock_guard<std::mutex> lock(self->attitude_mutex_);
  self->last_quat_ = *msg.data;
  self->quat_received_ = true;
}

}  // namespace rm_serial_driver

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_driver::RMSerialDriver)
