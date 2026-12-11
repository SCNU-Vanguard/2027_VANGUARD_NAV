#ifndef RM_SERIAL_DRIVER__ROS2LIBXR_HPP_
#define RM_SERIAL_DRIVER__ROS2LIBXR_HPP_

// ROS2
#include <geometry_msgs/msg/twist.hpp>
#include <gimbal_interfaces/msg/host_gimbal_target.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

// C++
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

// LibXR：串口 + Topic 运行时
#include "libxr.hpp"
#include "linux_uart.hpp"

// 串口上的多话题收发（与固件同一版本）
#include "SharedTopic/SharedTopic.hpp"
#include "SharedTopicClient/SharedTopicClient.hpp"

// 线上载荷定义（与云台板固件逐字节对应）+ 下行映射 + 姿态解算
#include "ros2_libxr/gimbal_attitude.hpp"
#include "ros2_libxr/gimbal_board_types.hpp"
#include "ros2_libxr/tx_mapping.hpp"

namespace rm_serial_driver
{

/**
 * @brief ROS2 ↔ 云台板话题桥。
 *
 * 一条物理串口（云台板第二个 USB CDC）上复用多个逻辑话题，话题名映射为线上 CRC32，
 * 因此两端的名字必须完全一致：
 *
 *   上位机 → 云台板：chassis_data / gimbal_telec_state
 *   云台板 → 上位机：gimbal_quat（其余 gyro/accl/robot_game_ref 只登记不解码）
 *
 * 上行：gimbal_quat（AHRS 四元数）解算成云台的 yaw / pitch 关节角，再发成
 * `chassis → gimbal_yaw → gimbal_pitch` 的 TF。导航的 `robot_base_frame` 就是
 * `gimbal_yaw`，`sensor_scan_generation` / `loam_interface` 都要查
 * `front_mid360 → gimbal_yaw`，所以这条 TF 不存在导航就起不来。
 *
 * 下行：`/cmd_vel` 按 (vx, vy_sign*vy, w_sign*w) 映射到 chassis_data，
 * `/gimbal_telec_state` 原样透传。
 */
class RMSerialDriver : public rclcpp::Node
{
 public:
  explicit RMSerialDriver(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~RMSerialDriver() override;

 private:
  /// @brief 解析出真实存在的串口路径；找不到返回空串（不阻塞、不构造 LinuxUART）
  std::string ResolveSerialDevice();

  /// @brief 按产品名在 /dev/serial/by-id 下找同族设备，优先控制接口后缀
  std::string DetectSerialById();

  /// @brief 用 udev 探一下板子在不在 USB 上（不加接口过滤），只用于日志判定
  bool FindAnyBoardTty(std::string & path);

  /// @brief 尝试打开串口一次，成功返回 true（不阻塞：设备不在就交给重试定时器）
  bool OpenSerial();

  /// @brief 串口迟到时的补建：建话题桥并停掉重试定时器
  void StartBridge();

  /// @brief 1 Hz 重试：串口插上（或路径被修好）后自动补建话题桥
  void OnSerialRetry();

  /// @brief 创建本地 LibXR Topic 与两侧收发器
  void CreateBridge();

  /// @brief 仅当最近收到新鲜 /cmd_vel 时周期刷新 chassis_data
  void PublishChassisTx();

  /// @brief 定时把云台姿态发成 TF（和 joint_states，若启用）
  void PublishGimbal();

  /// @brief 发一帧 chassis→gimbal_yaw→gimbal_pitch 动态 TF
  void PublishGimbalFrames(double yaw, double pitch, const rclcpp::Time & stamp);

  /// @brief 启动时发一次静态 TF（base_footprint→chassis、chassis→lidar）
  void PublishStaticTf();

  // ---- ROS2 输入 ----
  void OnCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg);
  void OnGimbalTelecState(const std_msgs::msg::UInt8::SharedPtr msg);
  void OnTargetEuler(const gimbal_interfaces::msg::HostGimbalTarget::SharedPtr msg);

  // ---- LibXR 接收回调（跑在 SharedTopic 的接收线程里）----
  static void HandleGimbalQuat(
    bool in_isr, RMSerialDriver * self,
    const LibXR::Topic::MessageView<QuaternionPayload> & msg);

  /// @brief 只计数不解码：用来判断「板子到底发了哪几路」
  static void HandleGimbalGyro(
    bool in_isr, RMSerialDriver * self,
    const LibXR::Topic::MessageView<Vector3Payload> & msg);
  static void HandleGimbalAccl(
    bool in_isr, RMSerialDriver * self,
    const LibXR::Topic::MessageView<Vector3Payload> & msg);
  static void HandleReferee(
    bool in_isr, RMSerialDriver * self,
    const LibXR::Topic::MessageView<RefereePackRaw> & msg);

  /// @brief 1 Hz 自检：没收到数据时告警，收到后报速率与首帧内容
  void OnWatchdog();

  // LibXR 资源（声明顺序即析构逆序：串口必须最后销毁）
  std::unique_ptr<LibXR::LinuxUART> uart_;
  std::unique_ptr<LibXR::RamFS> ramfs_;
  std::unique_ptr<SharedTopic> shared_topic_rx_;
  std::unique_ptr<SharedTopicClient> shared_topic_tx_;

  // LibXR 话题：接收（云台板 → 上位机）
  LibXR::Topic gimbal_quat_topic_;
  LibXR::Topic gimbal_gyro_topic_;
  LibXR::Topic gimbal_accl_topic_;
  LibXR::Topic referee_topic_;

  // LibXR 话题：发送（上位机 → 云台板）
  LibXR::Topic chassis_data_topic_;
  LibXR::Topic target_euler_topic_;
  LibXR::Topic telec_state_topic_;

  LibXR::Topic::Callback gimbal_quat_cb_;
  LibXR::Topic::Callback gimbal_gyro_cb_;
  LibXR::Topic::Callback gimbal_accl_cb_;
  LibXR::Topic::Callback referee_cb_;

  // 最新 /cmd_vel 与映射配置
  TxMappingInput tx_input_;
  TxMappingConfig tx_cfg_;
  std::mutex tx_mutex_;
  std::chrono::steady_clock::time_point last_cmd_vel_{};
  bool cmd_vel_received_{false};

  // 云台姿态，由 attitude_mutex_ 保护（接收线程写，定时器线程读）
  std::mutex attitude_mutex_;
  QuaternionPayload last_quat_{};
  bool quat_received_{false};
  GimbalAngleConfig angle_cfg_;
  GimbalAngleState angle_state_;
  GimbalJointState joint_{};

  // 接收计数（接收线程写，watchdog 读）：判断板子到底发了哪几路
  std::atomic<uint64_t> rx_quat_{0};
  std::atomic<uint64_t> rx_gyro_{0};
  std::atomic<uint64_t> rx_accl_{0};
  std::atomic<uint64_t> rx_ref_{0};
  uint64_t stat_quat_{0};
  uint64_t stat_gyro_{0};
  uint64_t stat_accl_{0};
  uint64_t stat_ref_{0};
  std::chrono::steady_clock::time_point stat_time_{};
  bool first_quat_logged_{false};
  bool no_data_warned_{false};

  // 参数
  std::string serial_device_;
  std::string serial_vid_;
  std::string serial_pid_;
  std::string serial_interface_;
  /// by-id 里用来认板子的产品名片段（换过序列号的同型号板子也能找到）
  std::string serial_id_hint_;
  /// 共享话题所在的 CDC 控制接口后缀，by-id 里表现为 `-if02`
  std::string serial_if_suffix_;
  /// 等串口多久后打一次「可操作的」告警；<=0 表示一直安静重试
  double serial_wait_timeout_sec_{15.0};
  int baudrate_{115200};
  double tx_rate_hz_{20.0};
  double cmd_vel_timeout_{0.25};
  double gimbal_pub_rate_hz_{50.0};

  // 串口就绪状态：没就绪时节点照常起来（TF/话题仍在），串口由定时器重试
  bool serial_ready_{false};
  /// 实际打开的设备路径（自动纠正过时路径时与 serial_device_ 不同）
  std::string resolved_serial_device_;
  std::chrono::steady_clock::time_point serial_search_start_{};
  bool serial_timeout_warned_{false};
  bool bridge_ready_{false};

  // TF 参数
  bool publish_gimbal_tf_{true};
  bool publish_static_tf_{true};
  bool publish_joint_state_{true};
  std::string base_frame_;
  std::string chassis_frame_;
  std::string gimbal_yaw_frame_;
  std::string gimbal_pitch_frame_;
  std::string lidar_frame_;
  double chassis_z_{0.08094};
  double gimbal_yaw_z_{0.131};
  double gimbal_pitch_z_{0.181};
  std::vector<double> lidar_mount_xyz_;
  std::vector<double> lidar_mount_rpy_;

  // ROS2 接口
  rclcpp::TimerBase::SharedPtr tx_timer_;
  rclcpp::TimerBase::SharedPtr gimbal_timer_;
  /// 串口没就绪时的 1 Hz 重试（就绪后自行取消）
  rclcpp::TimerBase::SharedPtr serial_retry_timer_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr gimbal_telec_state_sub_;
  rclcpp::Subscription<gimbal_interfaces::msg::HostGimbalTarget>::SharedPtr target_euler_sub_;
};

}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__ROS2LIBXR_HPP_
