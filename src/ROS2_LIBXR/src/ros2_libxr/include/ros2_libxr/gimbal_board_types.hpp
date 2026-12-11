#ifndef RM_SERIAL_DRIVER__GIMBAL_BOARD_TYPES_HPP_
#define RM_SERIAL_DRIVER__GIMBAL_BOARD_TYPES_HPP_

#include <cstddef>
#include <cstdint>

/**
 * @file gimbal_board_types.hpp
 * @brief 云台板 USB SharedTopic 的线上载荷定义（与固件逐字节对应）。
 *
 *        来源：`云台板-SharedTopic接口.md`。端口是第二个 USB CDC（usb_otg_hs_cdc2），
 *        长度均为 payload 字节数，字段小端 + IEEE 754 float32。
 *
 *        这些结构体同时用于 LibXR::Topic 的 payload 类型和 SharedTopic 的解帧尺寸，
 *        sizeof 必须与固件完全一致，所以全部 [[gnu::packed]] 且用 static_assert 锁死。
 *
 *        本节点只保留导航真正需要的话题：
 *          下行 target_euler / chassis_data / gimbal_telec_state
 *          上行 gimbal_quat（解算成导航的 TF）
 *        fire_notify 已下线；gimbal_gyro / gimbal_accl 仍由固件发送，
 *        因此保留裸占位登记（见 RefereePackRaw 的说明），只是不再转成 ROS 话题。
 */
namespace rm_serial_driver
{

/// 上位机 → 云台板：底盘速度，12 字节（= 固件 HostChassisTarget）。
struct [[gnu::packed]] HostChassisTarget
{
  float vx;  ///< 机体系 x 速度
  float vy;  ///< 机体系 y 速度
  float w;   ///< 机体系绕 z 角速度
};

/// 上位机 → 云台板：云台目标状态，36 字节（= 固件 HostGimbalTarget）。
struct [[gnu::packed]] HostGimbalTarget
{
  float rol, pit, yaw;
  float rol_dot, pit_dot, yaw_dot;
  float rol_ddot, pit_ddot, yaw_ddot;
};

/// 上位机 → 云台板：云台伸缩标志，1 字节。0 = 伸头，1 = 缩头。
using GimbalTelecState = uint8_t;

/// 云台板 → 上位机：三轴角速度 / 加速度，12 字节。导航侧不用，仅作解帧占位。
struct [[gnu::packed]] Vector3Payload
{
  float x;
  float y;
  float z;
};

/// 云台板 → 上位机：四元数，16 字节，按 Eigen 系数顺序（x, y, z, w）存储。
struct [[gnu::packed]] QuaternionPayload
{
  float x;
  float y;
  float z;
  float w;
};

/**
 * @brief 云台板 → 上位机：裁判摘要（117 字节）的**不透明占位**。
 *
 *        导航侧不解裁判数据，但必须把话题登记进 SharedTopic：LibXR 的解析器遇到
 *        未登记的话题会 ResetParser 重新找帧头，固件持续发这个 117 字节的包时，
 *        每来一帧都会让解析器失步重同步，有概率连带丢掉真正的 gimbal_quat。
 *        登记成同尺寸的裸字节块就能被正常吞掉（没有回调，数据直接丢弃）。
 */
struct [[gnu::packed]] RefereePackRaw
{
  uint8_t bytes[117];
};

static_assert(sizeof(HostGimbalTarget) == 36, "target_euler 载荷必须是 36 字节");
static_assert(sizeof(HostChassisTarget) == 12, "chassis_data 载荷必须是 12 字节");
static_assert(sizeof(GimbalTelecState) == 1, "gimbal_telec_state 载荷必须是 1 字节");
static_assert(sizeof(Vector3Payload) == 12, "gimbal_gyro / gimbal_accl 载荷必须是 12 字节");
static_assert(sizeof(QuaternionPayload) == 16, "gimbal_quat 载荷必须是 16 字节");
static_assert(sizeof(RefereePackRaw) == 117, "robot_game_ref 载荷必须是 117 字节");

}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__GIMBAL_BOARD_TYPES_HPP_
