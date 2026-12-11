#ifndef RM_SERIAL_DRIVER__TX_MAPPING_HPP_
#define RM_SERIAL_DRIVER__TX_MAPPING_HPP_

#include <cmath>

#include "ros2_libxr/gimbal_board_types.hpp"

/**
 * @file tx_mapping.hpp
 * @brief ROS 侧输入 → 云台板下行载荷的纯函数映射。
 *
 *        单独拆出来是为了能在不接串口、不起 ROS 的情况下直接单测：
 *        轴向符号搞错、超时不清零，实车上都很难查。
 *        （单测：tools/tx_mapping_test.cpp）
 *
 *        当前下行只有两路：
 *          /cmd_vel            → chassis_data（12B，100 ms 不刷新固件就清零）
 *          /gimbal_telec_state → gimbal_telec_state（1B，0 伸头 / 1 缩头）
 */
namespace rm_serial_driver
{

/// ROS 侧原始输入
struct TxMappingInput
{
  double linear_x{0.0};        ///< /cmd_vel linear.x（m/s，前为正）
  double linear_y{0.0};        ///< /cmd_vel linear.y（m/s，左为正）
  double angular_z{0.0};       ///< /cmd_vel angular.z（rad/s，逆时针为正）
  bool telec_retracted{false}; ///< /gimbal_telec_state == 1（缩头）
  bool cmd_vel_fresh{false};   ///< /cmd_vel 是否在超时窗口内
};

/// 下行配置
struct TxMappingConfig
{
  double vy_sign{-1.0};  ///< vy = vy_sign * linear.y
  double w_sign{1.0};    ///< w = w_sign * angular.z
};

/// 一次刷新的下行载荷
struct TxMappingOutput
{
  HostChassisTarget chassis{0.0F, 0.0F, 0.0F};
  GimbalTelecState telec{0};
};

inline TxMappingOutput BuildTx(const TxMappingInput & in, const TxMappingConfig & cfg)
{
  TxMappingOutput out;

  // 底盘速度：/cmd_vel 超时即归零，避免导航停发后底盘保持上一个速度
  if (in.cmd_vel_fresh)
  {
    out.chassis.vx = static_cast<float>(in.linear_x);
    out.chassis.vy = static_cast<float>(cfg.vy_sign * in.linear_y);
    out.chassis.w = static_cast<float>(cfg.w_sign * in.angular_z);
  }

  out.telec = in.telec_retracted ? 1 : 0;
  return out;
}

}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__TX_MAPPING_HPP_
