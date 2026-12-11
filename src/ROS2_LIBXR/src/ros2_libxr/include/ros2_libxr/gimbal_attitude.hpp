#ifndef RM_SERIAL_DRIVER__GIMBAL_ATTITUDE_HPP_
#define RM_SERIAL_DRIVER__GIMBAL_ATTITUDE_HPP_

#include <algorithm>
#include <cmath>

/**
 * @file gimbal_attitude.hpp
 * @brief gimbal_quat → 云台关节角（yaw / pitch）的纯函数。
 *
 *        抽成纯函数的原因和 tx_mapping 一样：四元数符号、欧拉分解、上电零位、
 *        角度回绕这些事在实车上极难排查，这里用 tools/gimbal_attitude_test.cpp 离线覆盖。
 *
 *        四元数按 Eigen 系数顺序 (x, y, z, w) 从固件过来，是云台板的 AHRS 姿态：
 *        roll/pitch 相对重力，yaw 相对上电时的朝向（不是相对底盘）。
 *        导航要的是「云台相对底盘」的关节角，两者差一个常量，所以默认把第一帧当作
 *        零位（zero_on_start），让 gimbal_yaw 在上电瞬间与底盘对齐。
 */
namespace rm_serial_driver
{

/// ZYX（yaw-pitch-roll）欧拉角，单位 rad
struct EulerAngles
{
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};
};

/// 把角度归一化到 (-pi, pi]，避免累加重置造成 2pi 跳变
inline double NormalizeAngle(double angle)
{
  if (!std::isfinite(angle))
  {
    return 0.0;
  }
  constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
  constexpr double kPi = 3.14159265358979323846;
  angle = std::fmod(angle + kPi, kTwoPi);
  if (angle < 0.0)
  {
    angle += kTwoPi;
  }
  return angle - kPi;
}

/**
 * @brief 四元数（Eigen 系数序 x,y,z,w）→ ZYX 欧拉角。
 * @return false 表示四元数退化（模长过小），输出保持 0
 */
inline bool QuatToEuler(float x, float y, float z, float w, EulerAngles & out)
{
  const double qx = x;
  const double qy = y;
  const double qz = z;
  const double qw = w;
  const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  if (!(norm > 1e-6))  // 同时挡住 NaN
  {
    out = EulerAngles{};
    return false;
  }

  const double nx = qx / norm;
  const double ny = qy / norm;
  const double nz = qz / norm;
  const double nw = qw / norm;

  // roll: 绕 x
  const double sinr_cosp = 2.0 * (nw * nx + ny * nz);
  const double cosr_cosp = 1.0 - 2.0 * (nx * nx + ny * ny);
  out.roll = std::atan2(sinr_cosp, cosr_cosp);

  // pitch: 绕 y（asin 的定义域要钳一下，防止浮点误差越界）
  const double sinp = 2.0 * (nw * ny - nz * nx);
  out.pitch = std::asin(std::clamp(sinp, -1.0, 1.0));

  // yaw: 绕 z
  const double siny_cosp = 2.0 * (nw * nz + nx * ny);
  const double cosy_cosp = 1.0 - 2.0 * (ny * ny + nz * nz);
  out.yaw = std::atan2(siny_cosp, cosy_cosp);

  return true;
}

/// 角度映射配置
struct GimbalAngleConfig
{
  double yaw_sign{1.0};                ///< 关节角方向；实车反了就取 -1
  double pitch_sign{1.0};              ///< 同上
  double yaw_offset_rad{0.0};          ///< 零位补偿（云台上电时不是正对底盘前方向时用）
  double pitch_offset_rad{0.0};        ///< 同上
  bool zero_on_start{true};            ///< 第一帧姿态作为 0 位
};

/// 上电零位状态（跨帧保持）
struct GimbalAngleState
{
  bool has_reference{false};
  double ref_yaw{0.0};
  double ref_pitch{0.0};
};

/// 云台关节角（对应 URDF 的 gimbal_yaw_joint / gimbal_pitch_joint）
struct GimbalJointState
{
  double yaw{0.0};
  double pitch{0.0};
};

/**
 * @brief 用一帧 AHRS 姿态更新关节角（内部维护上电零位）。
 * @return false 表示这一帧不可用（四元数退化 / 含 NaN）
 */
inline bool UpdateGimbalJointState(
  const EulerAngles & euler, GimbalAngleState & state, const GimbalAngleConfig & cfg,
  GimbalJointState & out)
{
  if (!std::isfinite(euler.yaw) || !std::isfinite(euler.pitch))
  {
    return false;
  }

  if (cfg.zero_on_start && !state.has_reference)
  {
    state.ref_yaw = euler.yaw;
    state.ref_pitch = euler.pitch;
    state.has_reference = true;
  }

  const double base_yaw = cfg.zero_on_start ? state.ref_yaw : 0.0;
  const double base_pitch = cfg.zero_on_start ? state.ref_pitch : 0.0;

  out.yaw = NormalizeAngle(cfg.yaw_sign * (euler.yaw - base_yaw) + cfg.yaw_offset_rad);
  out.pitch = NormalizeAngle(cfg.pitch_sign * (euler.pitch - base_pitch) + cfg.pitch_offset_rad);
  return true;
}

}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__GIMBAL_ATTITUDE_HPP_
