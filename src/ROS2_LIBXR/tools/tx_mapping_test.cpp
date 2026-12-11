// /cmd_vel、/gimbal_telec_state → 云台板下行载荷的映射单测。不接串口、不起 ROS。
//
// 覆盖两个在实车上一错就难查的点：vy 符号、未标记新鲜时映射为零。
// 另外覆盖 gimbal_quat → 关节角的解算（零位、符号、回绕）。
// 编译运行见 tools/build_selftest.sh

#include <cmath>
#include <cstdio>

#include "ros2_libxr/gimbal_attitude.hpp"
#include "ros2_libxr/tx_mapping.hpp"

using namespace rm_serial_driver;  // NOLINT

namespace
{
int g_failures = 0;

void Check(bool ok, const char * what)
{
  std::printf("%-52s %s\n", what, ok ? "PASS" : "FAIL");
  if (!ok)
  {
    ++g_failures;
  }
}

bool Near(double a, double b, double eps = 1e-6)
{
  return std::fabs(a - b) <= eps;
}

/// 绕 z 轴转 yaw（弧度）的四元数，Eigen 序 (x, y, z, w)
void YawQuat(double yaw, float & x, float & y, float & z, float & w)
{
  x = 0.0F;
  y = 0.0F;
  z = static_cast<float>(std::sin(0.5 * yaw));
  w = static_cast<float>(std::cos(0.5 * yaw));
}

/// 绕 y 轴转 pitch 的四元数
void PitchQuat(double pitch, float & x, float & y, float & z, float & w)
{
  x = 0.0F;
  y = static_cast<float>(std::sin(0.5 * pitch));
  z = 0.0F;
  w = static_cast<float>(std::cos(0.5 * pitch));
}

}  // namespace

int main()
{
  const TxMappingConfig cfg_default{};  // vy_sign=-1, w_sign=1

  // 1) 与 auto_aim_debug 一致：vx = linear.x，vy = -linear.y
  {
    TxMappingInput in;
    in.linear_x = 0.30;
    in.linear_y = 0.40;
    in.angular_z = 0.50;
    in.cmd_vel_fresh = true;
    auto out = BuildTx(in, cfg_default);
    Check(
      Near(out.chassis.vx, 0.30) && Near(out.chassis.vy, -0.40) && Near(out.chassis.w, 0.50),
      "1 直传 vx、vy 取反、w 直传");
  }

  // 2) /cmd_vel 超时 → 三轴全 0
  {
    TxMappingInput in;
    in.linear_x = 1.0;
    in.linear_y = 1.0;
    in.angular_z = 1.0;
    in.cmd_vel_fresh = false;  // 已超时
    auto out = BuildTx(in, cfg_default);
    Check(
      out.chassis.vx == 0.0F && out.chassis.vy == 0.0F && out.chassis.w == 0.0F,
      "2 未标记新鲜时映射为零");
  }

  // 3) 符号参数可翻
  {
    TxMappingConfig cfg;
    cfg.vy_sign = 1.0;
    cfg.w_sign = -1.0;
    TxMappingInput in;
    in.linear_y = 0.5;
    in.angular_z = 0.5;
    in.cmd_vel_fresh = true;
    auto out = BuildTx(in, cfg);
    Check(Near(out.chassis.vy, 0.5) && Near(out.chassis.w, -0.5), "3 vy_sign/w_sign 可翻转");
  }

  // 4) 伸缩标志原样透传
  {
    TxMappingInput in;
    in.telec_retracted = true;
    Check(BuildTx(in, cfg_default).telec == 1, "4 缩头 → gimbal_telec_state=1");
    in.telec_retracted = false;
    Check(BuildTx(in, cfg_default).telec == 0, "5 伸头 → gimbal_telec_state=0");
  }

  // ---- gimbal_quat → 关节角 ----
  {
    EulerAngles euler;
    float x = 0.0F, y = 0.0F, z = 0.0F, w = 1.0F;
    Check(
      QuatToEuler(x, y, z, w, euler) && Near(euler.yaw, 0.0) && Near(euler.pitch, 0.0),
      "6 单位四元数 → yaw=pitch=0");
  }

  {
    // 绕 z 转 30°，Eigen 序 (0,0,sin15°,cos15°)
    const double yaw = 30.0 * M_PI / 180.0;
    float x = 0.0F, y = 0.0F, z = 0.0F, w = 1.0F;
    YawQuat(yaw, x, y, z, w);
    EulerAngles euler;
    Check(
      QuatToEuler(x, y, z, w, euler) && Near(euler.yaw, yaw, 1e-5),
      "7 绕 z 30° → yaw=0.5236");
  }

  {
    const double pitch = 20.0 * M_PI / 180.0;
    float x = 0.0F, y = 0.0F, z = 0.0F, w = 1.0F;
    PitchQuat(pitch, x, y, z, w);
    EulerAngles euler;
    Check(
      QuatToEuler(x, y, z, w, euler) && Near(euler.pitch, pitch, 1e-5),
      "8 绕 y 20° → pitch=0.3491");
  }

  {
    EulerAngles euler;
    Check(!QuatToEuler(0.0F, 0.0F, 0.0F, 0.0F, euler), "9 零四元数被拒绝");
  }

  // 10) 上电零位：第一帧为 40°，之后 55° → 关节角 15°
  {
    GimbalAngleConfig cfg;  // zero_on_start = true
    GimbalAngleState st;
    GimbalJointState joint;
    EulerAngles first{0.0, 0.0, 40.0 * M_PI / 180.0};
    EulerAngles second{0.0, 0.0, 55.0 * M_PI / 180.0};
    const bool ok1 = UpdateGimbalJointState(first, st, cfg, joint);
    const bool first_zero = Near(joint.yaw, 0.0, 1e-9);
    const bool ok2 = UpdateGimbalJointState(second, st, cfg, joint);
    Check(
      ok1 && ok2 && first_zero && Near(joint.yaw, 15.0 * M_PI / 180.0, 1e-9),
      "10 上电零位：40°→0，55°→15°");
  }

  // 11) zero_on_start=false 时直接用绝对 yaw
  {
    GimbalAngleConfig cfg;
    cfg.zero_on_start = false;
    GimbalAngleState st;
    GimbalJointState joint;
    EulerAngles e{0.0, 0.0, 40.0 * M_PI / 180.0};
    const bool ok = UpdateGimbalJointState(e, st, cfg, joint);
    Check(ok && Near(joint.yaw, 40.0 * M_PI / 180.0), "11 上电零位关闭 → 直接用绝对 yaw");
  }

  // 12) 越界回绕：190° → -170°
  {
    Check(Near(NormalizeAngle(190.0 * M_PI / 180.0), -170.0 * M_PI / 180.0, 1e-9),
      "12 190° 归一化到 -170°");
  }

  // 13) yaw_sign / yaw_offset 生效
  {
    GimbalAngleConfig cfg;
    cfg.zero_on_start = false;
    cfg.yaw_sign = -1.0;
    cfg.yaw_offset_rad = 10.0 * M_PI / 180.0;
    GimbalAngleState st;
    GimbalJointState joint;
    EulerAngles e{0.0, 0.0, 30.0 * M_PI / 180.0};
    const bool ok = UpdateGimbalJointState(e, st, cfg, joint);
    Check(ok && Near(joint.yaw, -20.0 * M_PI / 180.0), "13 yaw_sign=-1、offset=+10° → -20°");
  }

  std::printf("\n%s\n", g_failures == 0 ? "ALL PASS" : "有失败项");
  return g_failures == 0 ? 0 : 1;
}
