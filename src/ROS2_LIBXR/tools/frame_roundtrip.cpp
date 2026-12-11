// 不接硬件验证「ROS2 侧发出去的字节，云台板能不能解出来」。
//
// 用与固件完全相同的 libxr，把下行载荷（chassis_data / gimbal_telec_state）打成帧，
// 再用 Topic::Server 解回来，核对帧长、话题 CRC32 和字段。载荷定义直接 include
// 节点用的头文件，这样 gimbal_board_types.hpp 里的 static_assert 也在自检里被编译到。
//
// 编译运行见 tools/build_selftest.sh

#include <cstdio>
#include <cstring>

#include "libxr.hpp"
#include "message.hpp"
#include "ros2_libxr/gimbal_board_types.hpp"

using namespace rm_serial_driver;  // NOLINT

namespace
{
int g_failures = 0;

/// 回调上下文：解出来的值 + 是否命中
template <typename T>
struct Ctx
{
  T value{};
  bool hit = false;
};

template <typename T>
void RoundTrip(const char * name, T tx)
{
  auto topic = LibXR::Topic::CreateTopic<T>(name);

  Ctx<T> ctx;
  auto cb = LibXR::Topic::Callback::Create(
    [](bool, void * raw, const LibXR::Topic::MessageView<T> & msg)
    {
      auto * self = static_cast<Ctx<T> *>(raw);
      if (msg.data != nullptr)
      {
        self->value = *msg.data;
        self->hit = true;
      }
    },
    static_cast<void *>(&ctx));
  topic.RegisterCallback(cb);

  uint8_t frame[256] = {0};  // 最大帧 = 17 + 117(robot_game_ref)
  auto err = topic.PackRaw(
    LibXR::ConstRawData{&tx, sizeof(tx)}, LibXR::RawData{frame, sizeof(frame)});
  if (err != LibXR::ErrorCode::OK)
  {
    std::printf("%-20s PackRaw 失败\n", name);
    ++g_failures;
    return;
  }

  const size_t total = LibXR::Topic::PACK_BASE_SIZE + sizeof(tx);
  uint32_t crc = 0;
  std::memcpy(&crc, frame + 4, sizeof(crc));
  std::printf(
    "%-20s 帧长 %3zu（头 %zu + 载荷 %2zu）  crc32=0x%08X", name, total,
    LibXR::Topic::PACK_BASE_SIZE, sizeof(tx), crc);

  LibXR::Topic::Server server(256);
  auto handle = LibXR::Topic::Find(name);
  if (handle == nullptr)
  {
    std::printf("  Find 失败\n");
    ++g_failures;
    return;
  }
  server.Register(handle);
  server.ParseData(LibXR::ConstRawData{frame, total});

  const bool ok = ctx.hit && std::memcmp(&ctx.value, &tx, sizeof(T)) == 0;
  std::printf("  %s\n", ok ? "PASS" : "FAIL");
  if (!ok)
  {
    ++g_failures;
  }
}

/// 以固定时间戳打包并打印十六进制。
/// 用途：让 tools/pty_bridge_selftest.py 里的 Python 组帧函数能对准 libxr 的真实输出，
/// 否则「Python 自己组帧、Python 自己解」是自证，验不出 CRC 算法抄错。
template <typename T>
void DumpHex(const char * name, T tx)
{
  auto topic = LibXR::Topic::CreateTopic<T>(name);

  uint8_t frame[256] = {0};
  auto err = topic.PackRaw(
    LibXR::ConstRawData{&tx, sizeof(tx)}, LibXR::RawData{frame, sizeof(frame)},
    LibXR::MicrosecondTimestamp{0});
  if (err != LibXR::ErrorCode::OK)
  {
    std::printf("%-20s PackRaw 失败\n", name);
    ++g_failures;
    return;
  }

  const size_t total = LibXR::Topic::PACK_BASE_SIZE + sizeof(tx);
  std::printf("%-20s ts=0 HEX ", name);
  for (size_t i = 0; i < total; ++i)
  {
    std::printf("%02X", frame[i]);
  }
  std::printf("\n");
}

}  // namespace

int main()
{
  LibXR::PlatformInit();

  std::printf(
    "载荷尺寸：chassis_data=%zu telec=%zu quat=%zu vec3=%zu referee=%zu\n\n",
    sizeof(HostChassisTarget), sizeof(GimbalTelecState), sizeof(QuaternionPayload),
    sizeof(Vector3Payload), sizeof(RefereePackRaw));

  // 1) 底盘速度：12 字节
  RoundTrip("chassis_data", HostChassisTarget{1.25F, -0.5F, 0.75F});

  // 2) 伸缩标志：1 字节
  RoundTrip("gimbal_telec_state", static_cast<GimbalTelecState>(1));

  // 3) 接收方向同样验一遍（同一套帧格式）
  RoundTrip("gimbal_quat", QuaternionPayload{0.0F, 0.0F, 0.7071068F, 0.7071068F});
  RoundTrip("gimbal_gyro", Vector3Payload{0.1F, -0.2F, 0.3F});
  RefereePackRaw referee{};
  referee.bytes[0] = 0x11;
  referee.bytes[116] = 0x22;
  RoundTrip("robot_game_ref", referee);

  std::printf("\n固定时间戳的帧（供 Python 组帧函数对表）：\n");
  DumpHex("chassis_data", HostChassisTarget{1.25F, -0.5F, 0.75F});
  DumpHex("gimbal_quat", QuaternionPayload{0.0F, 0.0F, 0.7071068F, 0.7071068F});
  DumpHex("gimbal_telec_state", static_cast<GimbalTelecState>(1));

  std::printf("\n%s\n", g_failures == 0 ? "ALL PASS" : "有失败项");
  return g_failures == 0 ? 0 : 1;
}
