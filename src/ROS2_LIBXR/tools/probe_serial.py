#!/usr/bin/env python3
"""直接监听云台板串口，判定 gimbal_quat 是否收到、是否正确。

不依赖 ROS、不依赖 libxr、不依赖 pyserial —— 只用标准库 termios 裸读，
所以只要你对串口有读权限就能跑，也可以在节点没启动时单独验证下位机。

验证四件事：

1. 串口上到底有没有帧（有帧才说明波特率、设备口、固件发送都对）；
2. 帧的 CRC 是否全对（CRC 错了说明波特率/接线有问题，不是解析问题）；
3. gimbal_quat 的载荷长度是否 16 字节、四元数模长是否接近 1；
4. 解出来的 yaw / pitch / roll 是否有限、是否随云台转动而变。

用法：

    python3 src/ROS2_LIBXR/tools/probe_serial.py              # 自动找在发帧的口
    python3 src/ROS2_LIBXR/tools/probe_serial.py /dev/ttyACM1 # 指定口
    python3 src/ROS2_LIBXR/tools/probe_serial.py --selftest   # 不接硬件，自检解析器

注意：打开 CDC ACM 口通常会拉 DTR，不少固件会因此复位一次，
所以前 1~3 秒没数据是正常的，脚本默认等 5 秒。
"""

import math
import os
import select
import struct
import sys
import time
import zlib

PACKET_PREFIX = 0x5A
HEADER_SIZE = 16  # prefix(1) + len(3, LE) + topic_crc32(4, LE) + ts_us(6, LE) + version(1) + crc8(1)
TAIL_SIZE = 1  # 帧尾 payload CRC8
MAX_PAYLOAD = 512  # 超过这个长度一定是错帧，直接重找帧头
BAUDRATE = 115200

# 云台板固件实际会发的话题（名字必须与固件 SharedTopicClient 一致，线上是名字的 CRC32）
TOPIC_NAMES = [
    "gimbal_quat",
    "gimbal_gyro",
    "gimbal_accl",
    "robot_game_ref",
    # 下面是下行话题，板子不会发，但列出来便于识别「发错了话题」
    "chassis_data",
    "gimbal_telec_state",
    "target_euler",
    "fire_notify",
]

# 每个话题的期望载荷长度（None 表示不检查）
EXPECT_LEN = {
    "gimbal_quat": 16,
    "gimbal_gyro": 12,
    "gimbal_accl": 12,
    "robot_game_ref": 117,
    "chassis_data": 12,
    "gimbal_telec_state": 1,
    "target_euler": 36,
    "fire_notify": 1,
}

# libxr 真实打出的参考帧（ts=0），用来确认本文件的 CRC 实现与固件一致
REFERENCE_FRAMES = {
    "chassis_data": (
        struct.pack("<3f", 1.25, -0.5, 0.75),
        "5A0C000004F4494100000000000001500000A03F000000BF0000403F53",
    ),
    "gimbal_quat": (
        struct.pack("<4f", 0.0, 0.0, 0.7071068, 0.7071068),
        "5A100000CC7104BD000000000000015B0000000000000000F404353FF404353FE7",
    ),
    "gimbal_telec_state": (
        b"\x01",
        "5A010000E829CBE40000000000000163015E",
    ),
}


def _crc8_table():
    tab = list(range(256))
    for i in range(256):
        v = tab[i]
        for _ in range(8):
            v = (v >> 1) ^ 0x8C if v & 1 else v >> 1
        tab[i] = v
    return tab


CRC8_TAB = _crc8_table()


def crc8(data, init=0xFF):
    """libxr 的 CRC-8：初值 0xFF、反射多项式 0x8C、无末尾异或。"""
    c = init
    for b in data:
        c = CRC8_TAB[(c ^ b) & 0xFF]
    return c


def topic_crc32(name):
    """libxr 的话题标识：标准 CRC32 但不做末尾异或。"""
    return (zlib.crc32(name.encode()) ^ 0xFFFFFFFF) & 0xFFFFFFFF


CRC_TO_NAME = {topic_crc32(n): n for n in TOPIC_NAMES}


def build_frame(name, payload, ts_us=0, version=1):
    header = bytearray()
    header.append(PACKET_PREFIX)
    header += len(payload).to_bytes(3, "little")
    header += struct.pack("<I", topic_crc32(name))
    header += ts_us.to_bytes(6, "little")
    header.append(version)
    header.append(crc8(header))
    body = bytes(header) + payload
    return body + bytes([crc8(body)])


class FrameParser:
    """流式解帧：自己找帧头、校验两级 CRC，坏帧只丢 1 字节后重新同步。"""

    def __init__(self):
        self.buf = bytearray()
        self.bad_header = 0
        self.bad_tail = 0
        self.discarded = 0

    def push(self, data):
        """喂入新字节，返回 [(topic_crc32, ts_us, payload), ...]。"""
        self.buf += data
        out = []
        while len(self.buf) >= HEADER_SIZE + TAIL_SIZE:
            idx = self.buf.find(PACKET_PREFIX)
            if idx < 0:
                # 整段没有帧头，全丢
                self.discarded += len(self.buf)
                self.buf.clear()
                break
            if idx > 0:
                self.discarded += idx
                del self.buf[:idx]
            if len(self.buf) < HEADER_SIZE + TAIL_SIZE:
                break

            # 头 CRC8 覆盖前 15 字节
            if crc8(bytes(self.buf[:15])) != self.buf[15]:
                self.bad_header += 1
                del self.buf[:1]
                continue

            data_len = self.buf[1] | (self.buf[2] << 8) | (self.buf[3] << 16)
            if data_len > MAX_PAYLOAD:
                self.bad_header += 1
                del self.buf[:1]
                continue

            total = HEADER_SIZE + data_len + TAIL_SIZE
            if len(self.buf) < total:
                break  # 还没收全，等下一批

            body = bytes(self.buf[:HEADER_SIZE + data_len])
            if crc8(body) != self.buf[total - 1]:
                self.bad_tail += 1
                del self.buf[:1]
                continue

            topic_id = struct.unpack_from("<I", self.buf, 4)[0]
            ts_us = int.from_bytes(self.buf[8:14], "little")
            out.append((topic_id, ts_us, body[HEADER_SIZE:]))
            del self.buf[:total]
        return out


def quat_to_euler(qx, qy, qz, qw):
    """与节点 gimbal_attitude.hpp 的 QuatToEuler 完全一致（ZYX 顺序）。"""
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm <= 1e-6:
        return None
    nx, ny, nz, nw = qx / norm, qy / norm, qz / norm, qw / norm
    roll = math.atan2(2.0 * (nw * nx + ny * nz), 1.0 - 2.0 * (nx * nx + ny * ny))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (nw * ny - nz * nx))))
    yaw = math.atan2(2.0 * (nw * nz + nx * ny), 1.0 - 2.0 * (ny * ny + nz * nz))
    return roll, pitch, yaw


# --------------------------------------------------------------------------- #
# 串口
# --------------------------------------------------------------------------- #
def open_serial(path, baud=BAUDRATE):
    """裸 termios 打开串口：8N1、raw、非阻塞。返回 fd。"""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        import termios

        attrs = termios.tcgetattr(fd)
        attrs[0] = 0  # iflag: 关掉 XON/XOFF、CR 转换
        attrs[1] = 0  # oflag
        attrs[3] = 0  # lflag: 关掉回显、行缓冲
        attrs[2] = (attrs[2] & ~termios.CSIZE) | termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[2] &= ~(termios.PARENB | termios.CSTOPB)
        # termios expects a platform baud-rate constant (e.g. B115200), not
        # the integer 115200. Passing the latter yields EINVAL on Linux.
        speed = getattr(termios, f"B{baud}", None)
        if speed is None:
            raise ValueError(f"当前平台不支持波特率 {baud}")
        attrs[4] = attrs[5] = speed
        termios.tcsetattr(fd, termios.TCSANOW, attrs)

        # 有些固件要靠 DTR/RTS 拉高才开始发数据
        try:
            import fcntl

            bits = getattr(termios, "TIOCM_DTR", 0x002) | getattr(termios, "TIOCM_RTS", 0x004)
            fcntl.ioctl(fd, termios.TIOCMBIS, struct.pack("I", bits))
        except Exception:  # noqa: BLE001 - 拿不到就靠内核默认，不影响读取
            pass
    except Exception:
        os.close(fd)
        raise
    return fd


def list_ports():
    """列出可能的串口（按 cdc2 优先排序）。"""
    import glob

    ports = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*"))
    # 板子的共享话题挂在 usb_otg_hs_cdc2，Linux 上通常排第二，优先试 ACM1
    ports.sort(key=lambda p: (0 if p.endswith("ACM1") else 1, p))
    return ports


# --------------------------------------------------------------------------- #
# 采集与统计
# --------------------------------------------------------------------------- #
class Stats:
    def __init__(self):
        self.per_topic = {}  # name -> [count, min_len, max_len, bad_len]
        self.unknown = {}  # crc -> [count, last_len]
        self.quats = []  # [(ts_us, qx, qy, qz, qw)]
        self.raw_head = None  # 头几帧原始 hex，便于人工看

    def add(self, topic_id, ts_us, payload, window_len):
        name = CRC_TO_NAME.get(topic_id)
        if name is None:
            rec = self.unknown.setdefault(topic_id, [0, len(payload)])
            rec[0] += 1
            rec[1] = len(payload)
            return
        rec = self.per_topic.setdefault(name, [0, 0, 0, 0])
        rec[0] += 1
        rec[1] = min(rec[1], len(payload)) if rec[1] else len(payload)
        rec[2] = max(rec[2], len(payload))
        if EXPECT_LEN.get(name) is not None and len(payload) != EXPECT_LEN[name]:
            rec[3] += 1
        if name == "gimbal_quat" and len(payload) == 16:
            self.quats.append((ts_us,) + struct.unpack("<4f", payload))


def run(device, duration, parser, stats, verbose=False):
    fd = open_serial(device)
    print(f"[probe] 已打开 {device} @ {BAUDRATE} 8N1，采集 {duration:.1f} s"
          f"（前 1~3 s 可能因为 CDC 复位没有数据）")
    start = time.time()
    last_note = 0.0
    try:
        while time.time() - start < duration:
            r, _, _ = select.select([fd], [], [], 0.1)
            if not r:
                if not stats.per_topic and time.time() - start - last_note > 2.0:
                    last_note = time.time() - start
                    print("[probe] …… 还没有收到任何帧，继续等")
                continue
            try:
                data = os.read(fd, 4096)
            except BlockingIOError:
                continue
            if not data:
                continue
            if verbose:
                print(f"[raw] {data.hex().upper()}")
            for topic_id, ts_us, payload in parser.push(data):
                if stats.raw_head is None:
                    name = CRC_TO_NAME.get(topic_id, "?")
                    hdr = build_frame(CRC_TO_NAME.get(topic_id, "x"), payload, ts_us)
                    stats.raw_head = (name, len(payload), hdr.hex().upper()[:96])
                stats.add(topic_id, ts_us, payload, duration)
    finally:
        os.close(fd)


# --------------------------------------------------------------------------- #
# 自检（不接硬件）
# --------------------------------------------------------------------------- #
def selftest():
    ok = True

    # 1) 组帧实现必须和 libxr 逐字节一致
    for name, (payload, expect) in REFERENCE_FRAMES.items():
        got = build_frame(name, payload).hex().upper()
        if got != expect:
            print(f"[selftest] 组帧与 libxr 不一致：{name}\n  期望 {expect}\n  实际 {got}")
            ok = False
    print(f"[selftest] 组帧校验：{len(REFERENCE_FRAMES)} 个话题与 libxr 逐字节一致")

    # 2) 解析器：前面塞垃圾 + 一帧坏 CRC + 一帧截断，后面接 60 帧好帧
    parser = FrameParser()
    good_quat = struct.pack("<4f", 0.0, 0.0, 0.7071068, 0.7071068)
    stream = b"\x00\x11\x22\x5a\xff"  # 垃圾
    bad = bytearray(build_frame("gimbal_quat", good_quat))
    bad[-1] ^= 0xFF  # 打坏帧尾 CRC
    stream += bytes(bad)
    stream += build_frame("gimbal_quat", good_quat, ts_us=0)[:10]  # 截断帧
    expect_n = 0
    for _ in range(60):
        stream += build_frame("gimbal_quat", good_quat, ts_us=expect_n)
        stream += build_frame("gimbal_gyro", struct.pack("<3f", 0.1, 0.2, 0.3))
        expect_n += 1

    frames = []
    for i in range(0, len(stream), 7):  # 故意用不整齐的分块喂，模拟真实串口抖动
        frames += parser.push(stream[i:i + 7])

    quats = [f for f in frames if f[0] == topic_crc32("gimbal_quat")]
    gyros = [f for f in frames if f[0] == topic_crc32("gimbal_gyro")]
    if len(quats) != 60 or len(gyros) != 60:
        print(f"[selftest] 解帧数量不对：quat={len(quats)} gyro={len(gyros)}（应各 60）")
        ok = False
    if parser.bad_tail != 1:
        print(f"[selftest] 坏帧尾计数不对：{parser.bad_tail}（应为 1）")
        ok = False
    print(f"[selftest] 解析器：quat={len(quats)} gyro={len(gyros)} 坏头={parser.bad_header} "
          f"坏尾={parser.bad_tail} 丢弃字节={parser.discarded}")

    # 3) 四元数 → 欧拉角：绕 z 转 90° 应得到 yaw=90°
    e = quat_to_euler(*struct.unpack("<4f", good_quat))
    if e is None or abs(e[2] - math.pi / 2) > 1e-4:
        print(f"[selftest] 欧拉分解错误：{e}")
        ok = False
    else:
        print(f"[selftest] 欧拉分解：yaw={math.degrees(e[2]):.2f}° pitch={math.degrees(e[1]):.2f}° "
              f"roll={math.degrees(e[0]):.2f}°（期望 yaw=90°）")

    print("[selftest] " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


# --------------------------------------------------------------------------- #
# 报告
# --------------------------------------------------------------------------- #
def _pad(text, width, align="<"):
    """按显示宽度补空格：中日韩字符算 2 格，否则中文列会歪。"""
    import unicodedata

    w = sum(2 if unicodedata.east_asian_width(ch) in "WF" else 1 for ch in text)
    fill = " " * max(0, width - w)
    return (text + fill) if align == "<" else (fill + text)


def report(stats, parser, duration):
    print()
    print("=" * 64)
    if not stats.per_topic and not stats.unknown:
        print("没有收到任何合法帧。")
        print(f"  坏帧头 {parser.bad_header} / 坏帧尾 {parser.bad_tail} / 丢弃字节 {parser.discarded}")
        if parser.discarded or parser.bad_header:
            print("  → 有字节进来但 CRC 不对：检查波特率（固件是不是 115200）、TX/RX 是否接反。")
        else:
            print("  → 完全没字节：确认选对了口（板子有 2 个 CDC，共享话题在 cdc2）、")
            print("     固件是否真的在发、换个 /dev/ttyACMn 再试。")
        return 1

    print(f"{_pad('话题', 20)}{_pad('帧数', 8, '>')}{_pad('速率', 10, '>')}"
          f"{_pad('载荷长度', 10, '>')}  备注")
    total = 0
    for name, rec in sorted(stats.per_topic.items(), key=lambda kv: -kv[1][0]):
        cnt, lo, hi, bad_len = rec
        total += cnt
        length = f"{lo}" if lo == hi else f"{lo}~{hi}"
        note = ""
        if bad_len:
            note = f"⚠ {bad_len} 帧长度与预期 {EXPECT_LEN.get(name)} 不符"
        print(f"{_pad(name, 20)}{_pad(str(cnt), 8, '>')}{_pad(f'{cnt / duration:.1f}Hz', 10, '>')}"
              f"{_pad(length, 10, '>')}  {note}")
    for crc, (cnt, ln) in stats.unknown.items():
        label = "未知 CRC 0x%08X" % crc
        print(f"{_pad(label, 20)}{_pad(str(cnt), 8, '>')}{_pad(f'{cnt / duration:.1f}Hz', 10, '>')}"
              f"{_pad(str(ln), 10, '>')}  ← 想不出名字就对比固件 SharedTopicClient 的话题表")
    print(f"{_pad('合计', 20)}{_pad(str(total), 8, '>')}"
          f"{_pad(f'{total / duration:.1f}Hz', 10, '>')}")
    print(f"坏帧：头 CRC {parser.bad_header}，帧尾 CRC {parser.bad_tail}，丢弃 {parser.discarded} 字节")

    if stats.raw_head:
        name, ln, hexs = stats.raw_head
        print(f"\n首帧样例（{name}, {ln}B）：{hexs}…")

    # ---------------- gimbal_quat 判定 ----------------
    print()
    quats = stats.quats
    if not quats:
        print("❌ 没有收到 gimbal_quat 帧 —— 四元数收不到，导航的 chassis→gimbal_yaw 不会有数据。")
        if "gimbal_quat" not in stats.per_topic:
            print("   其它话题能收到说明链路是通的，问题只在话题名/长度上：")
            print("   核对固件 SharedTopicClient 里是否登记了 gimbal_quat，以及载荷是不是 16 字节。")
        return 1

    norms = [math.sqrt(q[1] ** 2 + q[2] ** 2 + q[3] ** 2 + q[4] ** 2) for q in quats]
    bad_norm = [n for n in norms if not (0.9 <= n <= 1.1)]
    all_zero = all(abs(v) < 1e-9 for q in quats for v in q[1:])
    nans = sum(1 for q in quats for v in q[1:] if not math.isfinite(v))

    first, last = quats[0], quats[-1]
    print(f"gimbal_quat：{len(quats)} 帧，{len(quats) / duration:.1f} Hz")
    print(f"  首帧 (x,y,z,w) = ({first[1]: .6f}, {first[2]: .6f}, {first[3]: .6f}, {first[4]: .6f})")
    print(f"  末帧 (x,y,z,w) = ({last[1]: .6f}, {last[2]: .6f}, {last[3]: .6f}, {last[4]: .6f})")
    print(f"  模长 min={min(norms):.6f} max={max(norms):.6f}")
    if nans:
        print(f"  ⚠ 含 {nans} 个 NaN/Inf 分量")

    e = quat_to_euler(last[1], last[2], last[3], last[4])
    if e:
        print(f"  末帧欧拉角（ZYX）：roll={math.degrees(e[0]): .2f}°  "
              f"pitch={math.degrees(e[1]): .2f}°  yaw={math.degrees(e[2]): .2f}°")

    # 姿态是否在变化（静止时不变是正常的，只是提示）
    span = [max(q[i] for q in quats) - min(q[i] for q in quats) for i in range(1, 5)]
    if max(span) < 1e-6:
        print("  提示：这段时间内四元数完全不变（云台静止或板子未动，属正常）")

    print()
    if all_zero:
        print("❌ gimbal_quat 载荷全零：话题名对了但固件没填数据（AHRS 未初始化？）")
        return 1
    if nans:
        print("❌ 四元数含 NaN/Inf：固件侧的姿态解算有问题")
        return 1
    if bad_norm:
        print(f"❌ 模长偏离 1（{len(bad_norm)}/{len(norms)} 帧超 0.9~1.1）："
              f"字节序或 (x,y,z,w) 顺序可能不对")
        return 1
    print("✅ 收到正确的四元数：帧 CRC 全对，载荷 16 字节，模长接近 1。")
    print()
    print("下一步用节点验证它是真的变成导航要的 TF：")
    print(f"  ros2 run ros2_libxr ros2_libxr_node --ros-args -p serial_device:={stats.device}")
    print("  ros2 run tf2_ros tf2_echo chassis gimbal_yaw     # 应有随云台转动的 yaw")
    print("  ros2 topic echo /serial/gimbal_joint_state       # 两轴关节角")
    return 0


def main(argv):
    if "--selftest" in argv:
        return selftest()

    duration = 5.0
    verbose = False
    device = None
    i = 1
    while i < len(argv):
        a = argv[i]
        if a in ("-h", "--help"):
            print(__doc__)
            return 0
        elif a == "--raw":
            verbose = True
        elif a.startswith("--duration"):
            if "=" in a:
                duration = float(a.split("=", 1)[1])
            else:
                i += 1
                duration = float(argv[i])
        elif a.startswith("-"):
            print(f"未知参数 {a}")
            return 2
        else:
            device = a
        i += 1

    parser = FrameParser()
    stats = Stats()

    if device is None:
        ports = list_ports()
        if not ports:
            print("没有找到 /dev/ttyACM* 或 /dev/ttyUSB*。")
            print("  确认板子插好、lsusb 能看到 1d50:6199，且 cdc_acm 已生成 tty 节点。")
            return 1
        print(f"[probe] 候选串口：{', '.join(ports)}")
        chosen = None
        for p in ports:
            print(f"[probe] 试 {p} ……")
            stats = Stats()
            parser = FrameParser()
            try:
                run(p, min(2.0, duration), parser, stats, verbose=False)
            except Exception as exc:  # noqa: BLE001 - 没权限/被占用都跳过
                print(f"[probe] {p} 打不开：{exc}")
                continue
            if stats.per_topic:
                chosen = p
                break
        if chosen is None:
            print("所有候选串口都没有收到合法帧。")
            return report(stats, parser, 1.0)
        device = chosen
        duration = max(duration - 2.0, 2.0)
        print(f"[probe] {device} 上有帧，继续采集")
        parser = FrameParser()
        stats = Stats()

    try:
        run(device, duration, parser, stats, verbose)
    except PermissionError:
        print(f"没有权限打开 {device}：把用户加进 dialout 组（sudo usermod -aG dialout $USER）后重新登录。")
        return 1
    except FileNotFoundError:
        print(f"{device} 不存在。")
        return 1

    stats.device = device
    return report(stats, parser, duration)


if __name__ == "__main__":
    sys.exit(main(sys.argv))
