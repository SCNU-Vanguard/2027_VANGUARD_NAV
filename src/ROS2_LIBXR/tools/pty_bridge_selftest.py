#!/usr/bin/env python3
"""不开实车、不插板子的串口桥端到端自检。

用一对伪终端（pty）冒充云台板的 USB CDC，验证四件事：

1. `/cmd_vel` 真的变成了 `chassis_data` 帧，且数值 / 符号与 `vy_sign` 一致；
2. `/gimbal_telec_state` 原样透传到 `gimbal_telec_state` 帧；
3. `/cmd_vel` 停发后速度归零（固件 100 ms 超时保护）；
4. 上行方向：往串口写一帧 `gimbal_quat`，能变成导航要的 `gimbal_yaw` TF
   （同时也会发 `serial/gimbal_joint_state`）。

组帧函数的 CRC8 / CRC32 不是自己编的：脚本启动时会拿 libxr 真实打出来的
参考帧（`tools/frame_roundtrip.cpp` 的 DumpHex）逐字节比对，不一致直接退出。

用法（先 colcon build 并 source 工作区，需要 /dev/pts）：

    python3 src/ROS2_LIBXR/tools/pty_bridge_selftest.py

节点用 `zero_on_start:=false` 起，这样发进去的四元数是绝对角，便于断言。
"""

import math
import os
import struct
import subprocess
import sys
import time
import zlib

PACKET_PREFIX = 0x5A
# 头 16B：prefix(1) + len(3, LE) + topic_crc32(4, LE) + ts_us(6, LE) + version(1) + crc8(1)
HEADER_SIZE = 16
TAIL_SIZE = 1  # 帧尾 payload CRC8

TEST_VX = 1.25
TEST_VY = -0.5  # /cmd_vel 的 linear.y；vy_sign=-1 时线上应为 +0.5
TEST_W = 0.75
TEST_YAW_DEG = 90.0

# libxr 打出的参考帧（ts=0），用来校验下面的 Python 组帧实现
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


def build_frame(name, payload, ts_us=0, version=1):
    header = bytearray()
    header.append(PACKET_PREFIX)
    header += len(payload).to_bytes(3, "little")
    header += struct.pack("<I", topic_crc32(name))
    header += ts_us.to_bytes(6, "little")
    header.append(version)
    header.append(crc8(header))  # 头 CRC8 覆盖前 15 字节
    body = bytes(header) + payload
    return body + bytes([crc8(body)])


def check_packer():
    for name, (payload, expect) in REFERENCE_FRAMES.items():
        got = build_frame(name, payload).hex().upper()
        if got != expect:
            print(f"[self-test] 组帧实现与 libxr 不一致：{name}")
            print(f"            期望 {expect}")
            print(f"            实际 {got}")
            return False
    print(f"[self-test] 组帧校验通过（{len(REFERENCE_FRAMES)} 个话题与 libxr 逐字节一致）")
    return True


def parse_frames(buf):
    """从字节流里取出完整帧，返回 ([(name_crc, payload), ...], 剩余字节)。"""
    frames = []
    while len(buf) >= HEADER_SIZE + TAIL_SIZE:
        idx = buf.find(bytes([PACKET_PREFIX]))
        if idx < 0:
            return frames, b""
        buf = buf[idx:]
        if len(buf) < HEADER_SIZE + TAIL_SIZE:
            break
        data_len = buf[1] | (buf[2] << 8) | (buf[3] << 16)
        crc32 = struct.unpack_from("<I", buf, 4)[0]
        total = HEADER_SIZE + data_len + TAIL_SIZE
        if len(buf) < total:
            break
        frames.append((crc32, buf[HEADER_SIZE:HEADER_SIZE + data_len]))
        buf = buf[total:]
    return frames, buf


class Bridge:
    """起节点 + 读写伪串口。"""

    def __init__(self):
        self.master_fd, slave_fd = os.openpty()
        self.slave_path = os.ttyname(slave_fd)
        self.buf = b""
        os.set_blocking(self.master_fd, False)
        print(f"[self-test] 伪串口：{self.slave_path}")
        self.node = subprocess.Popen(
            [
                "ros2", "run", "ros2_libxr", "ros2_libxr_node",
                "--ros-args",
                "-p", f"serial_device:={self.slave_path}",
                # 关掉上电零位，这样串口里写进去的四元数就是绝对角，便于断言
                "-p", "zero_on_start:=false",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        self.slave_fd = slave_fd

    def drain(self, duration):
        """收 duration 秒的字节，返回这期间解析出的帧。"""
        frames = []
        deadline = time.time() + duration
        while time.time() < deadline:
            try:
                chunk = os.read(self.master_fd, 8192)
            except BlockingIOError:
                chunk = b""
            if chunk:
                self.buf += chunk
            new, self.buf = parse_frames(self.buf)
            frames.extend(new)
            time.sleep(0.02)
        return frames

    def send(self, data):
        os.write(self.master_fd, data)

    def close(self):
        for pid in getattr(self, "_children", []):
            if pid.poll() is None:
                pid.terminate()
        self.node.terminate()
        try:
            self.node.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.node.kill()
        os.close(self.master_fd)
        os.close(self.slave_fd)

    def spawn(self, args):
        proc = subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self._children = getattr(self, "_children", []) + [proc]
        return proc


def publish_once(topic, msg_type, value):
    # -w 1：等到有订阅者再发，否则 --once 可能在发现完成前就把消息扔掉
    subprocess.run(
        ["ros2", "topic", "pub", "--once", "-w", "1", topic, msg_type, value],
        check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=15,
    )


def latest(frames, name):
    crc = topic_crc32(name)
    hits = [p for c, p in frames if c == crc]
    return hits[-1] if hits else None


def main():
    if not check_packer():
        return 1

    bridge = Bridge()
    failures = []

    def check(label, ok, detail=""):
        print(f"[self-test] {'PASS' if ok else 'FAIL'}  {label}{('  ' + detail) if detail else ''}")
        if not ok:
            failures.append(label)

    try:
        time.sleep(4.0)  # 等节点起来、串口线程打开设备
        if bridge.node.poll() is not None:
            print("[self-test] 节点已退出，输出：")
            print(bridge.node.stdout.read())
            return 1

        # ---- 1) 下行：cmd_vel + 伸缩标志 ----
        publish_once("/gimbal_telec_state", "std_msgs/msg/UInt8", "{data: 1}")

        pub = bridge.spawn([
            "ros2", "topic", "pub", "-r", "20", "-w", "1", "/cmd_vel", "geometry_msgs/msg/Twist",
            f"{{linear: {{x: {TEST_VX}, y: {TEST_VY}, z: 0.0}}, "
            f"angular: {{x: 0.0, y: 0.0, z: {TEST_W}}}}}",
        ])
        frames = bridge.drain(1.2)
        pub.terminate()

        chassis = latest(frames, "chassis_data")
        if chassis is None or len(chassis) != 12:
            check("chassis_data 帧", False, "没收到或长度不为 12")
        else:
            vx, vy, w = struct.unpack("<3f", chassis)
            ok = (
                abs(vx - TEST_VX) < 1e-4
                and abs(vy + TEST_VY) < 1e-4  # vy_sign=-1
                and abs(w - TEST_W) < 1e-4
            )
            check("chassis_data 数值/符号", ok, f"vx={vx:.3f} vy={vy:.3f} w={w:.3f}")

        telec = latest(frames, "gimbal_telec_state")
        check("gimbal_telec_state=1 透传", telec == b"\x01", f"载荷={telec!r}")

        # ---- 2) 伸缩标志回落 0 ----
        publish_once("/gimbal_telec_state", "std_msgs/msg/UInt8", "{data: 0}")
        frames = bridge.drain(0.6)
        telec = latest(frames, "gimbal_telec_state")
        check("gimbal_telec_state=0 透传", telec == b"\x00", f"载荷={telec!r}")

        # ---- 3) cmd_vel 停发后速度归零 ----
        frames = bridge.drain(1.0)
        chassis = latest(frames, "chassis_data")
        if chassis is None:
            check("cmd_vel 超时归零", False, "没收到 chassis_data")
        else:
            vx, vy, w = struct.unpack("<3f", chassis)
            check(
                "cmd_vel 超时归零",
                abs(vx) < 1e-6 and abs(vy) < 1e-6 and abs(w) < 1e-6,
                f"vx={vx:.3f} vy={vy:.3f} w={w:.3f}",
            )

        # ---- 4) 上行：写一帧 gimbal_quat（yaw=90°）→ 导航要的 gimbal_yaw TF ----
        quat = struct.pack("<4f", 0.0, 0.0, 0.7071068, 0.7071068)
        frame = build_frame("gimbal_quat", quat, ts_us=int(time.time() * 1e6) & 0xFFFFFFFFFFFF)

        echo = subprocess.Popen(
            ["ros2", "topic", "echo", "--once", "/serial/gimbal_joint_state",
             "--field", "position"],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
        )
        deadline = time.time() + 6.0
        out = ""
        while time.time() < deadline:
            bridge.send(frame)
            time.sleep(0.05)
            if echo.poll() is not None:
                out = echo.stdout.read() or ""
                break
        if echo.poll() is None:
            echo.kill()
            echo.wait()
            out = echo.stdout.read() or ""

        values = [float(x) for x in out.replace("[", " ").replace("]", " ").split() if _is_num(x)]
        ok = len(values) >= 2 and abs(values[0] - math.pi / 2) < 1e-2 and abs(values[1]) < 1e-2
        check("gimbal_quat → joint_state(yaw=90°)", ok, f"position={values}")

        # ---- 5) 同一帧也必须变成 chassis → gimbal_yaw 的 TF ----
        tf_out = ""
        try:
            tf_out = subprocess.run(
                ["ros2", "topic", "echo", "--once", "/tf"],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, timeout=8,
            ).stdout
        except subprocess.TimeoutExpired:
            tf_out = ""
        has_frame = "child_frame_id: gimbal_yaw" in tf_out
        frame_ok = "frame_id: chassis" in tf_out
        check("gimbal_quat → TF chassis→gimbal_yaw", has_frame and frame_ok)
    finally:
        bridge.close()

    print()
    if failures:
        print(f"[self-test] 有 {len(failures)} 项失败：" + "、".join(failures))
        return 1
    print("[self-test] 全部通过")
    return 0


def _is_num(text):
    try:
        float(text)
        return True
    except ValueError:
        return False


if __name__ == "__main__":
    sys.exit(main())
