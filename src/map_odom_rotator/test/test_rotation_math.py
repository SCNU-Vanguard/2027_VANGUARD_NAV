"""旋转数学的离线单元测试（不需要 ROS 图）。

跑法：colcon test --packages-select map_odom_rotator
  或：python3 -m pytest test/
"""
import math

import pytest
from geometry_msgs.msg import Quaternion

from map_odom_rotator.map_odom_rotator_node import (
    quat_multiply,
    quat_to_yaw,
    wrap_pi,
    yaw_to_quat,
)


def test_yaw_quat_roundtrip():
    for deg in (-179.0, -90.0, -1.0, 0.0, 1.0, 45.0, 90.0, 179.0):
        yaw = math.radians(deg)
        assert math.degrees(quat_to_yaw(yaw_to_quat(yaw))) == pytest.approx(deg, abs=1e-9)


def test_offset_premultiply_adds_yaw():
    """T_new = Rz(offset) * T_base  =>  新 yaw = 基准 yaw + offset。"""
    for base_deg in (-120.0, 0.0, 10.0, 170.0):
        for offset_deg in (-5.0, -1.0, 1.0, 5.0):
            base = yaw_to_quat(math.radians(base_deg))
            offset = yaw_to_quat(math.radians(offset_deg))
            got = math.degrees(quat_to_yaw(quat_multiply(offset, base)))
            want = base_deg + offset_deg
            # 折到 [-180, 180) 再比
            assert math.degrees(wrap_pi(math.radians(got))) == pytest.approx(want, abs=1e-9)


def test_identity_multiply():
    ident = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    q = yaw_to_quat(math.radians(33.0))
    out = quat_multiply(ident, q)
    assert (out.x, out.y, out.z, out.w) == pytest.approx((q.x, q.y, q.z, q.w), abs=1e-12)


def test_wrap_pi():
    assert math.degrees(wrap_pi(math.radians(190.0))) == pytest.approx(-170.0, abs=1e-9)
    assert math.degrees(wrap_pi(math.radians(-190.0))) == pytest.approx(170.0, abs=1e-9)
    assert wrap_pi(math.radians(10.0)) == pytest.approx(math.radians(10.0), abs=1e-12)


def test_accumulation_does_not_drift():
    """累加 360 个 1° 应该回到 0（验证 wrap 后没有精度累积）。"""
    yaw = 0.0
    for _ in range(360):
        yaw = wrap_pi(yaw + math.radians(1.0))
    assert math.degrees(yaw) == pytest.approx(0.0, abs=1e-6)
