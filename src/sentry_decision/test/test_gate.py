import math

from sentry_decision.gate import VelocityGate


def test_requires_decision_and_velocity_then_scales_all_axes():
    gate = VelocityGate()
    assert gate.output(0) == (0,) * 6
    gate.input((1,) * 6, 0)
    gate.command(True, 0.21, 0)
    assert gate.output(0) == (0,) * 6
    gate.input((1,) * 6, 0.01)
    assert gate.output(0.02) == (0.21,) * 6


def test_decision_timeout_requires_new_velocity():
    gate = VelocityGate()
    gate.command(True, 0.7, 0)
    gate.input((1,) * 6, 0.4)
    assert gate.output(0.51) == (0,) * 6
    gate.command(True, 0.7, 0.52)
    assert gate.output(0.52) == (0,) * 6
    gate.input((1,) * 6, 0.53)
    assert gate.output(0.53) == (0.7,) * 6


def test_stop_resume_and_nonfinite_velocity_do_not_replay():
    gate = VelocityGate()
    gate.command(True, 1.0, 0)
    gate.input((1,) * 6, 0)
    gate.command(False, 0.0, 0.1)
    gate.command(True, 1.0, 0.2)
    assert gate.output(0.2) == (0,) * 6
    gate.input((math.nan,) * 6, 0.2)
    assert gate.output(0.2) == (0,) * 6
    gate.command(True, math.nan, 0.3)
    assert gate.output(0.3) == (0,) * 6


def test_velocity_timeout_and_clock_pause_do_not_leave_latched_motion():
    gate = VelocityGate()
    gate.command(True, 1.0, 0)
    gate.input((1,) * 6, 0)
    gate.command(True, 1.0, 0.4)
    assert gate.output(0.4) == (0,) * 6
    gate.command(True, 1.0, 0.41)
    assert gate.output(0.41) == (0,) * 6
