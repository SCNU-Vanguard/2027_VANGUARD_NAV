"""Velocity arbitration independent of ROS, using monotonic heartbeat deadlines."""

import math


class VelocityGate:
    def __init__(self, command_timeout=0.5, velocity_timeout=0.3):
        self.command_timeout = command_timeout
        self.velocity_timeout = velocity_timeout
        self.command_time = None
        self.velocity_time = None
        self.enabled = False
        self.multiplier = 0.0
        self.velocity = None

    def command(self, enabled, multiplier, now):
        previous_enabled = self.enabled
        self.enabled = enabled and math.isfinite(multiplier) and 0 < multiplier <= 1
        self.multiplier = multiplier if self.enabled else 0.0
        self.command_time = now
        # Never replay a command received before the last stop/re-enable boundary.
        if not self.enabled or not previous_enabled:
            self.velocity = None
            self.velocity_time = None

    def input(self, velocity, now):
        if self.enabled and all(math.isfinite(value) for value in velocity):
            self.velocity = tuple(velocity)
            self.velocity_time = now
        else:
            self.velocity = None
            self.velocity_time = None

    def output(self, now):
        if (self.command_time is None
                or not 0 <= now - self.command_time <= self.command_timeout
                or (self.velocity_time is not None
                    and not 0 <= now - self.velocity_time <= self.velocity_timeout)):
            # Require a new heartbeat AND a new velocity after a timeout.
            self.enabled = False
            self.velocity = None
            return (0.0,) * 6
        if not self.enabled or self.velocity is None:
            return (0.0,) * 6
        return tuple(value * self.multiplier for value in self.velocity)
