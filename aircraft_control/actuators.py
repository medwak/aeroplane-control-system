"""Hydraulic control-surface actuators with rate limits and failures."""
from .config import clamp


class Actuator:
    def __init__(self, name, limit, rate, tau, channels=2):
        self.name = name
        self.limit = limit
        self.rate = rate
        self.tau = tau
        self.channels = channels
        self.channels_ok = channels
        self.jammed = False
        self.position = 0.0
        self.command = 0.0

    def fail_channel(self):
        self.channels_ok = max(self.channels_ok - 1, 0)

    def jam(self):
        self.jammed = True

    @property
    def status(self):
        if self.jammed:
            return "JAMMED"
        if self.channels_ok == 0:
            return "LOST"
        if self.channels_ok < self.channels:
            return "DEGRADED"
        return "OK"

    def step(self, command, dt):
        self.command = clamp(command, -self.limit, self.limit)
        if self.jammed:
            return self.position
        if self.channels_ok == 0:
            target, rate = 0.0, self.rate * 0.25      # surface floats back to neutral
        else:
            target = self.command
            rate = self.rate * (self.channels_ok / self.channels) ** 0.5
        desired = self.position + (target - self.position) * min(dt / self.tau, 1.0)
        self.position += clamp(desired - self.position, -rate * dt, rate * dt)
        return self.position
