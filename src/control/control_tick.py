from __future__ import annotations

import time
from dataclasses import dataclass

from .motion_command import MotionCommand


@dataclass
class ControlTickConfig:
    send_interval: float = 0.1
    red_stop_interval: float = 0.3


@dataclass
class ControlTickDecision:
    should_send: bool
    tx_status: str = "skipped"
    repeat_interval: float = 0.0


class ControlTick:
    def __init__(self, config: ControlTickConfig | None = None):
        self.config = config or ControlTickConfig()
        self.last_sent: str | None = None
        self.last_send_time = 0.0

    def reset(self) -> None:
        self.last_sent = None
        self.last_send_time = 0.0

    def evaluate(self, command_text: str, motion: MotionCommand, now: float | None = None) -> ControlTickDecision:
        current_time = time.monotonic() if now is None else now
        repeat_interval = self._repeat_interval(command_text, motion)
        should_send = command_text != self.last_sent or current_time - self.last_send_time >= repeat_interval
        if not should_send:
            return ControlTickDecision(should_send=False, repeat_interval=repeat_interval)
        return ControlTickDecision(should_send=True, tx_status="pending", repeat_interval=repeat_interval)

    def mark_sent(self, command_text: str, now: float | None = None) -> None:
        self.last_sent = command_text
        self.last_send_time = time.monotonic() if now is None else now

    def _repeat_interval(self, command_text: str, motion: MotionCommand) -> float:
        if motion.mode == "RED_STOP" and command_text.strip().upper() == "S":
            return self.config.red_stop_interval
        return self.config.send_interval
