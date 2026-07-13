from __future__ import annotations

import time
from dataclasses import dataclass

from .motion_command import MotionCommand


@dataclass
class ControlTickConfig:
    send_interval: float = 0.1
    red_stop_interval: float = 0.3
    lane_keepalive_interval: float = 0.25
    lane_speed_delta: int = 25
    lane_angle_delta: int = 3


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
        command_text = self._normalize(command_text)
        elapsed = current_time - self.last_send_time
        repeat_interval = self._repeat_interval(command_text, motion)

        if self.last_sent is None:
            return ControlTickDecision(should_send=True, tx_status="pending", repeat_interval=repeat_interval)

        if self._is_stop(command_text):
            should_send = command_text != self.last_sent or elapsed >= repeat_interval
            if not should_send:
                return ControlTickDecision(should_send=False, repeat_interval=repeat_interval)
            return ControlTickDecision(should_send=True, tx_status="pending", repeat_interval=repeat_interval)

        if command_text == self.last_sent:
            if elapsed < repeat_interval:
                return ControlTickDecision(should_send=False, repeat_interval=repeat_interval)
            return ControlTickDecision(should_send=True, tx_status="pending", repeat_interval=repeat_interval)

        if elapsed < self.config.send_interval:
            return ControlTickDecision(should_send=False, repeat_interval=repeat_interval)

        if self._is_small_lane_adjustment(command_text, motion) and elapsed < self.config.lane_keepalive_interval:
            return ControlTickDecision(should_send=False, repeat_interval=self.config.lane_keepalive_interval)

        return ControlTickDecision(should_send=True, tx_status="pending", repeat_interval=repeat_interval)

    def mark_sent(self, command_text: str, now: float | None = None) -> None:
        self.last_sent = self._normalize(command_text)
        self.last_send_time = time.monotonic() if now is None else now

    def _repeat_interval(self, command_text: str, motion: MotionCommand) -> float:
        if motion.mode == "RED_STOP" and command_text.strip().upper() == "S":
            return self.config.red_stop_interval
        if self._is_lane_motion(command_text, motion):
            return self.config.lane_keepalive_interval
        return self.config.send_interval

    def _is_small_lane_adjustment(self, command_text: str, motion: MotionCommand) -> bool:
        if not self._is_lane_motion(command_text, motion) or self.last_sent is None:
            return False
        current = self._parse_drive(command_text)
        previous = self._parse_drive(self.last_sent)
        if current is None or previous is None:
            return False
        speed, lateral, turn = current
        last_speed, last_lateral, last_turn = previous
        return (
            abs(speed - last_speed) < self.config.lane_speed_delta
            and abs(lateral - last_lateral) < self.config.lane_speed_delta
            and abs(turn - last_turn) < self.config.lane_angle_delta
        )

    @staticmethod
    def _normalize(command_text: str) -> str:
        return " ".join(command_text.strip().upper().split())

    @staticmethod
    def _is_stop(command_text: str) -> bool:
        return ControlTick._normalize(command_text) == "S"

    @staticmethod
    def _is_lane_motion(command_text: str, motion: MotionCommand) -> bool:
        mode = (motion.mode or "").upper()
        if mode not in {"TRACK", "GREEN_GO", "YELLOW_SLOW", "UNKNOWN_SLOW", "LINE_LOST", "FOLLOW", "AVOID", "REJOIN"}:
            return False
        return ControlTick._parse_drive(command_text) is not None

    @staticmethod
    def _parse_drive(command_text: str) -> tuple[int, int, int] | None:
        parts = ControlTick._normalize(command_text).split()
        try:
            if len(parts) == 4 and parts[0] == "V":
                return int(parts[1]), int(parts[2]), int(parts[3])
            if len(parts) == 3 and parts[0] == "T":
                return int(parts[1]), 0, int(parts[2])
            return None
        except ValueError:
            return None
