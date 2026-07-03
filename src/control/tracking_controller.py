from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Optional

from .motion_command import MotionCommand, clamp


RED = "RED"
YELLOW = "YELLOW"
GREEN = "GREEN"
UNKNOWN = "UNKNOWN"


@dataclass
class TrackingConfig:
    base_speed: int = 500
    yellow_base_speed: int = 300
    unknown_base_speed: int = 250
    min_speed: int = 250
    speed_min: int = 200
    speed_max: int = 800
    kp: float = 35.0
    kd: float = 5.0
    slow_ratio: float = 0.5
    angle_limit: int = 45
    large_error_threshold: float = 0.25
    strafe_speed: int = 300
    line_lost_search_speed: int = 250
    line_lost_timeout: float = 1.0
    unknown_timeout: float = 1.0


class TrackingController:
    def __init__(self, config: Optional[TrackingConfig] = None):
        self.config = config or TrackingConfig()
        self.last_error = 0.0
        self.last_error_time: float | None = None
        self.line_lost_since: float | None = None
        self.unknown_since: float | None = None
        self.last_traffic = UNKNOWN

    def reset(self) -> None:
        self.last_error = 0.0
        self.last_error_time = None
        self.line_lost_since = None
        self.unknown_since = None
        self.last_traffic = UNKNOWN

    def update(
        self,
        *,
        line_valid: bool,
        line_center_x: float | None,
        image_width: int | None,
        traffic_state: str = UNKNOWN,
        confidence: float = 0.0,
        now: float | None = None,
        line_error: float | None = None,
        frame_ok: bool = True,
        comm_error: bool = False,
    ) -> MotionCommand:
        now = time.monotonic() if now is None else now
        traffic = self._effective_traffic(traffic_state, now)

        if comm_error:
            return self._stop(traffic, "comm_error", "ERROR_STOP")
        if not frame_ok:
            return self._stop(traffic, "frame_error", "ERROR_STOP")
        if traffic == RED:
            return self._stop(traffic, "red_light", "RED_STOP")

        error = self._compute_error(line_valid, line_center_x, image_width, line_error)
        if error is None:
            return self._line_lost_command(traffic, now)

        self.line_lost_since = None
        base_speed = self._base_speed_for_traffic(traffic)

        if error > self.config.large_error_threshold:
            self._remember_error(error, now)
            return MotionCommand(
                mode="track",
                speed=self.config.strafe_speed,
                traffic_light=traffic,
                reason="large_error_right",
                command=f"SR {self.config.strafe_speed}",
                error=error,
            )
        if error < -self.config.large_error_threshold:
            self._remember_error(error, now)
            return MotionCommand(
                mode="track",
                speed=self.config.strafe_speed,
                traffic_light=traffic,
                reason="large_error_left",
                command=f"SL {self.config.strafe_speed}",
                error=error,
            )

        angle = self._pd_angle(error, now)
        speed = base_speed * (1.0 - self.config.slow_ratio * abs(error))
        speed = int(round(clamp(speed, self.config.min_speed, self.config.speed_max)))
        speed = int(clamp(speed, self.config.speed_min, self.config.speed_max))
        angle_int = int(round(clamp(angle, -self.config.angle_limit, self.config.angle_limit)))
        mode = self._mode_for_traffic(traffic)
        return MotionCommand(
            mode=mode,
            speed=speed,
            angle=angle_int,
            traffic_light=traffic,
            reason="tracking",
            command=f"T {speed} {angle_int}",
            error=error,
        )

    def _effective_traffic(self, traffic_state: str, now: float) -> str:
        traffic = (traffic_state or UNKNOWN).upper()
        if traffic in {RED, YELLOW, GREEN}:
            self.last_traffic = traffic
            self.unknown_since = None
            return traffic

        if self.unknown_since is None:
            self.unknown_since = now
        if now - self.unknown_since < self.config.unknown_timeout:
            return self.last_traffic
        return UNKNOWN

    def _compute_error(
        self,
        line_valid: bool,
        line_center_x: float | None,
        image_width: int | None,
        line_error: float | None,
    ) -> float | None:
        if not line_valid:
            return None
        if line_error is not None:
            return float(clamp(line_error, -1.0, 1.0))
        if line_center_x is None or not image_width or image_width <= 0:
            return None
        center_x = image_width / 2.0
        if center_x <= 0:
            return None
        return float(clamp((line_center_x - center_x) / center_x, -1.0, 1.0))

    def _line_lost_command(self, traffic: str, now: float) -> MotionCommand:
        if self.line_lost_since is None:
            self.line_lost_since = now
        if now - self.line_lost_since > self.config.line_lost_timeout:
            return self._stop(traffic, "line_lost_timeout", "LINE_LOST")

        if self.last_error > 0.05:
            command = f"SR {self.config.line_lost_search_speed}"
            reason = "line_lost_search_right"
        elif self.last_error < -0.05:
            command = f"SL {self.config.line_lost_search_speed}"
            reason = "line_lost_search_left"
        else:
            command = f"T {self.config.line_lost_search_speed} 0"
            reason = "line_lost_search_forward"
        return MotionCommand(
            mode="line_lost",
            speed=self.config.line_lost_search_speed,
            traffic_light=traffic,
            reason=reason,
            command=command,
            error=self.last_error,
        )

    def _pd_angle(self, error: float, now: float) -> float:
        if self.last_error_time is None:
            derivative = 0.0
        else:
            dt = max(1e-3, now - self.last_error_time)
            derivative = (error - self.last_error) / dt
        angle = self.config.kp * error + self.config.kd * derivative
        self._remember_error(error, now)
        return angle

    def _remember_error(self, error: float, now: float) -> None:
        self.last_error = error
        self.last_error_time = now

    def _base_speed_for_traffic(self, traffic: str) -> int:
        if traffic == YELLOW:
            return self.config.yellow_base_speed
        if traffic == UNKNOWN:
            return self.config.unknown_base_speed
        return self.config.base_speed

    def _mode_for_traffic(self, traffic: str) -> str:
        if traffic == YELLOW:
            return "YELLOW_SLOW"
        if traffic == GREEN:
            return "GREEN_GO"
        if traffic == UNKNOWN:
            return "UNKNOWN_SLOW"
        return "TRACK"

    @staticmethod
    def _stop(traffic: str, reason: str, mode: str) -> MotionCommand:
        return MotionCommand(mode=mode, speed=0.0, traffic_light=traffic, reason=reason, command="S")
