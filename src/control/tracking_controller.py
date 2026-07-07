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
    use_strafe_for_large_error: bool = False
    large_error_strafe_delay: float = 0.4
    line_lost_search_speed: int = 250
    line_lost_search_angle: int = 18
    line_lost_timeout: float = 1.0
    unknown_timeout: float = 1.0
    error_filter_alpha: float = 0.45
    max_error_step: float = 0.12
    angle_deadband: int = 2
    angle_rate_limit: int = 12
    speed_rate_limit: int = 80
    low_confidence_threshold: float = 0.6
    single_lane_speed_scale: float = 0.65
    single_lane_angle_scale: float = 0.65
    coast_speed_scale: float = 0.45
    coast_angle_scale: float = 0.45
    low_confidence_speed_scale: float = 0.75
    low_confidence_angle_scale: float = 0.75


class TrackingController:
    def __init__(self, config: Optional[TrackingConfig] = None):
        self.config = config or TrackingConfig()
        self.last_error = 0.0
        self.last_error_time: float | None = None
        self.line_lost_since: float | None = None
        self.unknown_since: float | None = None
        self.large_error_since: float | None = None
        self.filtered_error: float | None = None
        self.last_speed: int | None = None
        self.last_angle: int | None = None
        self.last_traffic = UNKNOWN

    def reset(self) -> None:
        self.last_error = 0.0
        self.last_error_time = None
        self.line_lost_since = None
        self.unknown_since = None
        self.large_error_since = None
        self.filtered_error = None
        self.last_speed = None
        self.last_angle = None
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
        lane_confidence: float = 1.0,
        lane_mode: str = "UNKNOWN",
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

        raw_error = self._compute_error(line_valid, line_center_x, image_width, line_error)
        if raw_error is None:
            return self._line_lost_command(traffic, now)

        error = self._smooth_error(raw_error)
        self.line_lost_since = None
        base_speed = self._base_speed_for_traffic(traffic)
        speed_scale, angle_scale, quality_reason = self._lane_quality_scales(lane_mode, lane_confidence)
        reason = quality_reason or "tracking"

        if abs(error) > self.config.large_error_threshold:
            return self._large_error_command(
                error,
                traffic,
                base_speed,
                now,
                speed_scale=speed_scale,
                angle_scale=angle_scale,
                allow_strafe=quality_reason == "",
                reason_prefix=reason,
            )

        self.large_error_since = None
        return self._track_turn_command(
            error,
            traffic,
            base_speed,
            reason,
            now,
            speed_scale=speed_scale,
            angle_scale=angle_scale,
        )

    def _smooth_error(self, raw_error: float) -> float:
        cfg = self.config
        raw_error = float(clamp(raw_error, -1.0, 1.0))
        if self.filtered_error is None:
            self.filtered_error = raw_error
            return raw_error

        max_step = max(0.0, float(cfg.max_error_step))
        delta = raw_error - self.filtered_error
        if max_step > 0:
            delta = float(clamp(delta, -max_step, max_step))
            raw_error = self.filtered_error + delta

        alpha = float(clamp(cfg.error_filter_alpha, 0.0, 1.0))
        self.filtered_error = alpha * raw_error + (1.0 - alpha) * self.filtered_error
        return float(clamp(self.filtered_error, -1.0, 1.0))

    def _large_error_command(
        self,
        error: float,
        traffic: str,
        base_speed: int,
        now: float,
        *,
        speed_scale: float = 1.0,
        angle_scale: float = 1.0,
        allow_strafe: bool = True,
        reason_prefix: str = "tracking",
    ) -> MotionCommand:
        cfg = self.config
        if self.large_error_since is None:
            self.large_error_since = now

        if allow_strafe and cfg.use_strafe_for_large_error and now - self.large_error_since >= cfg.large_error_strafe_delay:
            self._remember_error(error, now)
            self._remember_output(cfg.strafe_speed, 0)
            if error > 0:
                return MotionCommand(
                    mode="track",
                    speed=cfg.strafe_speed,
                    traffic_light=traffic,
                    reason="large_error_strafe_right",
                    command=f"SR {cfg.strafe_speed}",
                    error=error,
                )
            return MotionCommand(
                mode="track",
                speed=cfg.strafe_speed,
                traffic_light=traffic,
                reason="large_error_strafe_left",
                command=f"SL {cfg.strafe_speed}",
                error=error,
            )

        direction = "right" if error > 0 else "left"
        reason = f"{reason_prefix}_large_error_turn_{direction}"
        return self._track_turn_command(
            error,
            traffic,
            base_speed,
            reason,
            now,
            force_angle_limit=True,
            speed_scale=speed_scale,
            angle_scale=angle_scale,
        )

    def _track_turn_command(
        self,
        error: float,
        traffic: str,
        base_speed: int,
        reason: str,
        now: float,
        *,
        force_angle_limit: bool = False,
        speed_scale: float = 1.0,
        angle_scale: float = 1.0,
    ) -> MotionCommand:
        cfg = self.config
        angle = self._pd_angle(error, now)
        if force_angle_limit:
            angle = cfg.angle_limit if error > 0 else -cfg.angle_limit
        angle *= float(clamp(angle_scale, 0.0, 1.0))

        speed = base_speed * float(clamp(speed_scale, 0.0, 1.0)) * (1.0 - self.config.slow_ratio * abs(error))
        speed = int(round(clamp(speed, cfg.min_speed, cfg.speed_max)))
        speed = int(clamp(speed, cfg.speed_min, cfg.speed_max))
        angle_int = int(round(clamp(angle, -cfg.angle_limit, cfg.angle_limit)))
        speed, angle_int = self._shape_output(speed, angle_int)
        mode = self._mode_for_traffic(traffic)
        return MotionCommand(
            mode=mode,
            speed=speed,
            angle=angle_int,
            traffic_light=traffic,
            reason=reason,
            command=f"T {speed} {angle_int}",
            error=error,
        )

    def _lane_quality_scales(self, lane_mode: str, lane_confidence: float) -> tuple[float, float, str]:
        mode = (lane_mode or "").upper()
        confidence = float(clamp(lane_confidence, 0.0, 1.0))
        cfg = self.config
        speed_scale = 1.0
        angle_scale = 1.0
        reason = ""

        if mode == "COAST":
            speed_scale = min(speed_scale, cfg.coast_speed_scale)
            angle_scale = min(angle_scale, cfg.coast_angle_scale)
            reason = "lane_coast"
        elif mode.startswith("SINGLE"):
            speed_scale = min(speed_scale, cfg.single_lane_speed_scale)
            angle_scale = min(angle_scale, cfg.single_lane_angle_scale)
            reason = "single_lane"

        if confidence < cfg.low_confidence_threshold:
            speed_scale = min(speed_scale, cfg.low_confidence_speed_scale)
            angle_scale = min(angle_scale, cfg.low_confidence_angle_scale)
            if not reason:
                reason = "low_confidence_lane"

        return speed_scale, angle_scale, reason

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

        angle = 0
        if self.last_error > 0.05:
            angle = self.config.line_lost_search_angle
            reason = "line_lost_search_right"
        elif self.last_error < -0.05:
            angle = -self.config.line_lost_search_angle
            reason = "line_lost_search_left"
        else:
            reason = "line_lost_search_forward"
        speed, angle = self._shape_output(self.config.line_lost_search_speed, angle)
        return MotionCommand(
            mode="line_lost",
            speed=speed,
            angle=angle,
            traffic_light=traffic,
            reason=reason,
            command=f"T {speed} {angle}",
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

    def _shape_output(self, speed: int, angle: int) -> tuple[int, int]:
        cfg = self.config
        if abs(angle) <= cfg.angle_deadband:
            angle = 0
        if self.last_speed is not None:
            speed = int(clamp(speed, self.last_speed - cfg.speed_rate_limit, self.last_speed + cfg.speed_rate_limit))
        if self.last_angle is not None:
            angle = int(clamp(angle, self.last_angle - cfg.angle_rate_limit, self.last_angle + cfg.angle_rate_limit))
        self._remember_output(speed, angle)
        return speed, angle

    def _remember_output(self, speed: int, angle: int) -> None:
        self.last_speed = int(speed)
        self.last_angle = int(angle)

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

    def _stop(self, traffic: str, reason: str, mode: str) -> MotionCommand:
        self.large_error_since = None
        self._remember_output(0, 0)
        return MotionCommand(mode=mode, speed=0.0, traffic_light=traffic, reason=reason, command="S")
