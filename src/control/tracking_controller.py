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
    min_speed: int = 180
    speed_min: int = 150
    speed_max: int = 450
    kp: float = 100.0
    kd: float = 8.0
    slow_ratio: float = 0.65
    angle_limit: int = 60
    large_error_threshold: float = 0.25
    curve_error_threshold: float = 0.10
    curve_min_angle: int = 24
    curve_boost_full_error: float = 0.22
    curve_hold_time: float = 0.6
    curve_hold_speed: int = 260
    vector_kp: float = 8.0
    wz_limit: int = 400
    vx_straight: int = 340
    vx_small_turn: int = 300
    vx_medium_turn: int = 240
    vx_large_turn: int = 170
    vx_small_angle: int = 5
    vx_medium_angle: int = 15
    vx_large_angle: int = 30
    opposite_error_threshold: float = 0.08
    opposite_error_confirm_frames: int = 3
    strafe_speed: int = 300
    use_strafe_for_large_error: bool = False
    large_error_strafe_delay: float = 0.4
    line_lost_search_speed: int = 180
    line_lost_search_angle: int = 30
    line_lost_wz_limit: int = 160
    line_lost_timeout: float = 0.2
    unknown_timeout: float = 1.0
    error_filter_alpha: float = 0.6
    max_error_step: float = 0.18
    angle_deadband: int = 3
    angle_rate_limit: int = 40
    wz_rate_limit: int = 240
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
        self.last_wz: int | None = None
        self.curve_hold_until = 0.0
        self.curve_direction = 0
        self.opposite_error_count = 0
        self.last_traffic = UNKNOWN

    def reset(self) -> None:
        self.last_error = 0.0
        self.last_error_time = None
        self.line_lost_since = None
        self.unknown_since = None
        self.large_error_since = None
        self.filtered_error = None
        self.last_speed = None
        self.last_wz = None
        self.curve_hold_until = 0.0
        self.curve_direction = 0
        self.opposite_error_count = 0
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

        raw_error = self._reject_transient_opposite_error(raw_error, now)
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
        if abs(error) >= self.config.curve_error_threshold:
            curve_reason = "curve_turn_right" if error > 0 else "curve_turn_left"
            reason = f"{reason}_{curve_reason}" if quality_reason else curve_reason
        return self._track_vector_command(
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

    def _reject_transient_opposite_error(self, raw_error: float, now: float) -> float:
        cfg = self.config
        if self.filtered_error is None:
            self.opposite_error_count = 0
            return raw_error

        if now > self.curve_hold_until and abs(self.filtered_error) < cfg.curve_error_threshold:
            self.opposite_error_count = 0
            return raw_error

        threshold = max(0.0, cfg.opposite_error_threshold)
        opposite = raw_error * self.filtered_error < 0 and abs(raw_error) >= threshold
        if not opposite:
            self.opposite_error_count = 0
            return raw_error

        self.opposite_error_count += 1
        if self.opposite_error_count < max(1, cfg.opposite_error_confirm_frames):
            return self.filtered_error
        self.opposite_error_count = 0
        return raw_error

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
        return self._track_vector_command(
            error,
            traffic,
            base_speed,
            reason,
            now,
            force_angle_limit=True,
            speed_scale=speed_scale,
            angle_scale=angle_scale,
        )

    def _track_vector_command(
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
        angle_error = self._pd_angle_error(error, now)
        if force_angle_limit:
            angle_error = cfg.angle_limit if error > 0 else -cfg.angle_limit
        elif abs(error) >= cfg.curve_error_threshold:
            turn_sign = 1 if error > 0 else -1
            boosted = self._curve_boost_angle(abs(error))
            angle_error = turn_sign * max(abs(angle_error), boosted)

        angle_error *= float(clamp(angle_scale, 0.0, 1.0))
        angle_error = int(round(clamp(angle_error, -cfg.angle_limit, cfg.angle_limit)))
        speed, wz = self._vector_from_angle_error(angle_error)
        speed = min(speed, int(clamp(base_speed, cfg.speed_min, cfg.speed_max)))
        if abs(error) >= cfg.curve_error_threshold or abs(angle_error) >= cfg.vx_medium_angle:
            self.curve_hold_until = max(self.curve_hold_until, now + cfg.curve_hold_time)
            self.curve_direction = 1 if angle_error > 0 else -1 if angle_error < 0 else self.curve_direction
        if now <= self.curve_hold_until:
            speed = min(speed, cfg.curve_hold_speed)
        speed = int(round(speed * float(clamp(speed_scale, 0.0, 1.0))))
        speed = int(clamp(speed, cfg.speed_min, cfg.speed_max))
        speed, wz = self._shape_output(speed, wz)
        mode = self._mode_for_traffic(traffic)
        return MotionCommand(
            mode=mode,
            speed=speed,
            angle=angle_error,
            wz=wz,
            traffic_light=traffic,
            reason=reason,
            command=f"V {speed} 0 {wz}",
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

        reason = "line_lost_coast"
        last_wz = self.last_wz or 0
        wz_target = int(clamp(last_wz, -self.config.line_lost_wz_limit, self.config.line_lost_wz_limit))
        speed, wz = self._shape_output(self.config.line_lost_search_speed, wz_target)
        return MotionCommand(
            mode="line_lost",
            speed=speed,
            angle=0,
            wz=wz,
            traffic_light=traffic,
            reason=reason,
            command=f"V {speed} 0 {wz}",
            error=self.last_error,
        )

    def _pd_angle_error(self, error: float, now: float) -> float:
        if self.last_error_time is None:
            derivative = 0.0
        else:
            dt = max(1e-3, now - self.last_error_time)
            derivative = (error - self.last_error) / dt
        angle_error = self.config.kp * error + self.config.kd * derivative
        self._remember_error(error, now)
        return angle_error

    def _remember_error(self, error: float, now: float) -> None:
        self.last_error = error
        self.last_error_time = now

    def _shape_output(self, speed: int, angle: int) -> tuple[int, int]:
        cfg = self.config
        if self.last_speed is not None:
            speed = int(clamp(speed, self.last_speed - cfg.speed_rate_limit, self.last_speed + cfg.speed_rate_limit))
        if self.last_wz is not None:
            angle = int(clamp(angle, self.last_wz - cfg.wz_rate_limit, self.last_wz + cfg.wz_rate_limit))
        self._remember_output(speed, angle)
        return speed, angle

    def _curve_boost_angle(self, abs_error: float) -> float:
        cfg = self.config
        if cfg.curve_boost_full_error <= cfg.curve_error_threshold:
            return float(cfg.curve_min_angle)
        ratio = (abs_error - cfg.curve_error_threshold) / (cfg.curve_boost_full_error - cfg.curve_error_threshold)
        ratio = clamp(ratio, 0.0, 1.0)
        return cfg.curve_min_angle + (cfg.angle_limit - cfg.curve_min_angle) * ratio

    def _vector_from_angle_error(self, angle_error: int) -> tuple[int, int]:
        cfg = self.config
        if abs(angle_error) < cfg.angle_deadband:
            angle_error = 0
        abs_angle = abs(angle_error)
        if abs_angle <= cfg.vx_small_angle:
            speed = cfg.vx_straight
        elif abs_angle <= cfg.vx_medium_angle:
            speed = cfg.vx_small_turn
        elif abs_angle <= cfg.vx_large_angle:
            speed = cfg.vx_medium_turn
        else:
            speed = cfg.vx_large_turn
        wz = int(round(clamp(angle_error * cfg.vector_kp, -cfg.wz_limit, cfg.wz_limit)))
        return int(clamp(speed, cfg.speed_min, cfg.speed_max)), wz

    def _remember_output(self, speed: int, angle: int) -> None:
        self.last_speed = int(speed)
        self.last_wz = int(angle)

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
