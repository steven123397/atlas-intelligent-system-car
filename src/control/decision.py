from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from .motion_command import MotionCommand, clamp
from .state import PerceptionState
from .tracking_controller import TrackingConfig, TrackingController


VisionState = PerceptionState


@dataclass
class FollowControlConfig:
    enabled: bool = True
    speed_scale: float = 1.0
    near_speed: int = 250
    mid_speed: int = 320
    far_speed: int = 420
    unknown_speed: int = 250
    kp: float = 32.0
    vector_kp: float = 8.0
    wz_limit: int = 400
    angle_deadband: int = 3
    lane_weight: float = 0.65
    lead_weight: float = 0.35
    angle_limit: int = 35


@dataclass
class ObstacleControlConfig:
    enabled: bool = True
    stop_distance_levels: tuple[str, ...] = ("NEAR", "TOO_CLOSE")
    avoid_distance_levels: tuple[str, ...] = ("MID",)
    avoid_speed: int = 170
    avoid_bias: float = 0.28
    kp: float = 55.0
    vector_kp: float = 8.0
    wz_limit: int = 260
    angle_limit: int = 32
    angle_deadband: int = 3
    lane_weight: float = 0.45
    avoid_weight: float = 0.55
    require_lane_for_avoid: bool = True


class DecisionEngine:
    def __init__(
        self,
        safe_speed: float = 0.25,
        lane_deadband: float = 0.08,
        tracking_config: Optional[TrackingConfig] = None,
        follow_config: Optional[FollowControlConfig] = None,
        obstacle_config: Optional[ObstacleControlConfig] = None,
    ):
        self.safe_speed = safe_speed
        self.lane_deadband = lane_deadband
        self.comm_error = False
        self.tracking = TrackingController(tracking_config)
        follow_cfg = follow_config or FollowControlConfig()
        fscale = max(0.1, float(follow_cfg.speed_scale))
        follow_cfg.near_speed = int(round(follow_cfg.near_speed * fscale))
        follow_cfg.mid_speed = int(round(follow_cfg.mid_speed * fscale))
        follow_cfg.far_speed = int(round(follow_cfg.far_speed * fscale))
        follow_cfg.unknown_speed = int(round(follow_cfg.unknown_speed * fscale))
        self.follow_config = follow_cfg
        obstacle_cfg = obstacle_config or ObstacleControlConfig()
        obstacle_cfg.avoid_speed = int(round(obstacle_cfg.avoid_speed * fscale))
        self.obstacle_config = obstacle_cfg

    def set_comm_error(self, has_error: bool) -> None:
        self.comm_error = has_error

    def decide(self, state: PerceptionState) -> MotionCommand:
        if not state.health.ok:
            return MotionCommand(
                mode="ERROR_STOP",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason=state.health.error_reason or "runtime_health",
                command="S",
            )
        if state.traffic_light == "RED":
            return MotionCommand(
                mode="RED_STOP",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason="red_light",
                command="S",
            )

        obstacle_motion = self._obstacle_command(state)
        if obstacle_motion is not None:
            return obstacle_motion

        follow_motion = self._follow_command(state)
        if follow_motion is not None:
            return follow_motion

        if state.line_lost_timed_out:
            return MotionCommand(
                mode="LINE_LOST",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason="line_lost_timeout",
                command="S",
                error=state.lane_offset or 0.0,
            )

        if (state.lane_type or "").lower() == "unreliable":
            return MotionCommand(
                mode="LANE_UNRELIABLE",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason=state.lane_reason or "lane_unreliable",
                command="S",
                error=state.lane_offset or 0.0,
            )

        line_valid = state.line_valid
        if line_valid is None:
            line_valid = state.lane_offset is not None or (
                state.line_center_x is not None and state.image_width is not None
            )

        return self.tracking.update(
            line_valid=bool(line_valid),
            line_center_x=state.line_center_x,
            image_width=state.image_width,
            traffic_state=state.traffic_light,
            confidence=state.confidence,
            line_error=state.lane_offset,
            frame_ok=state.frame_ok,
            comm_error=self.comm_error,
        )

    def _obstacle_command(self, state: PerceptionState) -> MotionCommand | None:
        cfg = self.obstacle_config
        if not cfg.enabled or not state.obstacle_visible or not state.obstacle_in_path:
            return None

        distance = (state.obstacle_distance_level or "NONE").upper()
        if distance in {level.upper() for level in cfg.stop_distance_levels}:
            return MotionCommand(
                mode="OBSTACLE_STOP",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason=f"obstacle_{distance.lower()}",
                command="S",
                error=state.obstacle_offset or 0.0,
            )

        if distance not in {level.upper() for level in cfg.avoid_distance_levels}:
            return None

        lane_error = state.lane_offset if state.line_valid else None
        if lane_error is None and cfg.require_lane_for_avoid:
            return MotionCommand(
                mode="OBSTACLE_STOP",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason="obstacle_no_lane",
                command="S",
                error=state.obstacle_offset or 0.0,
            )

        avoid_direction = (state.obstacle_avoid_direction or "").upper()
        avoid_error = -cfg.avoid_bias if avoid_direction == "LEFT" else cfg.avoid_bias
        base_lane_error = lane_error if lane_error is not None else 0.0
        error = cfg.lane_weight * base_lane_error + cfg.avoid_weight * avoid_error
        angle_error = int(round(clamp(cfg.kp * error, -cfg.angle_limit, cfg.angle_limit)))
        if abs(angle_error) < cfg.angle_deadband:
            angle_error = 0
        wz = int(round(clamp(angle_error * cfg.vector_kp, -cfg.wz_limit, cfg.wz_limit)))
        return MotionCommand(
            mode="OBSTACLE_AVOID",
            speed=cfg.avoid_speed,
            angle=angle_error,
            wz=wz,
            traffic_light=state.traffic_light,
            reason=f"obstacle_mid_avoid_{avoid_direction.lower() or 'unknown'}",
            command=f"V {cfg.avoid_speed} 0 {wz}",
            error=error,
        )

    def _follow_command(self, state: PerceptionState) -> MotionCommand | None:
        cfg = self.follow_config
        if not cfg.enabled or not state.lead_car_visible:
            return None

        distance = (state.lead_car_distance_level or "UNKNOWN").upper()
        if distance == "TOO_CLOSE":
            return MotionCommand(
                mode="FOLLOW_STOP",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason="lead_car_too_close",
                command="S",
                error=state.lead_car_offset or 0.0,
            )

        lead_error = state.lead_car_offset
        lane_error = state.lane_offset if state.line_valid else None
        if lead_error is None and lane_error is None:
            return None

        if lead_error is not None and lane_error is not None:
            error = cfg.lane_weight * lane_error + cfg.lead_weight * lead_error
            reason = "follow_lane_and_lead"
        elif lead_error is not None:
            error = lead_error
            reason = "follow_lead_only"
        else:
            error = lane_error or 0.0
            reason = "follow_lane_only"

        speed = self._follow_speed(distance)
        angle_error = int(round(clamp(cfg.kp * error, -cfg.angle_limit, cfg.angle_limit)))
        if abs(angle_error) < cfg.angle_deadband:
            angle_error = 0
        wz = int(round(clamp(angle_error * cfg.vector_kp, -cfg.wz_limit, cfg.wz_limit)))
        return MotionCommand(
            mode="FOLLOW",
            speed=speed,
            angle=angle_error,
            wz=wz,
            traffic_light=state.traffic_light,
            reason=reason,
            command=f"V {speed} 0 {wz}",
            error=error,
        )

    def _follow_speed(self, distance: str) -> int:
        cfg = self.follow_config
        if distance == "NEAR":
            return cfg.near_speed
        if distance == "MID":
            return cfg.mid_speed
        if distance == "FAR":
            return cfg.far_speed
        return cfg.unknown_speed
