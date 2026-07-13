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
    lost_speed_limit: int = 180
    kp: float = 32.0
    vector_kp: float = 8.0
    wz_limit: int = 400
    angle_deadband: int = 3
    lane_weight: float = 0.65
    lead_weight: float = 0.35
    angle_limit: int = 35
    lateral_mode: str = "lead_only"
    target_distance_min_cm: int = 25
    target_distance_max_cm: int = 35


@dataclass
class ObstacleControlConfig:
    enabled: bool = True
    avoid_enabled: bool = True
    avoid_vx: int = 120
    avoid_vy: int = 180
    avoid_wz_limit: int = 120
    avoid_wz_kp: float = 160.0
    avoid_clear_frames: int = 2
    rejoin_enabled: bool = True
    rejoin_vx: int = 100
    rejoin_vy: int = 140
    rejoin_wz_limit: int = 120
    rejoin_center_threshold: float = 0.08
    rejoin_confirm_frames: int = 3
    rejoin_max_frames: int = 25
    watch_speed_limit: int = 180
    side_threshold: float = 0.15
    confirm_frames: int = 2
    center_default_direction: str = "RIGHT"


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
        follow_cfg.lost_speed_limit = int(round(follow_cfg.lost_speed_limit * fscale))
        self.follow_config = follow_cfg
        self.obstacle_config = obstacle_config or ObstacleControlConfig()
        self.last_avoid_direction = 0
        self.obstacle_phase = "TRACK"
        self.obstacle_clear_count = 0
        self.rejoin_center_count = 0
        self.rejoin_frame_count = 0

    def set_comm_error(self, has_error: bool) -> None:
        self.comm_error = has_error

    def decide(self, state: PerceptionState) -> MotionCommand:
        if not state.health.ok:
            self._reset_obstacle_phase()
            return MotionCommand(
                mode="ERROR_STOP",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason=state.health.error_reason or "runtime_health",
                command="S",
            )
        if state.traffic_light == "RED":
            self._reset_obstacle_phase()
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
            return self._apply_obstacle_watch_limit(follow_motion, state)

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

        motion = self.tracking.update(
            line_valid=bool(line_valid),
            line_center_x=state.line_center_x,
            image_width=state.image_width,
            traffic_state=state.traffic_light,
            confidence=state.confidence,
            line_error=state.lane_offset,
            frame_ok=state.frame_ok,
            comm_error=self.comm_error,
        )
        return self._apply_obstacle_watch_limit(motion, state)

    def _obstacle_command(self, state: PerceptionState) -> MotionCommand | None:
        cfg = self.obstacle_config
        if not cfg.enabled:
            self._reset_obstacle_phase()
            return None

        threat = (state.obstacle_threat_level or state.obstacle_state or "CLEAR").upper()
        if threat in {"CLEAR", "WATCH"}:
            return self._obstacle_clear_command(state)

        error = state.obstacle_center_offset or 0.0
        if threat == "CRITICAL":
            self._reset_obstacle_phase()
            return MotionCommand(
                mode="OBSTACLE_STOP",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason="obstacle_critical",
                command="S",
                error=error,
            )

        if threat != "BLOCKED":
            return self._obstacle_clear_command(state)

        if not cfg.avoid_enabled:
            return self._obstacle_stop(state, "obstacle_avoid_disabled")
        if state.obstacle_stable_frames < max(1, cfg.confirm_frames):
            return self._obstacle_stop(state, "obstacle_unstable")
        if not state.line_valid or (state.lane_type or "").lower() == "unreliable":
            return self._obstacle_stop(state, "obstacle_lane_unreliable")
        if state.obstacle_center_offset is None:
            return self._obstacle_stop(state, "obstacle_no_offset")

        direction = self._avoid_direction(state)
        if direction == 0:
            return self._obstacle_stop(state, "obstacle_direction_unknown")

        self.last_avoid_direction = direction
        self.obstacle_phase = "AVOIDING"
        self.obstacle_clear_count = 0
        self.rejoin_center_count = 0
        self.rejoin_frame_count = 0
        vx = max(0, int(cfg.avoid_vx))
        vy = int(direction * abs(int(cfg.avoid_vy)))
        lane_error = state.lane_offset or 0.0
        wz = int(round(clamp(lane_error * cfg.avoid_wz_kp, -cfg.avoid_wz_limit, cfg.avoid_wz_limit)))
        return MotionCommand(
            mode="AVOID",
            speed=vx,
            vx=vx,
            vy=vy,
            wz=wz,
            traffic_light=state.traffic_light,
            reason="obstacle_avoid_right" if direction > 0 else "obstacle_avoid_left",
            command=f"V {vx} {vy} {wz}",
            error=state.obstacle_center_offset or 0.0,
        )

    def _obstacle_clear_command(self, state: PerceptionState) -> MotionCommand | None:
        cfg = self.obstacle_config
        if self.obstacle_phase == "AVOIDING" and self.last_avoid_direction:
            self.obstacle_clear_count += 1
            if self.obstacle_clear_count < max(1, cfg.avoid_clear_frames):
                return self._avoid_hold_command(state, "obstacle_clear_confirm")
            if cfg.rejoin_enabled:
                self.obstacle_phase = "REJOINING"
                self.rejoin_center_count = 0
                self.rejoin_frame_count = 0
                return self._rejoin_command(state)
            self._reset_obstacle_phase()
            return None

        if self.obstacle_phase == "REJOINING":
            return self._rejoin_command(state)

        return None

    def _avoid_hold_command(self, state: PerceptionState, reason: str) -> MotionCommand:
        cfg = self.obstacle_config
        direction = self.last_avoid_direction or self._avoid_direction(state) or 1
        vx = max(0, int(cfg.avoid_vx))
        vy = int(direction * abs(int(cfg.avoid_vy)))
        lane_error = state.lane_offset or 0.0
        wz = int(round(clamp(lane_error * cfg.avoid_wz_kp, -cfg.avoid_wz_limit, cfg.avoid_wz_limit)))
        return MotionCommand(
            mode="AVOID",
            speed=vx,
            vx=vx,
            vy=vy,
            wz=wz,
            traffic_light=state.traffic_light,
            reason=reason,
            command=f"V {vx} {vy} {wz}",
            error=lane_error,
        )

    def _rejoin_command(self, state: PerceptionState) -> MotionCommand | None:
        cfg = self.obstacle_config
        if not state.line_valid or (state.lane_type or "").lower() == "unreliable":
            self._reset_obstacle_phase()
            return self._obstacle_stop(state, "obstacle_rejoin_lane_unreliable")

        lane_error = state.lane_offset
        if lane_error is None:
            self._reset_obstacle_phase()
            return self._obstacle_stop(state, "obstacle_rejoin_no_lane")

        self.rejoin_frame_count += 1
        if abs(lane_error) <= max(0.0, cfg.rejoin_center_threshold):
            self.rejoin_center_count += 1
        else:
            self.rejoin_center_count = 0

        if self.rejoin_center_count >= max(1, cfg.rejoin_confirm_frames):
            self._reset_obstacle_phase()
            return None

        if self.rejoin_frame_count >= max(1, cfg.rejoin_max_frames):
            self._reset_obstacle_phase()
            return None

        direction = -(self.last_avoid_direction or 0)
        if direction == 0:
            self._reset_obstacle_phase()
            return None

        vx = max(0, int(cfg.rejoin_vx))
        vy = int(direction * abs(int(cfg.rejoin_vy)))
        wz = int(round(clamp(lane_error * cfg.avoid_wz_kp, -cfg.rejoin_wz_limit, cfg.rejoin_wz_limit)))
        return MotionCommand(
            mode="REJOIN",
            speed=vx,
            vx=vx,
            vy=vy,
            wz=wz,
            traffic_light=state.traffic_light,
            reason="obstacle_rejoin",
            command=f"V {vx} {vy} {wz}",
            error=lane_error,
        )

    def _avoid_direction(self, state: PerceptionState) -> int:
        cfg = self.obstacle_config
        obstacle_offset = state.obstacle_center_offset
        if obstacle_offset is None:
            return 0
        lane_offset = state.lane_offset or 0.0
        relative_offset = obstacle_offset - lane_offset
        threshold = max(0.0, float(cfg.side_threshold))
        if relative_offset < -threshold:
            return 1
        if relative_offset > threshold:
            return -1
        if self.last_avoid_direction:
            return self.last_avoid_direction
        default_direction = (cfg.center_default_direction or "").strip().upper()
        if default_direction == "RIGHT":
            return 1
        if default_direction == "LEFT":
            return -1
        return 0

    def _obstacle_stop(self, state: PerceptionState, reason: str) -> MotionCommand:
        self._reset_obstacle_phase()
        return MotionCommand(
            mode="OBSTACLE_STOP",
            speed=0.0,
            traffic_light=state.traffic_light,
            reason=reason,
            command="S",
            error=state.obstacle_center_offset or 0.0,
        )

    def _reset_obstacle_phase(self) -> None:
        self.last_avoid_direction = 0
        self.obstacle_phase = "TRACK"
        self.obstacle_clear_count = 0
        self.rejoin_center_count = 0
        self.rejoin_frame_count = 0

    def _apply_obstacle_watch_limit(self, motion: MotionCommand, state: PerceptionState) -> MotionCommand:
        cfg = self.obstacle_config
        if not cfg.enabled or not state.obstacle_present:
            return motion
        threat = (state.obstacle_threat_level or state.obstacle_state or "CLEAR").upper()
        if threat != "WATCH":
            return motion
        limit = max(0, int(cfg.watch_speed_limit))
        if motion.speed <= limit:
            return motion
        speed = limit
        wz = int(motion.wz or 0)
        return MotionCommand(
            mode=motion.mode,
            speed=speed,
            angle=motion.angle,
            vx=speed,
            vy=motion.vy,
            wz=motion.wz,
            traffic_light=motion.traffic_light,
            reason=f"{motion.reason}|obstacle_watch",
            command=f"V {speed} {int(round(motion.vy))} {wz}",
            error=motion.error,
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
        error = self._follow_error(lead_error, lane_error)
        if error is None:
            return None

        speed = self._follow_speed(distance)
        reason = self._follow_reason(lead_error, lane_error)
        if state.lead_car_lost_frames > 0:
            speed = min(speed, cfg.lost_speed_limit)
            reason = f"{reason}_lost_hold"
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

    def _follow_error(self, lead_error: float | None, lane_error: float | None) -> float | None:
        cfg = self.follow_config
        mode = (cfg.lateral_mode or "lead_only").lower()
        if mode == "lead_only":
            return lead_error
        if mode == "lane_first":
            if lane_error is not None:
                return lane_error
            return lead_error
        if lead_error is not None and lane_error is not None:
            return cfg.lane_weight * lane_error + cfg.lead_weight * lead_error
        if lead_error is not None:
            return lead_error
        return lane_error

    def _follow_reason(self, lead_error: float | None, lane_error: float | None) -> str:
        mode = (self.follow_config.lateral_mode or "lead_only").lower()
        if mode == "lead_only":
            return "follow_lead_only"
        if mode == "lane_first":
            return "follow_lane_first" if lane_error is not None else "follow_lead_only"
        if lead_error is not None and lane_error is not None:
            return "follow_lane_and_lead"
        if lead_error is not None:
            return "follow_lead_only"
        return "follow_lane_only"

    def _follow_speed(self, distance: str) -> int:
        cfg = self.follow_config
        if distance == "NEAR":
            return cfg.near_speed
        if distance == "MID":
            return cfg.mid_speed
        if distance == "FAR":
            return cfg.far_speed
        return cfg.unknown_speed
