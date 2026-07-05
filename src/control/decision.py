from __future__ import annotations

from typing import Optional

from .motion_command import MotionCommand
from .state import PerceptionState
from .tracking_controller import TrackingConfig, TrackingController


VisionState = PerceptionState


class DecisionEngine:
    def __init__(
        self,
        safe_speed: float = 0.25,
        lane_deadband: float = 0.08,
        tracking_config: Optional[TrackingConfig] = None,
    ):
        self.safe_speed = safe_speed
        self.lane_deadband = lane_deadband
        self.comm_error = False
        self.tracking = TrackingController(tracking_config)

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
        if state.line_lost_timed_out:
            return MotionCommand(
                mode="LINE_LOST",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason="line_lost_timeout",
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
