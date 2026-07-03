from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from .motion_command import MotionCommand
from .tracking_controller import TrackingConfig, TrackingController


@dataclass
class VisionState:
    traffic_light: str = "UNKNOWN"
    lane_offset: Optional[float] = None
    line_valid: Optional[bool] = None
    line_center_x: Optional[float] = None
    image_width: Optional[int] = None
    confidence: float = 0.0
    frame_ok: bool = True
    detections_count: int = 0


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

    def decide(self, state: VisionState) -> MotionCommand:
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
