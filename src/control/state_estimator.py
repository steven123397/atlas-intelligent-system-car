from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from .state import DetectionSnapshot, FramePacket, PerceptionState, RuntimeHealth, monotonic_ms


RED = "RED"
YELLOW = "YELLOW"
GREEN = "GREEN"
UNKNOWN = "UNKNOWN"


@dataclass
class StateEstimatorConfig:
    unknown_hold_ms: int = 1000
    frame_stale_ms: int = 500
    perception_stale_ms: int = 500
    line_lost_timeout_ms: int = 1000


class StateEstimator:
    def __init__(self, config: StateEstimatorConfig | None = None):
        self.config = config or StateEstimatorConfig()
        self.last_traffic = UNKNOWN
        self.unknown_since_ms: int | None = None
        self.line_lost_since_ms: int | None = None

    def reset(self) -> None:
        self.last_traffic = UNKNOWN
        self.unknown_since_ms = None
        self.line_lost_since_ms = None

    def update(
        self,
        *,
        frame: FramePacket,
        detection: DetectionSnapshot,
        traffic_light: str,
        lane_offset: float | None,
        image_width: int | None,
        lane_type: str = "unknown",
        lane_reason: str = "",
        lane_left_x: float | None = None,
        lane_right_x: float | None = None,
        lane_left_curve: tuple[tuple[int, int], ...] = (),
        lane_right_curve: tuple[tuple[int, int], ...] = (),
        lane_center_curve: tuple[tuple[int, int], ...] = (),
        traffic_confidence: float = 0.0,
        lane_confidence: float = 0.0,
        lead_car_state: Any = None,
        obstacle_state: Any = None,
    ) -> PerceptionState:
        now_ms = monotonic_ms()
        frame_age_ms = frame.age_ms(now_ms)
        perception_age_ms = detection.age_ms(now_ms)
        lane_valid = lane_offset is not None
        line_lost_ms, line_lost_timed_out = self._line_lost_status(lane_valid, now_ms)
        effective_traffic = self._effective_traffic(traffic_light, now_ms)
        health = self._health(detection, frame_age_ms, perception_age_ms)

        combined_confidence = lane_confidence if lane_valid else 0.0

        return PerceptionState(
            frame_id=frame.frame_id,
            timestamp_ms=frame.timestamp_ms,
            frame_age_ms=frame_age_ms,
            perception_age_ms=perception_age_ms,
            lane_valid=lane_valid,
            lane_offset=lane_offset,
            lane_type=lane_type,
            lane_reason=lane_reason,
            lane_left_x=lane_left_x,
            lane_right_x=lane_right_x,
            lane_left_curve=tuple(lane_left_curve or ()),
            lane_right_curve=tuple(lane_right_curve or ()),
            lane_center_curve=tuple(lane_center_curve or ()),
            line_valid=lane_valid,
            image_width=image_width,
            traffic_light=effective_traffic,
            traffic_confidence=traffic_confidence,
            confidence=combined_confidence,
            obstacle_state=str(getattr(obstacle_state, "threat_level", "CLEAR")),
            obstacle_present=bool(getattr(obstacle_state, "present", False)),
            obstacle_confidence=float(getattr(obstacle_state, "confidence", 0.0)),
            obstacle_label=str(getattr(obstacle_state, "label", "")),
            obstacle_center_offset=getattr(obstacle_state, "center_offset", None),
            obstacle_side=str(getattr(obstacle_state, "side", "UNKNOWN")),
            obstacle_distance_level=str(getattr(obstacle_state, "distance_level", UNKNOWN)),
            obstacle_threat_level=str(getattr(obstacle_state, "threat_level", "CLEAR")),
            obstacle_box_height_ratio=float(getattr(obstacle_state, "box_height_ratio", 0.0)),
            obstacle_box_area_ratio=float(getattr(obstacle_state, "box_area_ratio", 0.0)),
            obstacle_bottom_ratio=float(getattr(obstacle_state, "bottom_ratio", 0.0)),
            obstacle_stable_frames=int(getattr(obstacle_state, "stable_frames", 0)),
            obstacle_lost_frames=int(getattr(obstacle_state, "lost_frames", 0)),
            lead_car_visible=bool(getattr(lead_car_state, "present", False)),
            lead_car_label=str(getattr(lead_car_state, "label", "")),
            lead_car_confidence=float(getattr(lead_car_state, "confidence", 0.0)),
            lead_car_offset=getattr(lead_car_state, "center_offset", None),
            lead_car_box=getattr(lead_car_state, "box", None),
            lead_car_distance_level=str(getattr(lead_car_state, "distance_level", UNKNOWN)),
            lead_car_box_height_ratio=float(getattr(lead_car_state, "box_height_ratio", 0.0)),
            lead_car_box_area_ratio=float(getattr(lead_car_state, "box_area_ratio", 0.0)),
            lead_car_bottom_ratio=float(getattr(lead_car_state, "bottom_ratio", 0.0)),
            lead_car_stable_frames=int(getattr(lead_car_state, "stable_frames", 0)),
            lead_car_lost_frames=int(getattr(lead_car_state, "lost_frames", 0)),
            frame_ok=health.frame_ok,
            detections_count=detection.count,
            health=health,
            line_lost_ms=line_lost_ms,
            line_lost_timed_out=line_lost_timed_out,
        )

    def _effective_traffic(self, traffic_light: str, now_ms: int) -> str:
        traffic = (traffic_light or UNKNOWN).upper()
        if traffic in {RED, YELLOW, GREEN}:
            self.last_traffic = traffic
            self.unknown_since_ms = None
            return traffic

        if self.unknown_since_ms is None:
            self.unknown_since_ms = now_ms
        if self.last_traffic != UNKNOWN and now_ms - self.unknown_since_ms < self.config.unknown_hold_ms:
            return self.last_traffic
        return UNKNOWN

    def _line_lost_status(self, lane_valid: bool, now_ms: int) -> tuple[int, bool]:
        if lane_valid:
            self.line_lost_since_ms = None
            return 0, False

        if self.line_lost_since_ms is None:
            self.line_lost_since_ms = now_ms
        line_lost_ms = max(0, now_ms - self.line_lost_since_ms)
        return line_lost_ms, line_lost_ms > self.config.line_lost_timeout_ms

    def _health(self, detection: DetectionSnapshot, frame_age_ms: int, perception_age_ms: int) -> RuntimeHealth:
        if frame_age_ms > self.config.frame_stale_ms:
            return RuntimeHealth(stale=True, error_reason="frame_stale")
        if perception_age_ms > self.config.perception_stale_ms:
            return RuntimeHealth(stale=True, error_reason="perception_stale")
        if not detection.ok:
            return RuntimeHealth(detector_ok=False, error_reason=detection.error or "detector_error")
        return RuntimeHealth()
