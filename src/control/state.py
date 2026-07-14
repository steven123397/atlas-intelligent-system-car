from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Any, Optional, Sequence


def monotonic_ms() -> int:
    return int(time.monotonic() * 1000)


@dataclass
class FramePacket:
    frame_id: int
    timestamp_ms: int
    source: str
    image: Any = None

    @classmethod
    def create(cls, frame_id: int, source: str, image: Any = None) -> "FramePacket":
        return cls(frame_id=frame_id, timestamp_ms=monotonic_ms(), source=source, image=image)

    def age_ms(self, now_ms: int | None = None) -> int:
        now = monotonic_ms() if now_ms is None else now_ms
        return max(0, now - self.timestamp_ms)


@dataclass
class DetectionSnapshot:
    detections: Sequence[Any] = field(default_factory=tuple)
    timestamp_ms: int = field(default_factory=monotonic_ms)
    latency_ms: float = 0.0
    ok: bool = True
    error: str = ""

    @property
    def count(self) -> int:
        return len(self.detections)

    def age_ms(self, now_ms: int | None = None) -> int:
        now = monotonic_ms() if now_ms is None else now_ms
        return max(0, now - self.timestamp_ms)


@dataclass
class RuntimeHealth:
    frame_ok: bool = True
    detector_ok: bool = True
    serial_ok: bool = True
    stale: bool = False
    error_reason: str = ""

    @property
    def ok(self) -> bool:
        return self.frame_ok and self.detector_ok and self.serial_ok and not self.stale


@dataclass
class PerceptionState:
    frame_id: int = -1
    timestamp_ms: int = 0
    frame_age_ms: int = 0
    perception_age_ms: int = 0
    lane_valid: bool = False
    lane_offset: Optional[float] = None
    lane_type: str = "unknown"
    lane_reason: str = ""
    lane_left_x: Optional[float] = None
    lane_right_x: Optional[float] = None
    lane_left_curve: tuple[tuple[int, int], ...] = ()
    lane_right_curve: tuple[tuple[int, int], ...] = ()
    lane_center_curve: tuple[tuple[int, int], ...] = ()
    traffic_light: str = "UNKNOWN"
    traffic_confidence: float = 0.0
    obstacle_state: str = "CLEAR"
    obstacle_present: bool = False
    obstacle_confidence: float = 0.0
    obstacle_label: str = ""
    obstacle_center_offset: Optional[float] = None
    obstacle_side: str = "UNKNOWN"
    obstacle_distance_level: str = "UNKNOWN"
    obstacle_threat_level: str = "CLEAR"
    obstacle_box_height_ratio: float = 0.0
    obstacle_box_area_ratio: float = 0.0
    obstacle_bottom_ratio: float = 0.0
    obstacle_stable_frames: int = 0
    obstacle_lost_frames: int = 0
    lead_car_visible: bool = False
    lead_car_label: str = ""
    lead_car_confidence: float = 0.0
    lead_car_offset: Optional[float] = None
    lead_car_box: tuple[int, int, int, int] | None = None
    lead_car_distance_level: str = "UNKNOWN"
    lead_car_box_height_ratio: float = 0.0
    lead_car_box_area_ratio: float = 0.0
    lead_car_bottom_ratio: float = 0.0
    lead_car_stable_frames: int = 0
    lead_car_lost_frames: int = 0
    target_car_visible: bool = False
    target_car_offset: Optional[float] = None
    target_car_distance_level: str = "UNKNOWN"
    line_valid: Optional[bool] = None
    line_center_x: Optional[float] = None
    image_width: Optional[int] = None
    confidence: float = 0.0
    frame_ok: bool = True
    detections_count: int = 0
    health: RuntimeHealth = field(default_factory=RuntimeHealth)
    line_lost_ms: int = 0
    line_lost_timed_out: bool = False

    def __post_init__(self) -> None:
        if self.line_valid is None:
            self.line_valid = self.lane_valid
        else:
            self.lane_valid = bool(self.line_valid)
        if self.confidence and not self.traffic_confidence:
            self.traffic_confidence = self.confidence
        elif self.traffic_confidence and not self.confidence:
            self.confidence = self.traffic_confidence
        if self.lead_car_visible:
            self.target_car_visible = True
            self.target_car_offset = self.lead_car_offset
            self.target_car_distance_level = self.lead_car_distance_level
        elif self.target_car_visible:
            self.lead_car_visible = True
            self.lead_car_offset = self.target_car_offset
            self.lead_car_distance_level = self.target_car_distance_level
        self.frame_ok = self.frame_ok and self.health.frame_ok
