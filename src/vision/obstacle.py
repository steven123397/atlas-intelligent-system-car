from __future__ import annotations

from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, Iterable, Sequence

import numpy as np

if TYPE_CHECKING:
    from .yolo_postprocess import Detection


CLEAR = "CLEAR"
WATCH = "WATCH"
BLOCKED = "BLOCKED"
CRITICAL = "CRITICAL"

FAR = "FAR"
MID = "MID"
NEAR = "NEAR"
TOO_CLOSE = "TOO_CLOSE"

LEFT = "LEFT"
CENTER = "CENTER"
RIGHT = "RIGHT"
UNKNOWN = "UNKNOWN"


@dataclass(frozen=True)
class ObstacleState:
    present: bool = False
    confidence: float = 0.0
    label: str = ""
    center_offset: float | None = None
    side: str = UNKNOWN
    distance_level: str = UNKNOWN
    threat_level: str = CLEAR
    box_height_ratio: float = 0.0
    box_area_ratio: float = 0.0
    bottom_ratio: float = 0.0
    stable_frames: int = 0
    lost_frames: int = 0


class ObstacleRecognizer:
    def __init__(
        self,
        labels: Sequence[str],
        enabled: bool = True,
        min_confidence: float = 0.30,
        hold_frames: int = 3,
        lateral_limit: float = 0.95,
        corridor_half_width: float = 0.45,
        roi_bottom_min_ratio: float = 0.45,
        side_threshold: float = 0.15,
        mid_height_ratio: float = 0.16,
        near_height_ratio: float = 0.30,
        too_close_height_ratio: float = 0.48,
        mid_area_ratio: float = 0.025,
        near_area_ratio: float = 0.10,
        too_close_area_ratio: float = 0.22,
        critical_bottom_ratio: float = 0.82,
    ):
        self.enabled = bool(enabled)
        self.labels = {self._normalize_label(label) for label in labels}
        self.min_confidence = float(min_confidence)
        self.hold_frames = max(0, int(hold_frames))
        self.lateral_limit = max(0.0, min(1.0, float(lateral_limit)))
        self.corridor_half_width = max(0.0, min(1.0, float(corridor_half_width)))
        self.roi_bottom_min_ratio = max(0.0, min(1.0, float(roi_bottom_min_ratio)))
        self.side_threshold = max(0.0, min(1.0, float(side_threshold)))
        self.mid_height_ratio = float(mid_height_ratio)
        self.near_height_ratio = float(near_height_ratio)
        self.too_close_height_ratio = float(too_close_height_ratio)
        self.mid_area_ratio = float(mid_area_ratio)
        self.near_area_ratio = float(near_area_ratio)
        self.too_close_area_ratio = float(too_close_area_ratio)
        self.critical_bottom_ratio = max(0.0, min(1.0, float(critical_bottom_ratio)))
        self.state = ObstacleState()
        self.missing_count = 0

    def reset(self) -> None:
        self.state = ObstacleState()
        self.missing_count = 0

    def update(self, frame: np.ndarray, detections: Iterable[Detection]) -> ObstacleState:
        if not self.enabled or not self.labels:
            self.state = ObstacleState()
            self.missing_count = 0
            return self.state

        candidate = self._select_candidate(frame, detections)
        if candidate is None:
            self.missing_count += 1
            if self.state.present and self.missing_count <= self.hold_frames:
                self.state = replace(self.state, lost_frames=self.missing_count)
                return self.state
            self.state = ObstacleState(lost_frames=self.missing_count)
            return self.state

        self.missing_count = 0
        h, w = frame.shape[:2]
        x1, y1, x2, y2 = self._clip_box(candidate.box, w, h)
        box_w = max(0, x2 - x1)
        box_h = max(0, y2 - y1)
        if box_w <= 0 or box_h <= 0:
            self.state = ObstacleState(lost_frames=self.missing_count)
            return self.state

        image_center = max(1.0, w / 2.0)
        image_area = max(1, w * h)
        center_x = (x1 + x2) / 2.0
        center_offset = float(np.clip((center_x - image_center) / image_center, -1.0, 1.0))
        height_ratio = float(box_h / max(1, h))
        area_ratio = float((box_w * box_h) / image_area)
        bottom_ratio = float(y2 / max(1, h))
        distance_level = self._distance_level(height_ratio, area_ratio, bottom_ratio)
        threat_level = self._threat_level(center_offset, distance_level, bottom_ratio)
        side = self._side(center_offset)
        stable_frames = self.state.stable_frames + 1 if self.state.present else 1

        self.state = ObstacleState(
            present=True,
            confidence=float(candidate.score),
            label=candidate.label,
            center_offset=center_offset,
            side=side,
            distance_level=distance_level,
            threat_level=threat_level,
            box_height_ratio=height_ratio,
            box_area_ratio=area_ratio,
            bottom_ratio=bottom_ratio,
            stable_frames=stable_frames,
            lost_frames=0,
        )
        return self.state

    def _select_candidate(self, frame: np.ndarray, detections: Iterable[Detection]) -> Detection | None:
        h, w = frame.shape[:2]
        image_center = max(1.0, w / 2.0)
        image_area = max(1, w * h)
        candidates: list[tuple[float, Detection]] = []
        for det in detections:
            if self._normalize_label(det.label) not in self.labels:
                continue
            if det.score < self.min_confidence:
                continue
            x1, y1, x2, y2 = self._clip_box(det.box, w, h)
            box_w = max(0, x2 - x1)
            box_h = max(0, y2 - y1)
            if box_w <= 0 or box_h <= 0:
                continue
            center_offset = abs((((x1 + x2) / 2.0) - image_center) / image_center)
            bottom_ratio = y2 / max(1, h)
            if center_offset > self.lateral_limit or bottom_ratio < self.roi_bottom_min_ratio:
                continue
            area_ratio = (box_w * box_h) / image_area
            height_ratio = box_h / max(1, h)
            risk_score = (
                float(det.score)
                + 0.6 * bottom_ratio
                + 0.5 * height_ratio
                + 0.4 * min(1.0, area_ratio * 4.0)
                - 0.15 * center_offset
            )
            candidates.append((risk_score, det))
        if not candidates:
            return None
        return max(candidates, key=lambda item: item[0])[1]

    def _distance_level(self, height_ratio: float, area_ratio: float, bottom_ratio: float) -> str:
        if (
            height_ratio >= self.too_close_height_ratio
            or area_ratio >= self.too_close_area_ratio
            or bottom_ratio >= self.critical_bottom_ratio
        ):
            return TOO_CLOSE
        if height_ratio >= self.near_height_ratio or area_ratio >= self.near_area_ratio:
            return NEAR
        if height_ratio >= self.mid_height_ratio or area_ratio >= self.mid_area_ratio:
            return MID
        return FAR

    def _threat_level(self, center_offset: float, distance_level: str, bottom_ratio: float) -> str:
        if distance_level == TOO_CLOSE:
            return CRITICAL
        in_corridor = abs(center_offset) <= self.corridor_half_width
        if in_corridor and distance_level in {MID, NEAR}:
            return BLOCKED
        if in_corridor or distance_level in {MID, NEAR} or bottom_ratio >= self.roi_bottom_min_ratio:
            return WATCH
        return CLEAR

    def _side(self, center_offset: float) -> str:
        if center_offset < -self.side_threshold:
            return LEFT
        if center_offset > self.side_threshold:
            return RIGHT
        return CENTER

    @staticmethod
    def _clip_box(box: tuple[int, int, int, int], width: int, height: int) -> tuple[int, int, int, int]:
        x1, y1, x2, y2 = box
        return (
            max(0, min(width, x1)),
            max(0, min(height, y1)),
            max(0, min(width, x2)),
            max(0, min(height, y2)),
        )

    @staticmethod
    def _normalize_label(label: str) -> str:
        return label.lower().replace("_", " ").strip()
