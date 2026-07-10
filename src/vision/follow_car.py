from __future__ import annotations

from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, Iterable, Sequence

import numpy as np

if TYPE_CHECKING:
    from .yolo_postprocess import Detection


UNKNOWN = "UNKNOWN"
FAR = "FAR"
MID = "MID"
NEAR = "NEAR"
TOO_CLOSE = "TOO_CLOSE"


@dataclass(frozen=True)
class FollowCarState:
    present: bool = False
    label: str = ""
    confidence: float = 0.0
    center_offset: float | None = None
    box: tuple[int, int, int, int] | None = None
    box_height_ratio: float = 0.0
    box_area_ratio: float = 0.0
    bottom_ratio: float = 0.0
    distance_level: str = UNKNOWN
    stable_frames: int = 0
    lost_frames: int = 0


@dataclass(frozen=True)
class _FollowCandidate:
    detection: Detection
    box: tuple[int, int, int, int]
    center_offset: float
    height_ratio: float
    area_ratio: float
    bottom_ratio: float


class FollowCarRecognizer:
    def __init__(
        self,
        lead_labels: Sequence[str],
        min_confidence: float = 0.25,
        hold_frames: int = 3,
        lost_timeout_frames: int = 10,
        lateral_limit: float = 0.75,
        min_bottom_ratio: float = 0.30,
        max_switch_offset_delta: float = 0.35,
        max_switch_area_ratio_delta: float = 0.12,
        switch_confirm_frames: int = 2,
        distance_hold_frames: int = 2,
        mid_height_ratio: float = 0.12,
        near_height_ratio: float = 0.32,
        too_close_height_ratio: float = 0.52,
        mid_area_ratio: float = 0.02,
        near_area_ratio: float = 0.10,
        too_close_area_ratio: float = 0.22,
    ):
        self.lead_labels = {self._normalize_label(label) for label in lead_labels}
        self.min_confidence = float(min_confidence)
        self.hold_frames = max(0, int(hold_frames))
        self.lost_timeout_frames = max(self.hold_frames, int(lost_timeout_frames))
        self.lateral_limit = max(0.0, min(1.0, float(lateral_limit)))
        self.min_bottom_ratio = max(0.0, min(1.0, float(min_bottom_ratio)))
        self.max_switch_offset_delta = max(0.0, float(max_switch_offset_delta))
        self.max_switch_area_ratio_delta = max(0.0, float(max_switch_area_ratio_delta))
        self.switch_confirm_frames = max(1, int(switch_confirm_frames))
        self.distance_hold_frames = max(1, int(distance_hold_frames))
        self.mid_height_ratio = float(mid_height_ratio)
        self.near_height_ratio = float(near_height_ratio)
        self.too_close_height_ratio = float(too_close_height_ratio)
        self.mid_area_ratio = float(mid_area_ratio)
        self.near_area_ratio = float(near_area_ratio)
        self.too_close_area_ratio = float(too_close_area_ratio)
        self.state = FollowCarState()
        self.missing_count = 0
        self.pending_switch_count = 0
        self.pending_distance_level = UNKNOWN
        self.pending_distance_count = 0

    def reset(self) -> None:
        self.state = FollowCarState()
        self.missing_count = 0
        self.pending_switch_count = 0
        self.pending_distance_level = UNKNOWN
        self.pending_distance_count = 0

    def update(self, frame: np.ndarray, detections: Iterable[Detection]) -> FollowCarState:
        candidate = self._select_candidate(frame, detections)
        if candidate is None:
            self.missing_count += 1
            if self.state.present and self.missing_count <= self.hold_frames:
                self.state = replace(self.state, lost_frames=self.missing_count)
                return self.state
            if self.state.present and self.missing_count <= self.lost_timeout_frames:
                self.state = replace(self.state, present=False, lost_frames=self.missing_count)
                return self.state
            self.state = FollowCarState(lost_frames=self.missing_count)
            return self.state

        self.missing_count = 0
        raw_distance_level = self._distance_level(candidate.height_ratio, candidate.area_ratio)
        if raw_distance_level != TOO_CLOSE and self._is_unconfirmed_switch(candidate):
            return replace(self.state, lost_frames=0)

        distance_level = self._stable_distance_level(raw_distance_level)
        stable_frames = self.state.stable_frames + 1 if self.state.present else 1
        self.state = FollowCarState(
            present=True,
            label=candidate.detection.label,
            confidence=float(candidate.detection.score),
            center_offset=candidate.center_offset,
            box=candidate.box,
            box_height_ratio=candidate.height_ratio,
            box_area_ratio=candidate.area_ratio,
            bottom_ratio=candidate.bottom_ratio,
            distance_level=distance_level,
            stable_frames=stable_frames,
            lost_frames=0,
        )
        return self.state

    def _select_candidate(self, frame: np.ndarray, detections: Iterable[Detection]) -> _FollowCandidate | None:
        h, w = frame.shape[:2]
        candidates: list[tuple[float, _FollowCandidate]] = []
        image_center = max(1.0, w / 2.0)
        image_area = max(1, w * h)
        for det in detections:
            if self._normalize_label(det.label) not in self.lead_labels:
                continue
            if det.score < self.min_confidence:
                continue
            x1, y1, x2, y2 = self._clip_box(det.box, w, h)
            box_w = max(0, x2 - x1)
            box_h = max(0, y2 - y1)
            if box_w <= 0 or box_h <= 0:
                continue
            center_offset = float(np.clip((((x1 + x2) / 2.0) - image_center) / image_center, -1.0, 1.0))
            bottom_ratio = y2 / max(1, h)
            if abs(center_offset) > self.lateral_limit or bottom_ratio < self.min_bottom_ratio:
                continue
            area_ratio = (box_w * box_h) / image_area
            height_ratio = box_h / max(1, h)
            candidate = _FollowCandidate(
                detection=det,
                box=(x1, y1, x2, y2),
                center_offset=center_offset,
                height_ratio=float(height_ratio),
                area_ratio=float(area_ratio),
                bottom_ratio=float(bottom_ratio),
            )
            score = self._candidate_score(candidate)
            candidates.append((score, candidate))
        if not candidates:
            return None
        return max(candidates, key=lambda item: item[0])[1]

    def _candidate_score(self, candidate: _FollowCandidate) -> float:
        score = float(candidate.detection.score)
        score -= 0.15 * abs(candidate.center_offset)
        score += min(0.2, candidate.area_ratio)
        if self.state.present and self.state.center_offset is not None:
            offset_delta = abs(candidate.center_offset - self.state.center_offset)
            area_delta = abs(candidate.area_ratio - self.state.box_area_ratio)
            score += max(0.0, 0.25 * (1.0 - offset_delta))
            score += max(0.0, 0.15 * (1.0 - area_delta * 8.0))
        return score

    def _is_unconfirmed_switch(self, candidate: _FollowCandidate) -> bool:
        if not self.state.present or self.state.center_offset is None:
            self.pending_switch_count = 0
            return False
        offset_delta = abs(candidate.center_offset - self.state.center_offset)
        area_delta = abs(candidate.area_ratio - self.state.box_area_ratio)
        is_switch = (
            offset_delta > self.max_switch_offset_delta
            or area_delta > self.max_switch_area_ratio_delta
        )
        if not is_switch:
            self.pending_switch_count = 0
            return False
        self.pending_switch_count += 1
        if self.pending_switch_count < self.switch_confirm_frames:
            return True
        self.pending_switch_count = 0
        return False

    def _stable_distance_level(self, current_level: str) -> str:
        if current_level == TOO_CLOSE:
            self.pending_distance_level = current_level
            self.pending_distance_count = self.distance_hold_frames
            return current_level
        if not self.state.present or self.state.distance_level == UNKNOWN:
            self.pending_distance_level = current_level
            self.pending_distance_count = 1
            return current_level
        if current_level == self.state.distance_level:
            self.pending_distance_level = current_level
            self.pending_distance_count = 0
            return current_level
        if current_level != self.pending_distance_level:
            self.pending_distance_level = current_level
            self.pending_distance_count = 1
        else:
            self.pending_distance_count += 1
        if self.pending_distance_count >= self.distance_hold_frames:
            return current_level
        return self.state.distance_level

    def _distance_level(self, height_ratio: float, area_ratio: float) -> str:
        if height_ratio >= self.too_close_height_ratio or area_ratio >= self.too_close_area_ratio:
            return TOO_CLOSE
        if height_ratio >= self.near_height_ratio or area_ratio >= self.near_area_ratio:
            return NEAR
        if height_ratio >= self.mid_height_ratio or area_ratio >= self.mid_area_ratio:
            return MID
        return FAR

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
