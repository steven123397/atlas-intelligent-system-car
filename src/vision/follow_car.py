from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Iterable, Sequence

import numpy as np

from .yolo_postprocess import Detection


UNKNOWN = "UNKNOWN"
FAR = "FAR"
MID = "MID"
NEAR = "NEAR"
TOO_CLOSE = "TOO_CLOSE"


@dataclass(frozen=True)
class FollowCarState:
    present: bool = False
    confidence: float = 0.0
    center_offset: float | None = None
    box_height_ratio: float = 0.0
    box_area_ratio: float = 0.0
    distance_level: str = UNKNOWN
    stable_frames: int = 0
    lost_frames: int = 0


class FollowCarRecognizer:
    def __init__(
        self,
        lead_labels: Sequence[str],
        min_confidence: float = 0.25,
        hold_frames: int = 3,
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
        self.mid_height_ratio = float(mid_height_ratio)
        self.near_height_ratio = float(near_height_ratio)
        self.too_close_height_ratio = float(too_close_height_ratio)
        self.mid_area_ratio = float(mid_area_ratio)
        self.near_area_ratio = float(near_area_ratio)
        self.too_close_area_ratio = float(too_close_area_ratio)
        self.state = FollowCarState()
        self.missing_count = 0

    def reset(self) -> None:
        self.state = FollowCarState()
        self.missing_count = 0

    def update(self, frame: np.ndarray, detections: Iterable[Detection]) -> FollowCarState:
        candidate = self._select_candidate(frame, detections)
        if candidate is None:
            self.missing_count += 1
            if self.state.present and self.missing_count <= self.hold_frames:
                self.state = replace(self.state, lost_frames=self.missing_count)
                return self.state
            self.state = FollowCarState(lost_frames=self.missing_count)
            return self.state

        self.missing_count = 0
        h, w = frame.shape[:2]
        x1, y1, x2, y2 = self._clip_box(candidate.box, w, h)
        box_w = max(0, x2 - x1)
        box_h = max(0, y2 - y1)
        if box_w <= 0 or box_h <= 0:
            self.state = FollowCarState(lost_frames=self.missing_count)
            return self.state

        center_x = (x1 + x2) / 2.0
        image_center = max(1.0, w / 2.0)
        center_offset = float(np.clip((center_x - image_center) / image_center, -1.0, 1.0))
        height_ratio = float(box_h / max(1, h))
        area_ratio = float((box_w * box_h) / max(1, w * h))
        distance_level = self._distance_level(height_ratio, area_ratio)
        stable_frames = self.state.stable_frames + 1 if self.state.present else 1
        self.state = FollowCarState(
            present=True,
            confidence=float(candidate.score),
            center_offset=center_offset,
            box_height_ratio=height_ratio,
            box_area_ratio=area_ratio,
            distance_level=distance_level,
            stable_frames=stable_frames,
            lost_frames=0,
        )
        return self.state

    def _select_candidate(self, frame: np.ndarray, detections: Iterable[Detection]) -> Detection | None:
        h, w = frame.shape[:2]
        candidates: list[tuple[float, Detection]] = []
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
            center_offset = abs((((x1 + x2) / 2.0) - image_center) / image_center)
            area_ratio = (box_w * box_h) / image_area
            score = float(det.score) - 0.15 * center_offset + min(0.2, area_ratio)
            candidates.append((score, det))
        if not candidates:
            return None
        return max(candidates, key=lambda item: item[0])[1]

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
