from __future__ import annotations

from collections import deque
from typing import Iterable, Sequence

import cv2
import numpy as np

from .yolo_postprocess import Detection


RED = "RED"
YELLOW = "YELLOW"
GREEN = "GREEN"
UNKNOWN = "UNKNOWN"


class TrafficLightRecognizer:
    def __init__(
        self,
        traffic_labels: Sequence[str],
        stable_frames: int = 3,
        hold_frames: int = 8,
        min_color_ratio: float = 0.02,
    ):
        self.traffic_labels = {label.lower().replace("_", " ") for label in traffic_labels}
        self.stable_frames = max(1, stable_frames)
        self.hold_frames = max(0, hold_frames)
        self.min_color_ratio = min_color_ratio
        self.history = deque(maxlen=self.stable_frames)
        self.state = UNKNOWN
        self.last_instant = UNKNOWN
        self.missing_count = 0

    def update(self, frame: np.ndarray, detections: Iterable[Detection]) -> str:
        candidate = self._select_candidate(detections)
        if candidate is None:
            self.last_instant = UNKNOWN
            self.missing_count += 1
            if self.missing_count > self.hold_frames:
                self.state = UNKNOWN
                self.history.clear()
            return self.state

        self.missing_count = 0
        instant = self._classify_roi(frame, candidate.box)
        self.last_instant = instant
        self.history.append(instant)
        if len(self.history) == self.stable_frames and len(set(self.history)) == 1:
            self.state = self.history[0]
        return self.state

    def _select_candidate(self, detections: Iterable[Detection]) -> Detection | None:
        candidates = []
        for det in detections:
            label_norm = det.label.lower().replace("_", " ")
            if label_norm in self.traffic_labels:
                candidates.append(det)
        if not candidates:
            return None
        return max(candidates, key=lambda item: item.score)

    def _classify_roi(self, frame: np.ndarray, box: tuple[int, int, int, int]) -> str:
        h, w = frame.shape[:2]
        x1, y1, x2, y2 = box
        x1, x2 = max(0, x1), min(w, x2)
        y1, y2 = max(0, y1), min(h, y2)
        if x2 <= x1 or y2 <= y1:
            return UNKNOWN

        roi = frame[y1:y2, x1:x2]
        if roi.size == 0:
            return UNKNOWN

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        red1 = cv2.inRange(hsv, (0, 70, 80), (10, 255, 255))
        red2 = cv2.inRange(hsv, (170, 70, 80), (180, 255, 255))
        yellow = cv2.inRange(hsv, (18, 70, 80), (34, 255, 255))
        green = cv2.inRange(hsv, (35, 60, 70), (90, 255, 255))
        area = max(1, roi.shape[0] * roi.shape[1])
        red_ratio = float(np.count_nonzero(red1 | red2)) / area
        yellow_ratio = float(np.count_nonzero(yellow)) / area
        green_ratio = float(np.count_nonzero(green)) / area

        if (
            red_ratio < self.min_color_ratio
            and yellow_ratio < self.min_color_ratio
            and green_ratio < self.min_color_ratio
        ):
            return UNKNOWN
        ratios = {
            RED: red_ratio,
            YELLOW: yellow_ratio,
            GREEN: green_ratio,
        }
        return max(ratios, key=ratios.get)
