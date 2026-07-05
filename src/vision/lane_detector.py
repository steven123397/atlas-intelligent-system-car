from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np


@dataclass(frozen=True)
class LaneDetectorConfig:
    roi_top_ratio: float = 0.45
    roi_bottom_ratio: float = 0.98
    scan_band_count: int = 7
    scan_band_height: int = 18
    min_component_width: int = 8
    max_component_width_ratio: float = 0.35
    min_component_pixels: int = 35
    min_valid_bands: int = 2
    lane_width_ratio: float = 0.58
    lane_width_min_ratio: float = 0.28
    lane_width_max_ratio: float = 0.9


class LaneDetector:
    def __init__(self, min_pixels: int = 80, config: LaneDetectorConfig | None = None):
        self.min_pixels = min_pixels
        self.config = config or LaneDetectorConfig()

    def detect(self, frame: np.ndarray) -> Optional[float]:
        h, w = frame.shape[:2]
        center_x = self._estimate_center_x(frame)
        if center_x is None:
            return None
        offset = (center_x - (w / 2.0)) / (w / 2.0)
        return float(np.clip(offset, -1.0, 1.0))

    def _estimate_center_x(self, frame: np.ndarray) -> float | None:
        h, w = frame.shape[:2]
        cfg = self.config
        y0 = int(h * cfg.roi_top_ratio)
        y1 = int(h * cfg.roi_bottom_ratio)
        if y1 <= y0:
            return None

        roi = frame[y0:y1, :]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        _, otsu = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        high = cv2.inRange(gray, 180, 255)
        binary = cv2.bitwise_or(otsu, high)
        kernel = np.ones((3, 5), np.uint8)
        binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
        if int(np.count_nonzero(binary)) < self.min_pixels:
            return None

        lane_width = w * cfg.lane_width_ratio
        center_votes: list[float] = []
        band_centers = self._scan_band_centers(binary.shape[0], cfg.scan_band_count)

        for band_y in band_centers:
            half = max(1, cfg.scan_band_height // 2)
            band_top = max(0, band_y - half)
            band_bottom = min(binary.shape[0], band_y + half)
            if band_bottom <= band_top:
                continue
            band = binary[band_top:band_bottom, :]
            components = self._line_components(band, w)
            center = self._center_from_components(components, w, lane_width)
            if center is None:
                continue
            center_votes.append(center[0])

        if len(center_votes) < cfg.min_valid_bands:
            return None

        return float(np.median(center_votes))

    def _scan_band_centers(self, roi_height: int, count: int) -> list[int]:
        count = max(1, count)
        low = int(roi_height * 0.18)
        high = int(roi_height * 0.95)
        return [int(v) for v in np.linspace(high, low, count)]

    def _line_components(self, band: np.ndarray, image_width: int) -> list[tuple[float, int]]:
        cfg = self.config
        projection = np.count_nonzero(band, axis=0)
        active = projection >= max(2, int(band.shape[0] * 0.2))
        components: list[tuple[float, int]] = []
        start: int | None = None
        for idx, value in enumerate(active):
            if value and start is None:
                start = idx
            elif not value and start is not None:
                self._append_component(components, projection, start, idx - 1, image_width)
                start = None
        if start is not None:
            self._append_component(components, projection, start, len(active) - 1, image_width)
        return components

    def _append_component(
        self,
        components: list[tuple[float, int]],
        projection: np.ndarray,
        start: int,
        end: int,
        image_width: int,
    ) -> None:
        width = end - start + 1
        cfg = self.config
        if width < cfg.min_component_width:
            return
        if width > image_width * cfg.max_component_width_ratio:
            return
        pixels = int(np.sum(projection[start : end + 1]))
        if pixels < cfg.min_component_pixels:
            return
        xs = np.arange(start, end + 1)
        weights = projection[start : end + 1]
        center = float(np.average(xs, weights=weights))
        components.append((center, pixels))

    def _center_from_components(
        self,
        components: list[tuple[float, int]],
        image_width: int,
        lane_width: float,
    ) -> tuple[float, float | None] | None:
        cfg = self.config
        if not components:
            return None

        components = sorted(components, key=lambda item: item[0])
        image_center = image_width / 2.0
        min_width = image_width * cfg.lane_width_min_ratio
        max_width = image_width * cfg.lane_width_max_ratio
        best_pair: tuple[float, float] | None = None
        best_score = float("inf")

        for left_idx in range(len(components)):
            for right_idx in range(left_idx + 1, len(components)):
                left = components[left_idx][0]
                right = components[right_idx][0]
                width = right - left
                if width < min_width or width > max_width:
                    continue
                center = (left + right) / 2.0
                score = abs(center - image_center) + 0.2 * abs(width - lane_width)
                if score < best_score:
                    best_score = score
                    best_pair = (center, width)

        if best_pair is not None:
            return best_pair

        nearest = min(components, key=lambda item: abs(item[0] - image_center))[0]
        if nearest < image_center:
            center = nearest + lane_width / 2.0
        else:
            center = nearest - lane_width / 2.0
        return (float(np.clip(center, 0.0, image_width - 1.0)), None)
