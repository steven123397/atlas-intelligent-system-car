from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import cv2
import numpy as np


@dataclass(frozen=True)
class LaneDetectorConfig:
    roi_top_ratio: float = 0.42
    roi_bottom_ratio: float = 0.98
    scan_band_count: int = 7
    scan_band_height: int = 18
    min_component_width: int = 8
    max_component_width_ratio: float = 0.22
    min_component_pixels: int = 35
    min_valid_bands: int = 3
    lane_width_ratio: float = 0.58
    lane_width_min_ratio: float = 0.40
    lane_width_max_ratio: float = 0.9
    edge_margin_ratio: float = 0.02
    road_v_max: int = 145
    road_s_max: int = 100
    road_bottom_touch_ratio: float = 0.12
    road_bottom_min_ratio: float = 0.05
    road_min_area_ratio: float = 0.01
    road_close_size: int = 45
    road_dilate_size: int = 25
    white_s_max: int = 95
    white_v_min: int = 145
    white_gray_min: int = 145
    center_smoothing_alpha: float = 0.55
    max_center_jump_ratio: float = 0.22


@dataclass(frozen=True)
class LineComponent:
    center: float
    pixels: int
    width: int


class LaneDetector:
    def __init__(self, min_pixels: int = 80, config: LaneDetectorConfig | None = None):
        self.min_pixels = min_pixels
        self.config = config or LaneDetectorConfig()
        self.last_center_x: float | None = None

    def detect(self, frame: np.ndarray) -> Optional[float]:
        h, w = frame.shape[:2]
        center_x = self._estimate_center_x(frame)
        if center_x is None:
            return None
        center_x = self._stabilize_center(center_x, w)
        offset = (center_x - (w / 2.0)) / (w / 2.0)
        return float(np.clip(offset, -1.0, 1.0))

    def reset(self) -> None:
        self.last_center_x = None

    def _stabilize_center(self, center_x: float, image_width: int) -> float:
        if self.last_center_x is None:
            self.last_center_x = center_x
            return center_x

        cfg = self.config
        max_jump = max(1.0, image_width * cfg.max_center_jump_ratio)
        delta = center_x - self.last_center_x
        if abs(delta) > max_jump:
            center_x = self.last_center_x + float(np.sign(delta)) * max_jump

        alpha = float(np.clip(cfg.center_smoothing_alpha, 0.0, 1.0))
        center_x = alpha * center_x + (1.0 - alpha) * self.last_center_x
        self.last_center_x = center_x
        return center_x

    def _estimate_center_x(self, frame: np.ndarray) -> float | None:
        h, w = frame.shape[:2]
        cfg = self.config
        y0 = int(h * cfg.roi_top_ratio)
        y1 = int(h * cfg.roi_bottom_ratio)
        if y1 <= y0:
            return None

        roi = frame[y0:y1, :]
        road_mask = self._road_mask(roi)
        line_mask = self._line_mask(roi, road_mask)
        if int(np.count_nonzero(line_mask)) < self.min_pixels:
            return None

        lane_width = w * cfg.lane_width_ratio
        center_votes: list[tuple[float, float]] = []
        band_centers = self._scan_band_centers(line_mask.shape[0], cfg.scan_band_count)

        for band_y in band_centers:
            half = max(1, cfg.scan_band_height // 2)
            band_top = max(0, band_y - half)
            band_bottom = min(line_mask.shape[0], band_y + half)
            if band_bottom <= band_top:
                continue
            band = line_mask[band_top:band_bottom, :]
            components = self._line_components(band, w)
            center = self._center_from_components(components, w, lane_width)
            if center is None:
                continue
            y_weight = 1.0 + 1.5 * (band_y / max(1, line_mask.shape[0] - 1))
            confidence = center[1] if center[1] is not None else 0.5
            center_votes.append((center[0], y_weight * max(0.25, confidence)))

        if len(center_votes) < cfg.min_valid_bands:
            return None

        return self._weighted_median(center_votes)

    def _road_mask(self, roi: np.ndarray) -> np.ndarray:
        cfg = self.config
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        dark = cv2.inRange(hsv, (0, 0, 0), (180, cfg.road_s_max, cfg.road_v_max))
        kernel = np.ones((7, 7), np.uint8)
        dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, kernel)
        dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, kernel)

        roi_h = roi.shape[0]
        bottom_start = int(roi_h * (1.0 - cfg.road_bottom_touch_ratio))
        bottom = dark[bottom_start:, :]
        if bottom.size and np.count_nonzero(bottom) < bottom.size * cfg.road_bottom_min_ratio:
            return np.zeros_like(dark)

        labels_count, labels, stats, _ = cv2.connectedComponentsWithStats(dark, connectivity=8)
        if labels_count <= 1:
            return dark

        min_touch_y = int(roi_h * (1.0 - cfg.road_bottom_touch_ratio))
        min_area = int(roi.shape[0] * roi.shape[1] * cfg.road_min_area_ratio)
        road = np.zeros_like(dark)
        best_label = 0
        best_score = -1
        for label in range(1, labels_count):
            x, y, width, height, area = stats[label]
            if area <= 0:
                continue
            touches_bottom = y + height >= min_touch_y
            if touches_bottom and area >= min_area:
                road[labels == label] = 255
            score = int(area) + (roi.shape[1] * roi_h if touches_bottom else 0)
            if score > best_score:
                best_score = score
                best_label = label

        if int(np.count_nonzero(road)) == 0 and best_label:
            road[labels == best_label] = 255
        elif int(np.count_nonzero(road)) == 0:
            road = dark

        close_size = max(3, cfg.road_close_size | 1)
        road = cv2.morphologyEx(road, cv2.MORPH_CLOSE, np.ones((close_size, close_size), np.uint8))
        dilate_size = max(3, cfg.road_dilate_size | 1)
        road = cv2.dilate(road, np.ones((dilate_size, dilate_size), np.uint8))
        return road

    def _line_mask(self, roi: np.ndarray, road_mask: np.ndarray) -> np.ndarray:
        cfg = self.config
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        _, otsu = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        white_hsv = cv2.inRange(hsv, (0, 0, cfg.white_v_min), (180, cfg.white_s_max, 255))
        white_gray = cv2.inRange(gray, cfg.white_gray_min, 255)
        white = cv2.bitwise_and(cv2.bitwise_or(otsu, white_gray), white_hsv)
        white = cv2.bitwise_and(white, road_mask)
        kernel = np.ones((3, 5), np.uint8)
        white = cv2.morphologyEx(white, cv2.MORPH_OPEN, kernel)
        white = cv2.morphologyEx(white, cv2.MORPH_CLOSE, kernel)
        return white

    def _scan_band_centers(self, roi_height: int, count: int) -> list[int]:
        count = max(1, count)
        low = int(roi_height * 0.18)
        high = int(roi_height * 0.95)
        return [int(v) for v in np.linspace(high, low, count)]

    def _line_components(self, band: np.ndarray, image_width: int) -> list[LineComponent]:
        cfg = self.config
        projection = np.count_nonzero(band, axis=0)
        active = projection >= max(2, int(band.shape[0] * 0.2))
        components: list[LineComponent] = []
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
        components: list[LineComponent],
        projection: np.ndarray,
        start: int,
        end: int,
        image_width: int,
    ) -> None:
        width = end - start + 1
        cfg = self.config
        margin = image_width * cfg.edge_margin_ratio
        if width < cfg.min_component_width:
            return
        if width > image_width * cfg.max_component_width_ratio:
            return
        if end < margin or start > image_width - margin:
            return
        pixels = int(np.sum(projection[start : end + 1]))
        if pixels < cfg.min_component_pixels:
            return
        xs = np.arange(start, end + 1)
        weights = projection[start : end + 1]
        center = float(np.average(xs, weights=weights))
        components.append(LineComponent(center=center, pixels=pixels, width=width))

    def _center_from_components(
        self,
        components: list[LineComponent],
        image_width: int,
        lane_width: float,
    ) -> tuple[float, float | None] | None:
        cfg = self.config
        if not components:
            return None

        components = sorted(components, key=lambda item: item.center)
        image_center = image_width / 2.0
        min_width = image_width * cfg.lane_width_min_ratio
        max_width = image_width * cfg.lane_width_max_ratio
        best_pair: tuple[float, float] | None = None
        best_score = float("inf")

        for left_idx in range(len(components)):
            for right_idx in range(left_idx + 1, len(components)):
                left_component = components[left_idx]
                right_component = components[right_idx]
                left = left_component.center
                right = right_component.center
                width = right - left
                if width < min_width or width > max_width:
                    continue
                center = (left + right) / 2.0
                support = min(1.0, (left_component.pixels + right_component.pixels) / 400.0)
                score = abs(center - image_center) + 0.25 * abs(width - lane_width) - 35.0 * support
                if score < best_score:
                    best_score = score
                    best_pair = (center, 1.0)

        if best_pair is not None:
            return best_pair

        best_component = max(components, key=lambda item: item.pixels)
        if best_component.center < image_center:
            center = best_component.center + lane_width / 2.0
        else:
            center = best_component.center - lane_width / 2.0
        confidence = min(0.8, best_component.pixels / 220.0)
        return (float(np.clip(center, 0.0, image_width - 1.0)), confidence)

    @staticmethod
    def _weighted_median(values: list[tuple[float, float]]) -> float:
        if not values:
            raise ValueError("weighted median requires at least one value")
        values = sorted(values, key=lambda item: item[0])
        total = sum(max(0.0, weight) for _, weight in values)
        if total <= 0:
            return float(np.median([value for value, _ in values]))
        threshold = total / 2.0
        acc = 0.0
        for value, weight in values:
            acc += max(0.0, weight)
            if acc >= threshold:
                return float(value)
        return float(values[-1][0])
