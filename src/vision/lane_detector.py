from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import cv2
import numpy as np


@dataclass(frozen=True)
class LaneDetectorConfig:
    roi_top_ratio: float = 0.52
    roi_bottom_ratio: float = 0.98
    scan_band_count: int = 7
    scan_band_height: int = 18
    scan_far_ratio: float = 0.35
    scan_near_ratio: float = 0.96
    min_component_width: int = 8
    max_component_width_ratio: float = 0.22
    min_component_pixels: int = 35
    component_projection_min_ratio: float = 0.12
    min_valid_bands: int = 3
    lane_width_ratio: float = 0.70
    lane_width_min_ratio: float = 0.30
    lane_width_max_ratio: float = 0.92
    lane_width_history_alpha: float = 0.35
    max_lane_width_history_delta_ratio: float = 0.30
    max_pair_edge_history_delta_ratio: float = 0.22
    edge_margin_ratio: float = 0.02
    road_v_max: int = 145
    road_s_max: int = 100
    road_bottom_touch_ratio: float = 0.12
    road_bottom_min_ratio: float = 0.05
    road_min_area_ratio: float = 0.01
    road_close_size: int = 45
    road_dilate_size: int = 25
    road_edge_erode: int = 8
    line_region_dilate_size: int = 45
    white_s_max: int = 95
    white_v_min: int = 145
    white_gray_min: int = 145
    center_smoothing_alpha: float = 0.55
    max_center_jump_ratio: float = 0.16
    max_raw_center_jump_ratio: float = 0.26
    center_vote_spread_ratio: float = 0.24
    history_omega: float = 0.35
    single_line_confidence: float = 0.55
    single_identity_flip_confirm_frames: int = 3
    single_identity_match_max_ratio: float = 0.24
    dual_min_valid_bands: int = 5


@dataclass(frozen=True)
class LineComponent:
    center: float
    pixels: int
    width: int


@dataclass(frozen=True)
class LaneLineCandidate:
    slope: float
    intercept: float
    area: int
    width: int
    height: int
    y_min: int
    y_max: int
    x_near: float
    x_far: float

    def x_at(self, y: float) -> float:
        return self.slope * y + self.intercept


@dataclass(frozen=True)
class BandDebug:
    y: int
    top: int
    bottom: int
    center_x: float | None
    weight: float
    components: tuple[LineComponent, ...]
    left_x: float | None = None
    right_x: float | None = None
    line_type: str = "unknown"
    lane_width: float | None = None


@dataclass(frozen=True)
class LaneVote:
    center_x: float
    weight: float
    lane_width: float | None
    line_type: str
    left_x: float | None
    right_x: float | None
    y: int


@dataclass(frozen=True)
class LaneCurve:
    points: tuple[tuple[int, int], ...] = ()

    @property
    def valid(self) -> bool:
        return len(self.points) >= 2


@dataclass
class LaneDebugSnapshot:
    image_shape: tuple[int, int]
    roi_y0: int
    roi_y1: int
    road_mask: np.ndarray | None = None
    line_mask: np.ndarray | None = None
    bands: list[BandDebug] = field(default_factory=list)
    raw_center_x: float | None = None
    center_x: float | None = None
    offset: float | None = None
    line_pixels: int = 0
    valid: bool = False
    reason: str = ""
    line_type: str = "unknown"
    left_x: float | None = None
    right_x: float | None = None
    lane_width: float | None = None
    lane_width_history: float | None = None
    rejected_votes: int = 0
    confidence: float = 0.0
    left_curve: LaneCurve = field(default_factory=LaneCurve)
    right_curve: LaneCurve = field(default_factory=LaneCurve)
    center_curve: LaneCurve = field(default_factory=LaneCurve)
    control_x: float | None = None
    control_y: int | None = None
    unreliable: bool = False
    unreliable_count: int = 0


class LaneDetector:
    def __init__(self, min_pixels: int = 80, config: LaneDetectorConfig | None = None):
        self.min_pixels = min_pixels
        self.config = config or LaneDetectorConfig()
        self.last_center_x: float | None = None
        self.last_debug: LaneDebugSnapshot | None = None
        self._smoothed_offset: float | None = None
        self._history_dir: float = 0.0
        self._lane_width_ema: float | None = None
        self._last_left_x: float | None = None
        self._last_right_x: float | None = None
        self._single_identity: str | None = None
        self._single_flip_candidate: str | None = None
        self._single_flip_count = 0
        self._unreliable_count = 0

    def detect(self, frame: np.ndarray) -> Optional[float]:
        h, w = frame.shape[:2]
        center_x = self._estimate_center_x(frame)
        if center_x is None:
            return None
        raw_center_x = center_x
        center_x = self._stabilize_center(center_x, w)
        offset = (center_x - (w / 2.0)) / (w / 2.0)
        offset = float(np.clip(offset, -1.0, 1.0))
        cfg = self.config
        if self._smoothed_offset is None:
            self._smoothed_offset = offset
        else:
            alpha = float(np.clip(cfg.history_omega, 0.0, 1.0))
            self._smoothed_offset = alpha * offset + (1.0 - alpha) * self._smoothed_offset
        self._history_dir = float(np.sign(self._smoothed_offset)) if abs(self._smoothed_offset) > 0.04 else 0.0
        if self.last_debug is not None:
            self.last_debug.raw_center_x = raw_center_x
            self.last_debug.center_x = center_x
            self.last_debug.offset = offset
            self.last_debug.valid = True
            self.last_debug.reason = "ok"
            self.last_debug.confidence = self._current_confidence()
        return offset

    def _current_confidence(self) -> float:
        if self.last_debug is None:
            return 0.0
        lt = self.last_debug.line_type
        if lt == "unreliable":
            return 0.0
        if lt == "dual":
            dual_bands = [
                band
                for band in self.last_debug.bands
                if band.center_x is not None and band.line_type == "dual" and band.lane_width is not None
            ]
            valid_bands = len(dual_bands)
            coverage = min(1.0, valid_bands / max(1, self.config.scan_band_count))
            width_conf = 1.0
            if self.last_debug.lane_width is not None and self.last_debug.lane_width_history is not None:
                width_delta = abs(self.last_debug.lane_width - self.last_debug.lane_width_history)
                width_conf = max(0.0, 1.0 - width_delta / max(1.0, self.last_debug.image_shape[1] * 0.18))
            return float(np.clip(0.35 + 0.55 * coverage + 0.10 * width_conf, 0.0, 1.0))
        if lt in ("left_only", "right_only"):
            return float(self.config.single_line_confidence)
        return 0.3

    @property
    def confidence(self) -> float:
        return self._current_confidence()

    @property
    def line_type(self) -> str:
        if self.last_debug is None:
            return "unknown"
        return self.last_debug.line_type

    @property
    def left_x(self) -> float | None:
        if self.last_debug is None:
            return None
        return self.last_debug.left_x

    @property
    def right_x(self) -> float | None:
        if self.last_debug is None:
            return None
        return self.last_debug.right_x

    def reset(self) -> None:
        self.last_center_x = None
        self.last_debug = None
        self._smoothed_offset = None
        self._history_dir = 0.0
        self._lane_width_ema = None
        self._last_left_x = None
        self._last_right_x = None
        self._single_identity = None
        self._single_flip_candidate = None
        self._single_flip_count = 0
        self._unreliable_count = 0

    def draw_debug(self, frame: np.ndarray) -> np.ndarray:
        out = frame.copy()
        h, w = frame.shape[:2]
        debug = self.last_debug
        cv2.line(out, (w // 2, 0), (w // 2, h - 1), (0, 0, 255), 2)
        if debug is None:
            self._put_label(out, "lane_debug: no snapshot", (12, 28), (0, 0, 255))
            return out

        cv2.rectangle(out, (0, debug.roi_y0), (w - 1, max(debug.roi_y0, debug.roi_y1 - 1)), (255, 128, 0), 1)
        for band in debug.bands:
            y = debug.roi_y0 + band.y
            cv2.line(out, (0, y), (w - 1, y), (80, 80, 80), 1)
            for component in band.components:
                x = int(round(component.center))
                half = max(2, component.width // 2)
                cv2.line(out, (max(0, x - half), y), (min(w - 1, x + half), y), (255, 0, 255), 2)
                cv2.circle(out, (x, y), 3, (255, 0, 255), -1)
            if band.center_x is not None:
                cv2.circle(out, (int(round(band.center_x)), y), 4, (0, 255, 255), -1)

        if debug.raw_center_x is not None:
            x = int(round(debug.raw_center_x))
            cv2.line(out, (x, debug.roi_y0), (x, debug.roi_y1 - 1), (0, 255, 255), 2)
        if debug.center_x is not None:
            x = int(round(debug.center_x))
            cv2.line(out, (x, 0), (x, h - 1), (0, 255, 0), 2)

        offset_text = "None" if debug.offset is None else f"{debug.offset:.3f}"
        width_text = "None" if debug.lane_width is None else f"{debug.lane_width:.0f}"
        text = (
            f"lane_offset={offset_text} valid={int(debug.valid)} "
            f"type={debug.line_type} width={width_text} "
            f"votes={len([b for b in debug.bands if b.center_x is not None])} "
            f"rej={debug.rejected_votes} pixels={debug.line_pixels} {debug.reason}"
        )
        self._put_label(out, text, (12, 28), (0, 255, 0) if debug.valid else (0, 0, 255))
        return out

    def draw_masks_debug(self, frame: np.ndarray) -> np.ndarray:
        debug = self.last_debug
        if debug is None or debug.road_mask is None or debug.line_mask is None:
            out = np.zeros((120, frame.shape[1], 3), dtype=np.uint8)
            self._put_label(out, "lane_debug: no masks", (12, 32), (0, 0, 255))
            return out

        roi = frame[debug.roi_y0 : debug.roi_y1, :].copy()
        road = cv2.cvtColor(debug.road_mask, cv2.COLOR_GRAY2BGR)
        line = cv2.cvtColor(debug.line_mask, cv2.COLOR_GRAY2BGR)
        for band in debug.bands:
            cv2.line(line, (0, band.y), (line.shape[1] - 1, band.y), (80, 80, 80), 1)
            for component in band.components:
                x = int(round(component.center))
                half = max(2, component.width // 2)
                cv2.line(line, (max(0, x - half), band.y), (min(line.shape[1] - 1, x + half), band.y), (255, 0, 255), 2)
                cv2.circle(line, (x, band.y), 3, (255, 0, 255), -1)
            if band.center_x is not None:
                cv2.circle(line, (int(round(band.center_x)), band.y), 4, (0, 255, 255), -1)

        self._put_label(roi, "roi", (10, 24), (0, 255, 0))
        self._put_label(road, "road_mask", (10, 24), (0, 255, 0))
        self._put_label(line, "line_mask bands/votes", (10, 24), (0, 255, 0))
        return cv2.hconcat([roi, road, line])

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
        self.last_debug = LaneDebugSnapshot(image_shape=(h, w), roi_y0=y0, roi_y1=y1)
        if y1 <= y0:
            self.last_debug.reason = "invalid_roi"
            return None

        roi = frame[y0:y1, :]
        road_mask = self._road_mask(roi)
        line_mask = self._line_mask(roi, road_mask)
        line_pixels = int(np.count_nonzero(line_mask))
        if self.last_debug is not None:
            self.last_debug.road_mask = road_mask.copy()
            self.last_debug.line_mask = line_mask.copy()
            self.last_debug.line_pixels = line_pixels
        if line_pixels < self.min_pixels:
            if self.last_debug is not None:
                self.last_debug.reason = "too_few_line_pixels"
                self._mark_unreliable("too_few_line_pixels")
            return None

        lane_width = self._lane_width_ema or (w * cfg.lane_width_ratio)
        center_votes: list[LaneVote] = []
        band_centers = self._scan_band_centers(line_mask.shape[0], cfg.scan_band_count)
        global_pair = self._select_global_line_pair(line_mask, w, lane_width)

        for band_y in band_centers:
            half = max(1, cfg.scan_band_height // 2)
            band_top = max(0, band_y - half)
            band_bottom = min(line_mask.shape[0], band_y + half)
            if band_bottom <= band_top:
                continue
            band = line_mask[band_top:band_bottom, :]
            components = self._line_components(band, w)
            center = None
            if global_pair is not None:
                center = self._center_from_global_pair(global_pair, band_y, w)
            if center is None:
                center = self._center_from_components(components, w, lane_width)
            center_x = center[0] if center is not None else None
            weight = 0.0
            if center is None:
                if components and self.last_debug is not None:
                    self.last_debug.rejected_votes += 1
                if self.last_debug is not None:
                    self.last_debug.bands.append(
                        BandDebug(
                            y=band_y,
                            top=band_top,
                            bottom=band_bottom,
                            center_x=None,
                            weight=0.0,
                            components=tuple(components),
                        )
                    )
                continue
            y_weight = 1.0 + 1.5 * (band_y / max(1, line_mask.shape[0] - 1))
            confidence = center[1] if center[1] is not None else 0.5
            weight = y_weight * max(0.25, confidence)
            center_votes.append(
                LaneVote(
                    center_x=center_x,
                    weight=weight,
                    lane_width=center[2],
                    line_type=center[3],
                    left_x=center[4],
                    right_x=center[5],
                    y=band_y,
                )
            )
            if self.last_debug is not None:
                self.last_debug.bands.append(
                    BandDebug(
                        y=band_y,
                        top=band_top,
                        bottom=band_bottom,
                        center_x=center_x,
                        weight=weight,
                        components=tuple(components),
                        left_x=center[4],
                        right_x=center[5],
                        line_type=center[3],
                        lane_width=center[2],
                    )
                )

        if len(center_votes) < cfg.min_valid_bands:
            if self.last_debug is not None:
                self.last_debug.reason = "too_few_valid_bands"
                self._mark_unreliable("too_few_valid_bands")
            return None

        center_votes = self._stabilize_single_line_votes(center_votes, w, lane_width)
        filtered_votes = self._filter_center_votes(center_votes, w)
        if len(filtered_votes) < cfg.min_valid_bands:
            if self.last_debug is not None:
                self.last_debug.reason = "unstable_center_votes"
                self.last_debug.rejected_votes += len(center_votes) - len(filtered_votes)
                self._mark_unreliable("unstable_center_votes")
            return None

        geometry_reason = self._geometry_rejection_reason(filtered_votes, w, line_mask.shape[0])
        if geometry_reason is not None:
            if self.last_debug is not None:
                self.last_debug.reason = geometry_reason
                self._mark_unreliable(geometry_reason)
            return None

        center_x = self._near_reference_center(filtered_votes)
        if self.last_center_x is not None:
            max_jump = w * cfg.max_raw_center_jump_ratio
            if abs(center_x - self.last_center_x) > max_jump:
                if self.last_debug is not None:
                    self.last_debug.reason = "center_jump_rejected"
                    self.last_debug.raw_center_x = center_x
                    self._mark_unreliable("center_jump_rejected")
                return None

        self._update_lane_debug_from_votes(filtered_votes)
        return center_x

    @staticmethod
    def _put_label(image: np.ndarray, text: str, origin: tuple[int, int], color: tuple[int, int, int]) -> None:
        x, y = origin
        cv2.putText(image, text, (x + 1, y + 1), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(image, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2, cv2.LINE_AA)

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
        erode_size = max(3, int(cfg.road_edge_erode) | 1)
        road = cv2.erode(road, np.ones((erode_size, erode_size), np.uint8))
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
        line_region_size = max(3, int(cfg.line_region_dilate_size) | 1)
        line_region = cv2.dilate(road_mask, np.ones((line_region_size, line_region_size), np.uint8))
        white = cv2.bitwise_and(white, line_region)
        kernel = np.ones((3, 5), np.uint8)
        white = cv2.morphologyEx(white, cv2.MORPH_OPEN, kernel)
        white = cv2.morphologyEx(white, cv2.MORPH_CLOSE, kernel)
        return white

    def _scan_band_centers(self, roi_height: int, count: int) -> list[int]:
        count = max(1, count)
        cfg = self.config
        low = int(roi_height * float(np.clip(cfg.scan_far_ratio, 0.0, 1.0)))
        high = int(roi_height * float(np.clip(cfg.scan_near_ratio, 0.0, 1.0)))
        if high < low:
            low, high = high, low
        return [int(v) for v in np.linspace(high, low, count)]

    def _line_components(self, band: np.ndarray, image_width: int) -> list[LineComponent]:
        cfg = self.config
        projection = np.count_nonzero(band, axis=0)
        active = projection >= max(2, int(band.shape[0] * cfg.component_projection_min_ratio))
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

    def _line_candidates_from_mask(self, line_mask: np.ndarray, image_width: int) -> list[LaneLineCandidate]:
        cfg = self.config
        roi_h = line_mask.shape[0]
        labels_count, labels, stats, _ = cv2.connectedComponentsWithStats(line_mask, connectivity=8)
        if labels_count <= 1:
            return []

        min_area = max(cfg.min_component_pixels * 3, int(line_mask.size * 0.0008))
        min_height = max(cfg.scan_band_height * 2, int(roi_h * 0.22))
        min_bottom_y = int(roi_h * 0.50)
        candidates: list[LaneLineCandidate] = []
        near_y = int(roi_h * float(np.clip(cfg.scan_near_ratio, 0.0, 1.0)))
        far_y = int(roi_h * float(np.clip(cfg.scan_far_ratio, 0.0, 1.0)))
        edge_margin = image_width * cfg.edge_margin_ratio

        for label in range(1, labels_count):
            x, y, width, height, area = stats[label]
            if area < min_area or height < min_height:
                continue
            if y + height < min_bottom_y:
                continue
            if width > image_width * cfg.max_component_width_ratio * 1.8:
                continue
            if x + width < edge_margin or x > image_width - edge_margin:
                continue

            ys, xs = np.nonzero(labels == label)
            if len(xs) < min_area:
                continue
            try:
                slope, intercept = np.polyfit(ys.astype(np.float32), xs.astype(np.float32), 1)
            except Exception:
                continue
            if not np.isfinite(slope) or not np.isfinite(intercept):
                continue
            # 赛道线在 ROI 内应近似纵向，水平漂移不应超过图像宽度太多
            max_slope = max(0.5, image_width / max(1, roi_h) * 2.0)
            if abs(slope) > max_slope:
                continue

            candidate = LaneLineCandidate(
                slope=float(slope),
                intercept=float(intercept),
                area=int(area),
                width=int(width),
                height=int(height),
                y_min=int(y),
                y_max=int(y + height - 1),
                x_near=float(slope * near_y + intercept),
                x_far=float(slope * far_y + intercept),
            )
            if candidate.x_near < -image_width * 0.10 or candidate.x_near > image_width * 1.10:
                continue
            candidates.append(candidate)
        return candidates

    def _select_global_line_pair(
        self,
        line_mask: np.ndarray,
        image_width: int,
        lane_width: float,
    ) -> tuple[LaneLineCandidate, LaneLineCandidate] | None:
        candidates = self._line_candidates_from_mask(line_mask, image_width)
        if len(candidates) < 2:
            return None

        cfg = self.config
        roi_h = line_mask.shape[0]
        near_y = int(roi_h * float(np.clip(cfg.scan_near_ratio, 0.0, 1.0)))
        mid_y = int(roi_h * 0.65)
        min_width = image_width * cfg.lane_width_min_ratio
        max_width = image_width * cfg.lane_width_max_ratio
        expected_left, expected_right = self._expected_lane_edges(image_width, lane_width)
        best_pair: tuple[LaneLineCandidate, LaneLineCandidate] | None = None
        best_score = float("inf")

        for left_idx in range(len(candidates)):
            for right_idx in range(len(candidates)):
                if left_idx == right_idx:
                    continue
                left = candidates[left_idx]
                right = candidates[right_idx]
                left_near = left.x_at(near_y)
                right_near = right.x_at(near_y)
                if left_near >= right_near:
                    continue
                width_near = right_near - left_near
                width_mid = right.x_at(mid_y) - left.x_at(mid_y)
                if width_near < min_width or width_near > max_width:
                    continue
                if width_mid < min_width * 0.80 or width_mid > max_width * 1.20:
                    continue
                if not self._lane_width_is_consistent(width_near, image_width):
                    continue
                if not self._pair_matches_history(left_near, right_near, image_width):
                    continue

                expected_score = abs(left_near - expected_left) + abs(right_near - expected_right)
                width_score = abs(width_near - lane_width) + 0.5 * abs(width_mid - lane_width)
                parallel_score = min(image_width * 0.35, abs(left.slope - right.slope) * image_width)
                support = min(1.0, (left.area + right.area) / max(1.0, line_mask.size * 0.018))
                score = 0.80 * expected_score + 0.35 * width_score + 0.25 * parallel_score - 60.0 * support
                if self.last_center_x is not None:
                    score += 0.20 * abs(((left_near + right_near) / 2.0) - self.last_center_x)
                if score < best_score:
                    best_score = score
                    best_pair = (left, right)
        return best_pair

    def _center_from_global_pair(
        self,
        pair: tuple[LaneLineCandidate, LaneLineCandidate],
        y: int,
        image_width: int,
    ) -> tuple[float, float | None, float | None, str, float | None, float | None] | None:
        left, right = pair
        margin = max(4, self.config.scan_band_height * 2)
        if y < min(left.y_min, right.y_min) - margin or y > max(left.y_max, right.y_max) + margin:
            return None
        left_x = float(left.x_at(y))
        right_x = float(right.x_at(y))
        if not np.isfinite(left_x) or not np.isfinite(right_x):
            return None
        if left_x >= right_x:
            return None
        lane_width = right_x - left_x
        if lane_width < image_width * self.config.lane_width_min_ratio:
            return None
        if lane_width > image_width * self.config.lane_width_max_ratio:
            return None
        if left_x < -image_width * 0.08 or right_x > image_width * 1.08:
            return None
        center = (left_x + right_x) / 2.0
        return (
            float(np.clip(center, 0.0, image_width - 1.0)),
            0.95,
            float(lane_width),
            "dual",
            float(np.clip(left_x, 0.0, image_width - 1.0)),
            float(np.clip(right_x, 0.0, image_width - 1.0)),
        )

    def _center_from_components(
        self,
        components: list[LineComponent],
        image_width: int,
        lane_width: float,
    ) -> tuple[float, float | None, float | None, str, float | None, float | None] | None:
        cfg = self.config
        if not components:
            return None

        components = sorted(components, key=lambda item: item.center)
        image_center = image_width / 2.0
        min_width = image_width * cfg.lane_width_min_ratio
        max_width = image_width * cfg.lane_width_max_ratio
        expected_left, expected_right = self._expected_lane_edges(image_width, lane_width)
        best_pair: tuple[float, float, float, str, float, float] | None = None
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
                if not self._lane_width_is_consistent(width, image_width):
                    continue
                if not self._pair_matches_history(left, right, image_width):
                    continue
                center = (left + right) / 2.0
                support = min(1.0, (left_component.pixels + right_component.pixels) / 400.0)
                expected_score = abs(left - expected_left) + abs(right - expected_right)
                center_reference = self.last_center_x if self.last_center_x is not None else image_center
                center_score = abs(center - center_reference)
                side_penalty = 0.0
                if left > image_center:
                    side_penalty += image_width * 0.45
                if right < image_center:
                    side_penalty += image_width * 0.25
                score = (
                    0.65 * expected_score
                    + 0.25 * center_score
                    + 0.35 * abs(width - lane_width)
                    + side_penalty
                    - 45.0 * support
                )
                if self.last_center_x is not None:
                    score += 0.20 * abs(center - self.last_center_x)
                if score < best_score:
                    best_score = score
                    best_pair = (center, 1.0, width, "dual", left, right)

        if best_pair is not None:
            return best_pair

        best_component = max(components, key=lambda item: item.pixels)
        comp_x = best_component.center

        line_label = self._propose_single_identity(comp_x, image_width)
        line_is_left = line_label == "left_only"

        if line_is_left:
            center = comp_x + lane_width / 2.0
            lx = comp_x
            rx = comp_x + lane_width
        else:
            center = comp_x - lane_width / 2.0
            lx = comp_x - lane_width
            rx = comp_x

        center = float(np.clip(center, 0.0, image_width - 1.0))
        confidence = float(cfg.single_line_confidence)

        if self.last_debug is not None:
            self.last_debug.line_type = line_label
            self.last_debug.left_x = lx
            self.last_debug.right_x = rx

        return (center, confidence, None, line_label, lx, rx)

    def _expected_lane_edges(self, image_width: int, lane_width: float) -> tuple[float, float]:
        if self._last_left_x is not None and self._last_right_x is not None:
            return self._last_left_x, self._last_right_x
        center = self.last_center_x if self.last_center_x is not None else image_width / 2.0
        return center - lane_width / 2.0, center + lane_width / 2.0

    def _pair_matches_history(self, left_x: float, right_x: float, image_width: int) -> bool:
        """Reject a one-frame replacement of both boundaries by scene clutter."""
        if self._last_left_x is None or self._last_right_x is None:
            return True
        max_delta = max(1.0, image_width * self.config.max_pair_edge_history_delta_ratio)
        return abs(left_x - self._last_left_x) <= max_delta and abs(right_x - self._last_right_x) <= max_delta

    def _propose_single_identity(self, comp_x: float, image_width: int) -> str:
        cfg = self.config
        if self._last_left_x is not None and self._last_right_x is not None:
            left_distance = abs(comp_x - self._last_left_x)
            right_distance = abs(comp_x - self._last_right_x)
            match_limit = image_width * cfg.single_identity_match_max_ratio
            if min(left_distance, right_distance) <= match_limit:
                return "left_only" if left_distance <= right_distance else "right_only"

        if self._single_identity is not None:
            return self._single_identity
        if self._history_dir > 0.1:
            return "left_only"
        if self._history_dir < -0.1:
            return "right_only"
        return "left_only" if comp_x < image_width / 2.0 else "right_only"

    def _stabilize_single_line_votes(
        self,
        votes: list[LaneVote],
        image_width: int,
        lane_width: float,
    ) -> list[LaneVote]:
        if not votes or any(vote.line_type == "dual" for vote in votes):
            return votes

        totals = {"left_only": 0.0, "right_only": 0.0}
        for vote in votes:
            if vote.line_type in totals:
                totals[vote.line_type] += max(0.0, vote.weight)
        proposed = max(totals, key=totals.get)
        if totals[proposed] <= 0:
            return votes

        identity = self._confirm_single_identity(proposed)
        stabilized = []
        for vote in votes:
            if vote.line_type not in totals:
                stabilized.append(vote)
                continue
            component_x = vote.left_x if vote.line_type == "left_only" else vote.right_x
            if component_x is None:
                continue
            if identity == "left_only":
                new_left = component_x
                new_right = component_x + lane_width
                new_center = component_x + lane_width / 2.0
            else:
                new_left = component_x - lane_width
                new_right = component_x
                new_center = component_x - lane_width / 2.0
            stabilized.append(
                LaneVote(
                    center_x=float(np.clip(new_center, 0.0, image_width - 1.0)),
                    weight=vote.weight,
                    lane_width=vote.lane_width,
                    line_type=identity,
                    left_x=new_left,
                    right_x=new_right,
                    y=vote.y,
                )
            )
        return stabilized

    def _confirm_single_identity(self, proposed: str) -> str:
        if self._single_identity is None:
            self._single_identity = proposed
            self._single_flip_candidate = None
            self._single_flip_count = 0
            return proposed
        if proposed == self._single_identity:
            self._single_flip_candidate = None
            self._single_flip_count = 0
            return proposed

        if proposed != self._single_flip_candidate:
            self._single_flip_candidate = proposed
            self._single_flip_count = 1
        else:
            self._single_flip_count += 1
        if self._single_flip_count >= max(1, self.config.single_identity_flip_confirm_frames):
            self._single_identity = proposed
            self._single_flip_candidate = None
            self._single_flip_count = 0
        return self._single_identity

    def _lane_width_is_consistent(self, width: float, image_width: int) -> bool:
        if self._lane_width_ema is None:
            return True
        cfg = self.config
        max_delta = image_width * cfg.max_lane_width_history_delta_ratio
        return abs(width - self._lane_width_ema) <= max_delta

    def _filter_center_votes(
        self,
        votes: list[LaneVote],
        image_width: int,
    ) -> list[LaneVote]:
        if not votes:
            return []
        raw_values = [(vote.center_x, vote.weight) for vote in votes]
        median_center = self._weighted_median(raw_values)
        max_spread = image_width * self.config.center_vote_spread_ratio
        filtered = [vote for vote in votes if abs(vote.center_x - median_center) <= max_spread]
        if self.last_center_x is None:
            return filtered
        max_jump = image_width * self.config.max_raw_center_jump_ratio
        return [vote for vote in filtered if abs(vote.center_x - self.last_center_x) <= max_jump]

    def _update_lane_debug_from_votes(
        self,
        votes: list[LaneVote],
    ) -> None:
        if self.last_debug is None or not votes:
            return
        dual_votes = [vote for vote in votes if vote.lane_width is not None and vote.line_type == "dual"]
        selected = max(dual_votes or votes, key=lambda item: item.weight)
        self.last_debug.line_type = selected.line_type
        self.last_debug.left_x = selected.left_x
        self.last_debug.right_x = selected.right_x
        self.last_debug.lane_width_history = self._lane_width_ema
        self.last_debug.left_curve = self._fit_lane_curve([(vote.y, vote.left_x) for vote in votes])
        self.last_debug.right_curve = self._fit_lane_curve([(vote.y, vote.right_x) for vote in votes])
        self.last_debug.center_curve = self._fit_lane_curve([(vote.y, vote.center_x) for vote in votes])
        near_vote = max(votes, key=lambda item: item.y)
        self.last_debug.control_x = near_vote.center_x
        self.last_debug.control_y = self.last_debug.roi_y0 + near_vote.y
        self.last_debug.unreliable = False
        self._unreliable_count = 0

        if not dual_votes:
            return
        total = sum(max(0.0, vote.weight) for vote in dual_votes)
        if total <= 0:
            lane_width = float(np.median([vote.lane_width for vote in dual_votes if vote.lane_width is not None]))
        else:
            lane_width = (
                sum(float(vote.lane_width) * max(0.0, vote.weight) for vote in dual_votes if vote.lane_width is not None)
                / total
            )
        self.last_debug.lane_width = lane_width

        alpha = float(np.clip(self.config.lane_width_history_alpha, 0.0, 1.0))
        if self._lane_width_ema is None:
            self._lane_width_ema = lane_width
        else:
            self._lane_width_ema = alpha * lane_width + (1.0 - alpha) * self._lane_width_ema
        strongest_dual = max(dual_votes, key=lambda item: item.weight)
        self._last_left_x = strongest_dual.left_x
        self._last_right_x = strongest_dual.right_x
        self._single_identity = None
        self._single_flip_candidate = None
        self._single_flip_count = 0
        self.last_debug.lane_width_history = self._lane_width_ema

    def _near_reference_center(self, votes: list[LaneVote]) -> float:
        if not votes:
            raise ValueError("near reference requires votes")
        near = sorted(votes, key=lambda vote: vote.y, reverse=True)[: max(1, min(3, len(votes)))]
        total = sum(max(0.0, vote.weight) for vote in near)
        if total <= 0:
            return float(np.median([vote.center_x for vote in near]))
        return sum(vote.center_x * max(0.0, vote.weight) for vote in near) / total

    def _geometry_rejection_reason(self, votes: list[LaneVote], image_width: int, roi_height: int) -> str | None:
        if not votes:
            return "no_votes"
        for vote in votes:
            if vote.left_x is not None and vote.right_x is not None and vote.left_x >= vote.right_x:
                return "left_right_reversed"

        near = max(votes, key=lambda vote: vote.y)
        margin = image_width * 0.04
        if near.center_x < margin or near.center_x > image_width - margin:
            return "near_center_out_of_bounds"

        if near.line_type == "left_only" and near.left_x is not None and near.left_x > image_width * 0.70:
            return "left_line_unlikely_position"
        if near.line_type == "right_only" and near.right_x is not None and near.right_x < image_width * 0.30:
            return "right_line_unlikely_position"

        dual_widths = [vote.lane_width for vote in votes if vote.line_type == "dual" and vote.lane_width is not None]
        if dual_widths:
            width = float(np.median(dual_widths))
            if not self._lane_width_is_consistent(width, image_width):
                return "lane_width_history_jump"
        return None

    def _fit_lane_curve(self, samples: list[tuple[int, float | None]]) -> LaneCurve:
        if self.last_debug is None:
            return LaneCurve()
        valid = [(int(y), float(x)) for y, x in samples if x is not None and np.isfinite(float(x))]
        if len(valid) < 2:
            return LaneCurve()

        valid = sorted(valid, key=lambda item: item[0])
        h, w = self.last_debug.image_shape
        y0 = self.last_debug.roi_y0
        ys = np.array([item[0] for item in valid], dtype=np.float32)
        xs = np.array([item[1] for item in valid], dtype=np.float32)
        try:
            coeff = np.polyfit(ys, xs, 1)
            roi_h = max(1, self.last_debug.roi_y1 - self.last_debug.roi_y0)
            sample_ys = np.linspace(0, roi_h - 1, 24)
            sample_xs = np.polyval(coeff, sample_ys)
            points = tuple(
                (int(np.clip(round(x), 0, w - 1)), int(np.clip(round(y0 + y), 0, h - 1)))
                for x, y in zip(sample_xs, sample_ys)
            )
        except Exception:
            points = tuple(
                (int(np.clip(round(x), 0, w - 1)), int(np.clip(round(y0 + y), 0, h - 1)))
                for y, x in valid
            )
        return LaneCurve(points=points)

    def _mark_unreliable(self, reason: str) -> None:
        self._unreliable_count += 1
        if self.last_debug is None:
            return
        self.last_debug.unreliable = True
        self.last_debug.unreliable_count = self._unreliable_count
        self.last_debug.line_type = "unreliable"
        self.last_debug.valid = False
        self.last_debug.confidence = 0.0
        if not self.last_debug.reason:
            self.last_debug.reason = reason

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
