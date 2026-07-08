from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Optional

import cv2
import numpy as np


LEFT = "LEFT"
RIGHT = "RIGHT"
UNKNOWN = "UNKNOWN"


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
    single_center_jump_ratio: float = 0.16
    identity_match_ratio: float = 0.18
    bottom_anchor_min_y_ratio: float = 0.62
    bottom_left_max_ratio: float = 0.48
    bottom_right_min_ratio: float = 0.52
    identity_vote_margin: float = 1.20
    min_single_vote_weight: float = 1.0
    single_lane_confidence: float = 0.58
    coast_confidence: float = 0.25
    coast_frames: int = 3
    lost_history_reset_frames: int = 3


@dataclass(frozen=True)
class LineComponent:
    center: float
    pixels: int
    width: int


@dataclass(frozen=True)
class BandObservation:
    y: int
    top: int
    bottom: int
    weight: float
    components: tuple[LineComponent, ...]


@dataclass(frozen=True)
class BandDebug:
    y: int
    top: int
    bottom: int
    center_x: float | None
    weight: float
    components: tuple[LineComponent, ...]


@dataclass(frozen=True)
class LaneDetectionResult:
    valid: bool
    offset: float | None = None
    center_x: float | None = None
    confidence: float = 0.0
    mode: str = "LOST"
    lane_identity: str = UNKNOWN
    reason: str = ""
    line_count: int = 0
    left_x: float | None = None
    right_x: float | None = None
    bottom_anchor_x: float | None = None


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
    confidence: float = 0.0
    mode: str = "LOST"
    lane_identity: str = UNKNOWN
    line_count: int = 0
    left_x: float | None = None
    right_x: float | None = None
    line_pixels: int = 0
    valid: bool = False
    reason: str = ""


class LaneDetector:
    def __init__(self, min_pixels: int = 80, config: LaneDetectorConfig | None = None):
        self.min_pixels = min_pixels
        self.config = config or LaneDetectorConfig()
        self.last_center_x: float | None = None
        self.last_left_x: float | None = None
        self.last_right_x: float | None = None
        self.last_lane_width: float | None = None
        self.last_identity = UNKNOWN
        self.coast_count = 0
        self.last_result = LaneDetectionResult(valid=False, reason="init")
        self.last_debug: LaneDebugSnapshot | None = None

    def detect(self, frame: np.ndarray) -> Optional[float]:
        return self.detect_state(frame).offset

    def detect_state(self, frame: np.ndarray) -> LaneDetectionResult:
        _, w = frame.shape[:2]
        result = self._estimate_lane(frame, w)
        self._update_debug_from_result(result)
        self.last_result = result
        return result

    def reset(self) -> None:
        self._clear_lane_history()
        self.coast_count = 0
        self.last_result = LaneDetectionResult(valid=False, reason="reset")
        self.last_debug = None

    def _clear_lane_history(self) -> None:
        self.last_center_x = None
        self.last_left_x = None
        self.last_right_x = None
        self.last_lane_width = None
        self.last_identity = UNKNOWN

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

        if debug.left_x is not None:
            x = int(round(debug.left_x))
            cv2.line(out, (x, debug.roi_y0), (x, debug.roi_y1 - 1), (255, 255, 0), 2)
        if debug.right_x is not None:
            x = int(round(debug.right_x))
            cv2.line(out, (x, debug.roi_y0), (x, debug.roi_y1 - 1), (255, 255, 0), 2)
        if debug.raw_center_x is not None:
            x = int(round(debug.raw_center_x))
            cv2.line(out, (x, debug.roi_y0), (x, debug.roi_y1 - 1), (0, 255, 255), 2)
        if debug.center_x is not None:
            x = int(round(debug.center_x))
            cv2.line(out, (x, 0), (x, h - 1), (0, 255, 0), 2)

        offset_text = "None" if debug.offset is None else f"{debug.offset:.3f}"
        votes = len([band for band in debug.bands if band.center_x is not None])
        text = (
            f"lane_offset={offset_text} valid={int(debug.valid)} mode={debug.mode} "
            f"conf={debug.confidence:.2f} votes={votes} pixels={debug.line_pixels} {debug.reason}"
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

    def _estimate_lane(self, frame: np.ndarray, image_width: int) -> LaneDetectionResult:
        h, _ = frame.shape[:2]
        cfg = self.config
        y0 = int(h * cfg.roi_top_ratio)
        y1 = int(h * cfg.roi_bottom_ratio)
        self.last_debug = LaneDebugSnapshot(image_shape=(h, image_width), roi_y0=y0, roi_y1=y1)
        if y1 <= y0:
            self.last_debug.reason = "invalid_roi"
            return self._coast_or_lost(image_width, "invalid_roi")

        roi = frame[y0:y1, :]
        road_mask = self._road_mask(roi)
        line_mask = self._line_mask(roi, road_mask)
        line_pixels = int(np.count_nonzero(line_mask))
        self.last_debug.road_mask = road_mask.copy()
        self.last_debug.line_mask = line_mask.copy()
        self.last_debug.line_pixels = line_pixels
        if line_pixels < self.min_pixels:
            self.last_debug.reason = "not_enough_line_pixels"
            return self._coast_or_lost(image_width, "not_enough_line_pixels")

        bands = self._band_observations(line_mask, image_width)
        if not bands:
            self.last_debug.reason = "no_line_bands"
            return self._coast_or_lost(image_width, "no_line_bands")

        double_result = self._estimate_double_lane(bands, image_width)
        if double_result.valid:
            return self._accept_result(double_result, image_width)

        single_result = self._estimate_single_lane(bands, image_width, line_mask.shape[0])
        if single_result.valid:
            return self._accept_result(single_result, image_width)

        reason = single_result.reason or "unknown_single_identity"
        self.last_debug.reason = reason
        return self._coast_or_lost(image_width, reason)

    def _accept_result(self, result: LaneDetectionResult, image_width: int) -> LaneDetectionResult:
        if result.center_x is None:
            return self._coast_or_lost(image_width, result.reason or "missing_center")

        mode = result.mode.upper()
        if self.last_center_x is not None and mode != "DOUBLE":
            max_jump = image_width * self.config.single_center_jump_ratio
            if abs(result.center_x - self.last_center_x) > max_jump:
                return self._coast_or_lost(image_width, f"{mode.lower()}_center_jump")

        raw_center_x = result.center_x
        center_x = self._stabilize_center(raw_center_x, image_width)
        result = replace(
            result,
            center_x=center_x,
            offset=self._offset(center_x, image_width),
        )
        if self.last_debug is not None:
            self.last_debug.raw_center_x = raw_center_x
        self._remember_lane(result, image_width)
        self.coast_count = 0
        return result

    def _remember_lane(self, result: LaneDetectionResult, image_width: int) -> None:
        lane_width = self._lane_width_guess(image_width)
        if result.mode == "DOUBLE" and result.left_x is not None and result.right_x is not None:
            self.last_left_x = result.left_x
            self.last_right_x = result.right_x
            self.last_lane_width = max(1.0, result.right_x - result.left_x)
            self.last_identity = UNKNOWN
            return

        if result.mode == "SINGLE_LEFT" and result.left_x is not None:
            self.last_left_x = result.left_x
            self.last_right_x = result.left_x + lane_width
            self.last_identity = LEFT
            return

        if result.mode == "SINGLE_RIGHT" and result.right_x is not None:
            self.last_right_x = result.right_x
            self.last_left_x = result.right_x - lane_width
            self.last_identity = RIGHT

    def _update_debug_from_result(self, result: LaneDetectionResult) -> None:
        debug = self.last_debug
        if debug is None:
            return
        if debug.raw_center_x is None and result.center_x is not None:
            debug.raw_center_x = result.center_x
        debug.center_x = result.center_x
        debug.offset = result.offset
        debug.confidence = result.confidence
        debug.mode = result.mode
        debug.lane_identity = result.lane_identity
        debug.line_count = result.line_count
        debug.left_x = result.left_x
        debug.right_x = result.right_x
        debug.valid = result.valid
        debug.reason = result.reason or debug.reason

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

    def _estimate_double_lane(
        self,
        bands: list[BandObservation],
        image_width: int,
    ) -> LaneDetectionResult:
        center_votes: list[tuple[float, float]] = []
        left_votes: list[tuple[float, float]] = []
        right_votes: list[tuple[float, float]] = []
        lane_width = self._lane_width_guess(image_width)

        for band in bands:
            pair = self._best_pair(band.components, image_width, lane_width)
            if pair is None:
                continue
            left, right, support = pair
            weight = band.weight * (0.75 + support)
            center_votes.append(((left + right) / 2.0, weight))
            left_votes.append((left, weight))
            right_votes.append((right, weight))

        if len(center_votes) < self.config.min_valid_bands:
            return LaneDetectionResult(valid=False, reason="no_reliable_double_lane")

        left_x = self._weighted_median(left_votes)
        right_x = self._weighted_median(right_votes)
        center_x = self._weighted_median(center_votes)
        confidence = min(1.0, 0.72 + 0.07 * len(center_votes))
        return self._make_result(
            center_x,
            image_width,
            mode="DOUBLE",
            confidence=confidence,
            reason="double_lane",
            line_count=2,
            left_x=left_x,
            right_x=right_x,
        )

    def _estimate_single_lane(
        self,
        bands: list[BandObservation],
        image_width: int,
        roi_height: int,
    ) -> LaneDetectionResult:
        votes: dict[str, list[tuple[float, float]]] = {LEFT: [], RIGHT: []}
        bottom_anchor_x: float | None = None
        reasons: dict[str, int] = {}

        for band in bands:
            component = max(band.components, key=lambda item: item.pixels)
            identity, reason = self._component_identity(component.center, image_width, band.y, roi_height)
            if identity not in {LEFT, RIGHT}:
                continue
            support = min(1.0, component.pixels / 220.0)
            weight = band.weight * max(0.3, support)
            if reason.startswith("bottom"):
                weight *= 1.35
                if bottom_anchor_x is None:
                    bottom_anchor_x = component.center
            votes[identity].append((component.center, weight))
            reasons[reason] = reasons.get(reason, 0) + 1

        identity = self._dominant_identity(votes)
        if identity == UNKNOWN:
            return LaneDetectionResult(valid=False, reason="single_identity_unconfirmed")

        line_x = self._weighted_median(votes[identity])
        lane_width = self._lane_width_guess(image_width)
        if identity == LEFT:
            center_x = line_x + lane_width / 2.0
            left_x = line_x
            right_x = line_x + lane_width
            mode = "SINGLE_LEFT"
        else:
            center_x = line_x - lane_width / 2.0
            left_x = line_x - lane_width
            right_x = line_x
            mode = "SINGLE_RIGHT"

        center_x = float(np.clip(center_x, 0.0, image_width - 1.0))
        confidence = min(
            self.config.single_lane_confidence,
            0.34 + 0.08 * len(votes[identity]) + 0.05 * len(reasons),
        )
        return self._make_result(
            center_x,
            image_width,
            mode=mode,
            confidence=confidence,
            reason="single_identity_" + identity.lower(),
            line_count=1,
            lane_identity=identity,
            left_x=left_x,
            right_x=right_x,
            bottom_anchor_x=bottom_anchor_x,
        )

    def _best_pair(
        self,
        components: tuple[LineComponent, ...],
        image_width: int,
        lane_width: float,
    ) -> tuple[float, float, float] | None:
        cfg = self.config
        if len(components) < 2:
            return None

        components = tuple(sorted(components, key=lambda item: item.center))
        image_center = image_width / 2.0
        min_width = image_width * cfg.lane_width_min_ratio
        max_width = image_width * cfg.lane_width_max_ratio
        best_pair: tuple[float, float, float] | None = None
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
                    best_pair = (left, right, support)
        return best_pair

    def _component_identity(
        self,
        x: float,
        image_width: int,
        band_y: int,
        roi_height: int,
    ) -> tuple[str, str]:
        cfg = self.config
        tolerance = image_width * cfg.identity_match_ratio
        left_dist = None if self.last_left_x is None else abs(x - self.last_left_x)
        right_dist = None if self.last_right_x is None else abs(x - self.last_right_x)

        if left_dist is not None and left_dist <= tolerance:
            if right_dist is None or left_dist * cfg.identity_vote_margin < right_dist:
                return LEFT, "history_left"
        if right_dist is not None and right_dist <= tolerance:
            if left_dist is None or right_dist * cfg.identity_vote_margin < left_dist:
                return RIGHT, "history_right"

        bottom_ratio = band_y / max(1, roi_height - 1)
        if bottom_ratio >= cfg.bottom_anchor_min_y_ratio:
            if x <= image_width * cfg.bottom_left_max_ratio:
                return LEFT, "bottom_left"
            if x >= image_width * cfg.bottom_right_min_ratio:
                return RIGHT, "bottom_right"

        return UNKNOWN, "identity_unknown"

    def _dominant_identity(self, votes: dict[str, list[tuple[float, float]]]) -> str:
        left_weight = sum(weight for _, weight in votes[LEFT])
        right_weight = sum(weight for _, weight in votes[RIGHT])
        min_weight = self.config.min_single_vote_weight

        if left_weight < min_weight and right_weight < min_weight:
            return UNKNOWN
        if left_weight >= min_weight and right_weight < min_weight:
            return LEFT
        if right_weight >= min_weight and left_weight < min_weight:
            return RIGHT
        if left_weight >= right_weight * self.config.identity_vote_margin:
            return LEFT
        if right_weight >= left_weight * self.config.identity_vote_margin:
            return RIGHT
        return UNKNOWN

    def _coast_or_lost(self, image_width: int, reason: str) -> LaneDetectionResult:
        if self.last_center_x is not None and self.coast_count < self.config.coast_frames:
            self.coast_count += 1
            return self._make_result(
                self.last_center_x,
                image_width,
                mode="COAST",
                confidence=self.config.coast_confidence,
                reason=reason,
                line_count=0,
                lane_identity=self.last_identity,
                left_x=self.last_left_x,
                right_x=self.last_right_x,
            )

        self.coast_count += 1
        result = LaneDetectionResult(
            valid=False,
            mode="LOST",
            lane_identity=self.last_identity,
            reason=reason,
            left_x=self.last_left_x,
            right_x=self.last_right_x,
        )
        reset_after = self.config.coast_frames + max(0, self.config.lost_history_reset_frames)
        if self.coast_count >= reset_after:
            self._clear_lane_history()
        return result

    def _make_result(
        self,
        center_x: float,
        image_width: int,
        *,
        mode: str,
        confidence: float,
        reason: str,
        line_count: int,
        lane_identity: str = UNKNOWN,
        left_x: float | None = None,
        right_x: float | None = None,
        bottom_anchor_x: float | None = None,
    ) -> LaneDetectionResult:
        center_x = float(np.clip(center_x, 0.0, image_width - 1.0))
        return LaneDetectionResult(
            valid=True,
            offset=self._offset(center_x, image_width),
            center_x=center_x,
            confidence=float(np.clip(confidence, 0.0, 1.0)),
            mode=mode,
            lane_identity=lane_identity,
            reason=reason,
            line_count=line_count,
            left_x=left_x,
            right_x=right_x,
            bottom_anchor_x=bottom_anchor_x,
        )

    def _lane_width_guess(self, image_width: int) -> float:
        if self.last_lane_width is not None:
            min_width = image_width * self.config.lane_width_min_ratio
            max_width = image_width * self.config.lane_width_max_ratio
            return float(np.clip(self.last_lane_width, min_width, max_width))
        return image_width * self.config.lane_width_ratio

    @staticmethod
    def _offset(center_x: float, image_width: int) -> float:
        offset = (center_x - (image_width / 2.0)) / (image_width / 2.0)
        return float(np.clip(offset, -1.0, 1.0))

    def _band_observations(self, line_mask: np.ndarray, image_width: int) -> list[BandObservation]:
        observations: list[BandObservation] = []
        band_centers = self._scan_band_centers(line_mask.shape[0], self.config.scan_band_count)
        lane_width = self._lane_width_guess(image_width)
        for band_y in band_centers:
            half = max(1, self.config.scan_band_height // 2)
            band_top = max(0, band_y - half)
            band_bottom = min(line_mask.shape[0], band_y + half)
            if band_bottom <= band_top:
                continue
            band = line_mask[band_top:band_bottom, :]
            components = tuple(self._line_components(band, image_width))
            debug_center = self._debug_center_from_components(components, image_width, lane_width)
            center_x = debug_center[0] if debug_center is not None else None
            weight = debug_center[1] if debug_center is not None else 0.0
            if self.last_debug is not None:
                self.last_debug.bands.append(
                    BandDebug(
                        y=band_y,
                        top=band_top,
                        bottom=band_bottom,
                        center_x=center_x,
                        weight=weight,
                        components=components,
                    )
                )
            if not components:
                continue
            y_weight = 1.0 + 1.5 * (band_y / max(1, line_mask.shape[0] - 1))
            observations.append(
                BandObservation(
                    y=band_y,
                    top=band_top,
                    bottom=band_bottom,
                    weight=y_weight,
                    components=components,
                )
            )
        return observations

    def _debug_center_from_components(
        self,
        components: tuple[LineComponent, ...],
        image_width: int,
        lane_width: float,
    ) -> tuple[float, float] | None:
        if not components:
            return None
        pair = self._best_pair(components, image_width, lane_width)
        if pair is not None:
            left, right, support = pair
            return (left + right) / 2.0, max(0.25, support)

        best_component = max(components, key=lambda item: item.pixels)
        image_center = image_width / 2.0
        if best_component.center < image_center:
            center = best_component.center + lane_width / 2.0
        else:
            center = best_component.center - lane_width / 2.0
        confidence = min(0.8, best_component.pixels / 220.0)
        return float(np.clip(center, 0.0, image_width - 1.0)), confidence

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
            _, y, _, height, area = stats[label]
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
