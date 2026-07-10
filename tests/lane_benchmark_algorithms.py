"""Traditional dual-boundary lane algorithms used only by the offline benchmark.

The production runtime deliberately does not import this module.  It keeps the
algorithms easy to compare on recorded video before one is chosen for vehicle
integration.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

import cv2
import numpy as np


PointArray = np.ndarray


@dataclass
class LaneEstimate:
    algorithm: str
    mask: np.ndarray
    left: PointArray | None = None
    right: PointArray | None = None
    center: PointArray | None = None
    control_point: tuple[float, float] | None = None
    offset: float | None = None
    heading: float | None = None
    curvature: float | None = None
    confidence: float = 0.0
    mode: str = "LOST"
    action: str = "LOST_STOP"
    reason: str = "no_lane"
    processing_ms: float = 0.0
    lane_width: float | None = None

    @property
    def valid(self) -> bool:
        return self.mode in {"DUAL", "PREDICT"}


class LaneAlgorithm(Protocol):
    name: str

    def process(self, frame: np.ndarray) -> LaneEstimate:
        ...


@dataclass(frozen=True)
class BenchmarkConfig:
    analysis_width: int = 640
    roi_top_ratio: float = 0.40
    roi_bottom_ratio: float = 0.98
    min_lane_width_ratio: float = 0.22
    max_lane_width_ratio: float = 0.92
    default_lane_width_ratio: float = 0.52
    max_prediction_frames: int = 5


def white_line_mask(frame: np.ndarray, cfg: BenchmarkConfig) -> tuple[np.ndarray, float, float]:
    """Return a scale-reduced white paint mask and its x/y scale to the input."""
    h, w = frame.shape[:2]
    aw = min(cfg.analysis_width, w)
    ah = max(1, int(round(h * aw / w)))
    image = cv2.resize(frame, (aw, ah), interpolation=cv2.INTER_AREA) if (aw, ah) != (w, h) else frame
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    y0, y1 = _roi_rows(ah, cfg)
    roi_gray = gray[y0:y1]
    # A percentile threshold adapts to exposure while the HSV gate rejects
    # saturated highlights and coloured objects.
    bright_threshold = int(np.clip(np.percentile(roi_gray, 90.0) - 10.0, 135, 225))
    white = cv2.inRange(hsv, (0, 0, bright_threshold), (180, 115, 255))
    gray_white = cv2.inRange(gray, bright_threshold, 255)
    mask = cv2.bitwise_and(white, gray_white)
    mask[:y0, :] = 0
    mask[y1:, :] = 0
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 3), np.uint8))
    return mask, w / aw, h / ah


class BaseTraditionalTracker:
    name = "base"

    def __init__(self, config: BenchmarkConfig | None = None):
        self.cfg = config or BenchmarkConfig()
        self._width: float | None = None
        self._last_center: np.ndarray | None = None
        self._missing_frames = 0

    def process(self, frame: np.ndarray) -> LaneEstimate:
        mask, sx, sy = white_line_mask(frame, self.cfg)
        left, right, reason = self._paths(mask)
        estimate = self._make_estimate(mask, left, right, sx, sy, frame.shape[1], frame.shape[0], reason)
        return estimate

    def _paths(self, mask: np.ndarray) -> tuple[PointArray | None, PointArray | None, str]:
        raise NotImplementedError

    def _make_estimate(
        self,
        mask: np.ndarray,
        left: PointArray | None,
        right: PointArray | None,
        sx: float,
        sy: float,
        width: int,
        height: int,
        reason: str,
    ) -> LaneEstimate:
        left_curve = _robust_curve(left)
        right_curve = _robust_curve(right)
        min_width = width * self.cfg.min_lane_width_ratio
        max_width = width * self.cfg.max_lane_width_ratio

        if left_curve is not None:
            left_curve = _scale_points(left_curve, sx, sy)
        if right_curve is not None:
            right_curve = _scale_points(right_curve, sx, sy)

        mode = "LOST"
        confidence = 0.0
        lane_width: float | None = None
        if left_curve is not None and right_curve is not None:
            control_y = height * 0.86
            lane_width = float(_x_at(right_curve, control_y) - _x_at(left_curve, control_y))
            if min_width <= lane_width <= max_width:
                mode = "DUAL"
                coverage = min(len(left_curve), len(right_curve)) / max(1, int(height * 0.20))
                confidence = float(np.clip(0.55 + coverage * 0.45, 0.0, 1.0))
                self._width = lane_width if self._width is None else 0.25 * lane_width + 0.75 * self._width
            else:
                reason = "implausible_width"
                left_curve = right_curve = None

        inferred_width = self._width
        if inferred_width is None and (left_curve is not None or right_curve is not None):
            inferred_width = width * self.cfg.default_lane_width_ratio
        if mode == "LOST" and inferred_width is not None:
            if left_curve is not None:
                right_curve = left_curve.copy()
                right_curve[:, 0] += inferred_width
            elif right_curve is not None:
                left_curve = right_curve.copy()
                left_curve[:, 0] -= inferred_width
            if left_curve is not None and right_curve is not None and self._missing_frames < self.cfg.max_prediction_frames:
                mode = "PREDICT"
                lane_width = inferred_width
                confidence = 0.42 if self._width is not None else 0.30
                reason = "single_boundary_prediction" if self._width is not None else "single_boundary_default_width"

        if mode == "LOST":
            self._missing_frames += 1
            return LaneEstimate(algorithm=self.name, mask=mask, reason=reason)

        self._missing_frames = 0
        center = _mid_curve(left_curve, right_curve, height)
        control_y = float(height * 0.86)
        control_x = _x_at(center, control_y)
        look_y = float(height * 0.58)
        heading = float((_x_at(center, look_y) - control_x) / max(1.0, width))
        offset = float((control_x - width / 2.0) / max(1.0, width / 2.0))
        curvature = _curvature(center, control_y)
        action = _action_from_geometry(offset, heading, curvature, mode)
        self._last_center = center
        return LaneEstimate(
            algorithm=self.name,
            mask=mask,
            left=left_curve,
            right=right_curve,
            center=center,
            control_point=(control_x, control_y),
            offset=offset,
            heading=heading,
            curvature=curvature,
            confidence=confidence,
            mode=mode,
            action=action,
            reason=reason,
            lane_width=lane_width,
        )


class DynamicScanTracker(BaseTraditionalTracker):
    """Bottom seeds plus row-by-row local run tracking."""

    name = "dynamic_scan"

    def _paths(self, mask: np.ndarray) -> tuple[PointArray | None, PointArray | None, str]:
        seeds = _bottom_seeds(mask, self.cfg)
        if seeds is None:
            candidates = _bottom_candidates(mask, self.cfg)
            if not candidates:
                return None, None, "no_bottom_seeds"
            h, w = mask.shape[:2]
            seed_x = min(candidates, key=lambda item: abs(item[0] - w / 2.0))[0]
            seed = (seed_x, float(_roi_rows(h, self.cfg)[1] - 2))
            if seed_x < w / 2.0:
                return _scan_rows(mask, seed, direction="left", cfg=self.cfg), None, "single_left_seed"
            return None, _scan_rows(mask, seed, direction="right", cfg=self.cfg), "single_right_seed"
        left_seed, right_seed = seeds
        left = _scan_rows(mask, left_seed, direction="left", cfg=self.cfg)
        right = _scan_rows(mask, right_seed, direction="right", cfg=self.cfg)
        return left, right, "ok"


class EightNeighborTracker(BaseTraditionalTracker):
    """Use 8-connected components selected from independent bottom seeds."""

    name = "eight_neighbor"

    def _paths(self, mask: np.ndarray) -> tuple[PointArray | None, PointArray | None, str]:
        seeds = _bottom_seeds(mask, self.cfg)
        count, labels, _, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        if count <= 1:
            return None, None, "no_components"
        if seeds is None:
            single = _single_bottom_seed(mask, self.cfg)
            if single is None:
                return None, None, "no_bottom_seeds"
            seed, role = single
            path = _path_from_component(labels, mask, seed, self.cfg)
            return (path, None, "single_left_seed") if role == "left" else (None, path, "single_right_seed")
        selected: list[PointArray | None] = []
        for seed in seeds:
            selected.append(_path_from_component(labels, mask, seed, self.cfg))
        if selected[0] is not None and selected[1] is not None and _same_path(selected[0], selected[1]):
            return None, None, "seeds_share_component"
        return selected[0], selected[1], "ok"


class ComponentRansacTracker(BaseTraditionalTracker):
    """Fit the two longest vertically useful connected components with RANSAC."""

    name = "component_ransac"

    def _paths(self, mask: np.ndarray) -> tuple[PointArray | None, PointArray | None, str]:
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        if count <= 1:
            return None, None, "no_components"
        seeds = _bottom_seeds(mask, self.cfg)
        if seeds is not None:
            return (
                _component_samples_near_seed(labels, stats, seeds[0], self.cfg),
                _component_samples_near_seed(labels, stats, seeds[1], self.cfg),
                "seeded_component_ransac",
            )
        single = _single_bottom_seed(mask, self.cfg)
        if single is None:
            return None, None, "no_bottom_seeds"
        seed, role = single
        path = _component_samples_near_seed(labels, stats, seed, self.cfg)
        return (path, None, "single_left_component") if role == "left" else (None, path, "single_right_component")


class DynamicPathTracker(BaseTraditionalTracker):
    """Dynamic-programming minimum-cost paths through the white-line response."""

    name = "dynamic_path"

    def _paths(self, mask: np.ndarray) -> tuple[PointArray | None, PointArray | None, str]:
        seeds = _bottom_seeds(mask, self.cfg)
        h, w = mask.shape[:2]
        y0, y1 = _roi_rows(h, self.cfg)
        score = cv2.GaussianBlur(mask[y0:y1], (5, 5), 0).astype(np.float32) / 255.0
        left_allowed = np.zeros_like(score, dtype=bool)
        right_allowed = np.zeros_like(score, dtype=bool)
        left_allowed[:, : int(w * 0.58)] = True
        right_allowed[:, int(w * 0.42) :] = True
        if seeds is None:
            single = _single_bottom_seed(mask, self.cfg)
            if single is None:
                return None, None, "no_bottom_seeds"
            seed, role = single
            path = _minimum_cost_path(score, left_allowed if role == "left" else right_allowed, int(round(seed[0])), y0)
            return (path, None, "single_left_seed") if role == "left" else (None, path, "single_right_seed")
        left = _minimum_cost_path(score, left_allowed, int(round(seeds[0][0])), y0)
        right = _minimum_cost_path(score, right_allowed, int(round(seeds[1][0])), y0)
        return left, right, "ok"


class LegacyBandTracker:
    """Adapter around the current production detector for benchmark comparison."""

    name = "legacy_band"

    def __init__(self) -> None:
        from src.vision.lane_detector import LaneDetector

        self.detector = LaneDetector()

    def process(self, frame: np.ndarray) -> LaneEstimate:
        mask, _, _ = white_line_mask(frame, BenchmarkConfig(analysis_width=frame.shape[1]))
        offset = self.detector.detect(frame)
        debug = self.detector.last_debug
        if debug is None or offset is None:
            return LaneEstimate(algorithm=self.name, mask=mask, reason=getattr(debug, "reason", "no_lane"))
        left = _curve_to_array(getattr(debug, "left_curve", None))
        right = _curve_to_array(getattr(debug, "right_curve", None))
        center = _curve_to_array(getattr(debug, "center_curve", None))
        control = None
        if debug.control_x is not None and debug.control_y is not None:
            control = (float(debug.control_x), float(debug.control_y))
        heading = _heading_from_center(center, frame.shape[1], frame.shape[0])
        curvature = _curvature(center, frame.shape[0] * 0.86) if center is not None else None
        return LaneEstimate(
            algorithm=self.name,
            mask=mask,
            left=left,
            right=right,
            center=center,
            control_point=control,
            offset=float(offset),
            heading=heading,
            curvature=curvature,
            confidence=float(getattr(debug, "confidence", 0.0)),
            mode="DUAL" if getattr(debug, "line_type", "") == "dual" else "PREDICT",
            action=_action_from_geometry(float(offset), heading or 0.0, curvature or 0.0, "DUAL"),
            reason=str(getattr(debug, "reason", "ok")),
            lane_width=getattr(debug, "lane_width", None),
        )


def make_algorithms() -> list[LaneAlgorithm]:
    return [
        LegacyBandTracker(),
        DynamicScanTracker(),
        EightNeighborTracker(),
        ComponentRansacTracker(),
        DynamicPathTracker(),
    ]


def _roi_rows(height: int, cfg: BenchmarkConfig) -> tuple[int, int]:
    return int(height * cfg.roi_top_ratio), min(height, int(height * cfg.roi_bottom_ratio))


def _bottom_seeds(mask: np.ndarray, cfg: BenchmarkConfig) -> tuple[tuple[float, float], tuple[float, float]] | None:
    h, w = mask.shape[:2]
    _, y1 = _roi_rows(h, cfg)
    centers = _bottom_candidates(mask, cfg)
    if len(centers) < 2:
        return None
    best: tuple[float, float] | None = None
    best_score = float("inf")
    for left_x, _ in centers:
        for right_x, _ in centers:
            lane_width = right_x - left_x
            if lane_width < w * cfg.min_lane_width_ratio or lane_width > w * cfg.max_lane_width_ratio:
                continue
            score = abs(lane_width - w * cfg.default_lane_width_ratio) + abs((left_x + right_x) / 2.0 - w / 2.0) * 0.35
            if score < best_score:
                best = (left_x, right_x)
                best_score = score
    if best is None:
        return None
    seed_y = float(y1 - 2)
    return (best[0], seed_y), (best[1], seed_y)


def _bottom_candidates(mask: np.ndarray, cfg: BenchmarkConfig) -> list[tuple[float, int]]:
    h, _ = mask.shape[:2]
    y0, y1 = _roi_rows(h, cfg)
    search_start = max(y0, y1 - max(12, int((y1 - y0) * 0.12)))
    projection = np.count_nonzero(mask[search_start:y1], axis=0)
    active = projection >= max(2, int((y1 - search_start) * 0.10))
    return [((start + end) / 2.0, end - start + 1) for start, end in _runs(active) if end - start + 1 >= 2]


def _single_bottom_seed(mask: np.ndarray, cfg: BenchmarkConfig) -> tuple[tuple[float, float], str] | None:
    candidates = _bottom_candidates(mask, cfg)
    if not candidates:
        return None
    h, w = mask.shape[:2]
    seed_x = min(candidates, key=lambda item: abs(item[0] - w / 2.0))[0]
    role = "left" if seed_x < w / 2.0 else "right"
    return (seed_x, float(_roi_rows(h, cfg)[1] - 2)), role


def _runs(values: np.ndarray) -> list[tuple[int, int]]:
    runs: list[tuple[int, int]] = []
    start: int | None = None
    for index, value in enumerate(values):
        if bool(value) and start is None:
            start = index
        elif not bool(value) and start is not None:
            runs.append((start, index - 1))
            start = None
    if start is not None:
        runs.append((start, len(values) - 1))
    return runs


def _scan_rows(mask: np.ndarray, seed: tuple[float, float], direction: str, cfg: BenchmarkConfig) -> PointArray | None:
    h, w = mask.shape[:2]
    y0, y1 = _roi_rows(h, cfg)
    expected = seed[0]
    points: list[tuple[float, float]] = []
    misses = 0
    for y in range(y1 - 2, y0, -2):
        window = int(np.clip(30 + misses * 10, 28, w * 0.24))
        lo, hi = max(0, int(expected - window)), min(w, int(expected + window + 1))
        row = np.any(mask[max(y - 1, 0) : min(y + 2, h), lo:hi] > 0, axis=0)
        candidates = _runs(row)
        if not candidates:
            misses += 1
            if misses > 7:
                break
            continue
        centers = [lo + (start + end) / 2.0 for start, end in candidates]
        # Prefer continuity, with a small role penalty to stop the left and
        # right trackers swapping identities around the image centre.
        role_target = w * (0.26 if direction == "left" else 0.74)
        best = min(centers, key=lambda x: abs(x - expected) + 0.08 * abs(x - role_target))
        expected = 0.72 * expected + 0.28 * best
        points.append((expected, float(y)))
        misses = 0
    if len(points) < 10:
        return None
    return np.asarray(points, dtype=np.float32)


def _nearest_component_label(labels: np.ndarray, mask: np.ndarray, seed: tuple[float, float]) -> int:
    x, y = int(round(seed[0])), int(round(seed[1]))
    h, w = labels.shape[:2]
    for radius in range(0, 26):
        lo, hi = max(0, x - radius), min(w, x + radius + 1)
        yy = max(0, min(h - 1, y - radius // 3))
        found = labels[yy, lo:hi]
        found = found[found > 0]
        if found.size:
            values, counts = np.unique(found, return_counts=True)
            return int(values[np.argmax(counts)])
    return 0


def _path_from_component(labels: np.ndarray, mask: np.ndarray, seed: tuple[float, float], cfg: BenchmarkConfig) -> PointArray | None:
    label = _nearest_component_label(labels, mask, seed)
    if label <= 0:
        return None
    ys, xs = np.nonzero(labels == label)
    return _component_path(xs, ys, mask.shape[0], cfg)


def _component_samples_near_seed(
    labels: np.ndarray,
    stats: np.ndarray,
    seed: tuple[float, float],
    cfg: BenchmarkConfig,
) -> PointArray | None:
    """Collect several fragmented 8-connected components before RANSAC fits them.

    Unlike ``EightNeighborTracker`` this method is allowed to bridge a short
    binary-mask gap by passing several seed-compatible components to the common
    robust curve fitter.
    """
    h, w = labels.shape[:2]
    y0, y1 = _roi_rows(h, cfg)
    max_distance = max(48.0, w * 0.34)
    samples: list[PointArray] = []
    for label in range(1, len(stats)):
        _, y, _, component_h, area = stats[label]
        if area < 20 or component_h < 8 or y > y1:
            continue
        ys, xs = np.nonzero(labels == label)
        if xs.size == 0:
            continue
        bottom_y = int(np.max(ys))
        if bottom_y < y0:
            continue
        bottom_x = float(np.median(xs[ys >= bottom_y - 3]))
        # Components close to the seed at their lower end are plausible.  The
        # wider allowance for distant components lets a curved boundary bend.
        distance = abs(bottom_x - seed[0])
        allowance = max_distance + max(0, seed[1] - bottom_y) * 0.42
        if distance > allowance:
            continue
        path = _component_path(xs, ys, h, cfg)
        if path is not None:
            samples.append(path)
    if not samples:
        return None
    return np.vstack(samples)


def _component_path(xs: np.ndarray, ys: np.ndarray, height: int, cfg: BenchmarkConfig) -> PointArray | None:
    y0, y1 = _roi_rows(height, cfg)
    points: list[tuple[float, float]] = []
    for y in range(y1 - 1, y0, -2):
        values = xs[(ys >= y - 1) & (ys <= y + 1)]
        if values.size:
            points.append((float(np.median(values)), float(y)))
    if len(points) < 10:
        return None
    return np.asarray(points, dtype=np.float32)


def _same_path(first: PointArray, second: PointArray) -> bool:
    return abs(float(np.median(first[:, 0])) - float(np.median(second[:, 0]))) < 3.0


def _minimum_cost_path(score: np.ndarray, allowed: np.ndarray, seed_x: int, y_offset: int) -> PointArray | None:
    height, width = score.shape[:2]
    if height < 10:
        return None
    pixel_cost = 1.0 - score
    pixel_cost[~allowed] = 50.0
    xs = np.arange(width, dtype=np.float32)
    dp = pixel_cost[-1] + np.abs(xs - np.clip(seed_x, 0, width - 1)) * 0.10
    parents = np.zeros((height, width), dtype=np.int8)
    max_step = 6
    inf = np.float32(1e6)
    for row in range(height - 2, -1, -1):
        candidates = []
        for shift in range(-max_step, max_step + 1):
            shifted = np.full(width, inf, dtype=np.float32)
            if shift < 0:
                shifted[:shift] = dp[-shift:]
            elif shift > 0:
                shifted[shift:] = dp[:-shift]
            else:
                shifted[:] = dp
            candidates.append(shifted)
        stacked = np.vstack(candidates)
        best_index = np.argmin(stacked, axis=0)
        dp = pixel_cost[row] + stacked[best_index, np.arange(width)]
        parents[row] = best_index.astype(np.int8) - max_step
    x = int(np.argmin(dp))
    points: list[tuple[float, float]] = []
    for row in range(0, height):
        points.append((float(x), float(row + y_offset)))
        if row < height - 1:
            # ``parents`` stores the shift used to read the next-row DP
            # vector.  The corresponding next x is the opposite shift.
            x = int(np.clip(x - int(parents[row, x]), 0, width - 1))
    path = np.asarray(points, dtype=np.float32)
    # A path through mostly dark pixels is not a detected boundary.
    sample_y = np.clip(path[:, 1].astype(int) - y_offset, 0, height - 1)
    if float(np.mean(score[sample_y, path[:, 0].astype(int)])) < 0.18:
        return None
    return path


def _robust_curve(points: PointArray | None) -> PointArray | None:
    if points is None or len(points) < 10:
        return None
    ys, xs = points[:, 1].astype(np.float64), points[:, 0].astype(np.float64)
    # Fragmented connected components can contribute several samples for the
    # same row.  Collapse them first so a RANSAC sample never fits repeated y
    # values (which is numerically singular for a polynomial curve).
    unique_ys = np.unique(ys)
    xs = np.asarray([np.median(xs[ys == y]) for y in unique_ys], dtype=np.float64)
    ys = unique_ys
    if len(ys) < 10:
        return None
    degree = 2 if len(ys) >= 18 else 1
    rng = np.random.default_rng(20260710)
    best: np.ndarray | None = None
    best_count = 0
    sample_size = degree + 1
    for _ in range(min(48, max(8, len(ys) * 2))):
        chosen = rng.choice(len(ys), size=sample_size, replace=False)
        try:
            coeff = np.polyfit(ys[chosen], xs[chosen], degree)
        except (np.linalg.LinAlgError, ValueError):
            continue
        residual = np.abs(np.polyval(coeff, ys) - xs)
        inliers = residual < 10.0
        if int(np.count_nonzero(inliers)) > best_count:
            best = inliers
            best_count = int(np.count_nonzero(inliers))
    if best is None or best_count < max(8, len(ys) // 4):
        best = np.ones(len(ys), dtype=bool)
    coeff = np.polyfit(ys[best], xs[best], degree)
    sample_y = np.linspace(float(np.min(ys)), float(np.max(ys)), 80)
    sample_x = np.polyval(coeff, sample_y)
    return np.column_stack([sample_x, sample_y]).astype(np.float32)


def _scale_points(points: PointArray, sx: float, sy: float) -> PointArray:
    out = points.copy()
    out[:, 0] *= sx
    out[:, 1] *= sy
    return out


def _x_at(points: PointArray, y: float | np.ndarray) -> float | np.ndarray:
    value = np.interp(y, points[:, 1], points[:, 0])
    return float(value) if np.ndim(value) == 0 else value


def _mid_curve(left: PointArray, right: PointArray, height: int) -> PointArray:
    ys = np.linspace(max(left[0, 1], right[0, 1]), min(left[-1, 1], right[-1, 1]), 80)
    if len(ys) < 2 or not np.isfinite(ys).all():
        ys = np.linspace(height * 0.4, height * 0.98, 80)
    xs = (_x_at(left, ys) + _x_at(right, ys)) / 2.0
    return np.column_stack([xs, ys]).astype(np.float32)


def _curvature(points: PointArray | None, y: float) -> float | None:
    if points is None or len(points) < 5:
        return None
    coeff = np.polyfit(points[:, 1], points[:, 0], 2)
    first = 2.0 * coeff[0] * y + coeff[1]
    return float((2.0 * coeff[0]) / max(1e-6, (1.0 + first * first) ** 1.5))


def _heading_from_center(points: PointArray | None, width: int, height: int) -> float | None:
    if points is None:
        return None
    near_y, far_y = height * 0.86, height * 0.58
    return float((_x_at(points, far_y) - _x_at(points, near_y)) / max(1.0, width))


def _action_from_geometry(offset: float, heading: float, curvature: float, mode: str) -> str:
    if mode == "PREDICT":
        return "PREDICT_HOLD"
    score = heading * 1.8 + offset * 0.45 + curvature * 180.0
    magnitude = abs(score)
    if magnitude < 0.025:
        return "STRAIGHT"
    side = "RIGHT" if score > 0 else "LEFT"
    if magnitude >= 0.20:
        return f"HARD_{side}"
    if magnitude >= 0.075:
        return f"TURN_{side}"
    return f"SLIGHT_{side}"


def _curve_to_array(curve: object) -> PointArray | None:
    values = getattr(curve, "points", None)
    if not values or len(values) < 2:
        return None
    return np.asarray(values, dtype=np.float32)
