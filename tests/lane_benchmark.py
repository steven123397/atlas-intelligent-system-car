"""Offline visual comparison for traditional dual-white-boundary lane trackers.

Example:
    python tests/lane_benchmark.py
    python tests/lane_benchmark.py --max-frames 180 --output tmp/lane_benchmark_preview
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from collections import Counter
from dataclasses import asdict, dataclass, field
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from lane_benchmark_algorithms import LaneAlgorithm, LaneEstimate, make_algorithms


@dataclass
class AlgorithmStats:
    algorithm: str
    frames: int = 0
    dual_frames: int = 0
    predicted_frames: int = 0
    lost_frames: int = 0
    invalid_geometry_frames: int = 0
    action_flips: int = 0
    processing_ms: list[float] = field(default_factory=list)
    lane_widths: list[float] = field(default_factory=list)
    actions: Counter[str] = field(default_factory=Counter)
    _last_turn_direction: str | None = None

    def add(self, estimate: LaneEstimate) -> None:
        self.frames += 1
        self.processing_ms.append(estimate.processing_ms)
        self.actions[estimate.action] += 1
        if estimate.mode == "DUAL":
            self.dual_frames += 1
        elif estimate.mode == "PREDICT":
            self.predicted_frames += 1
        else:
            self.lost_frames += 1
        if estimate.reason == "implausible_width":
            self.invalid_geometry_frames += 1
        if estimate.lane_width is not None:
            self.lane_widths.append(float(estimate.lane_width))
        direction = _turn_direction(estimate.action)
        if direction is not None:
            if self._last_turn_direction is not None and direction != self._last_turn_direction:
                self.action_flips += 1
            self._last_turn_direction = direction

    def report(self) -> dict[str, object]:
        timing = np.asarray(self.processing_ms, dtype=np.float64)
        widths = np.asarray(self.lane_widths, dtype=np.float64)
        width_cv = None
        if widths.size >= 2 and float(np.mean(widths)) > 1.0:
            width_cv = float(np.std(widths) / np.mean(widths))
        return {
            "algorithm": self.algorithm,
            "frames": self.frames,
            "dual_ratio": _ratio(self.dual_frames, self.frames),
            "prediction_ratio": _ratio(self.predicted_frames, self.frames),
            "lost_ratio": _ratio(self.lost_frames, self.frames),
            "invalid_geometry_frames": self.invalid_geometry_frames,
            "action_flips": self.action_flips,
            "lane_width_cv": None if width_cv is None else round(width_cv, 5),
            "mean_processing_ms": _round_or_none(float(np.mean(timing)) if timing.size else None),
            "p95_processing_ms": _round_or_none(float(np.percentile(timing, 95)) if timing.size else None),
            "max_processing_ms": _round_or_none(float(np.max(timing)) if timing.size else None),
            "actions": dict(self.actions),
        }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=ROOT / "tests" / "testvideo.mp4")
    parser.add_argument("--output", type=Path, default=ROOT / "tmp" / "lane_benchmark")
    parser.add_argument("--max-frames", type=int, default=0, help="0 means the whole video")
    parser.add_argument("--no-individual-videos", action="store_true", help="Only write the comparison video and reports")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if not args.input.is_file():
        raise SystemExit(f"Input video was not found: {args.input}")
    args.output.mkdir(parents=True, exist_ok=True)

    capture = cv2.VideoCapture(str(args.input))
    if not capture.isOpened():
        raise SystemExit(f"Cannot open input video: {args.input}")
    fps = capture.get(cv2.CAP_PROP_FPS) or 30.0
    frame_width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    frame_height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    source_frames = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
    algorithms = make_algorithms()
    stats = {algorithm.name: AlgorithmStats(algorithm.name) for algorithm in algorithms}
    codec = cv2.VideoWriter_fourcc(*"mp4v")
    individual_writers: dict[str, cv2.VideoWriter] = {}
    if not args.no_individual_videos:
        for index, algorithm in enumerate(algorithms, start=1):
            path = args.output / f"{index:02d}_{algorithm.name}.mp4"
            individual_writers[algorithm.name] = _open_writer(path, codec, fps, (frame_width, frame_height))
    thumb_size = (frame_width // 2, frame_height // 2)
    comparison_path = args.output / "comparison_2x3.mp4"
    comparison_writer = _open_writer(comparison_path, codec, fps, (thumb_size[0] * 2, thumb_size[1] * 3))

    print(f"Input: {args.input}")
    print(f"Video: {source_frames} frames, {fps:.2f} FPS, {frame_width}x{frame_height}")
    print("Algorithms: " + ", ".join(algorithm.name for algorithm in algorithms))
    print(f"Output: {args.output}")

    frame_id = 0
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            rendered: list[np.ndarray] = []
            for algorithm in algorithms:
                started = time.perf_counter()
                estimate = algorithm.process(frame)
                estimate.processing_ms = (time.perf_counter() - started) * 1000.0
                stats[algorithm.name].add(estimate)
                overlay = draw_estimate(frame, estimate, frame_id)
                rendered.append(overlay)
                writer = individual_writers.get(algorithm.name)
                if writer is not None:
                    writer.write(overlay)
            comparison_writer.write(make_comparison_frame(rendered, thumb_size))
            frame_id += 1
            if frame_id % 120 == 0 or (args.max_frames and frame_id == args.max_frames):
                print(f"Processed {frame_id}/{source_frames if not args.max_frames else args.max_frames} frames")
            if args.max_frames and frame_id >= args.max_frames:
                break
    finally:
        capture.release()
        comparison_writer.release()
        for writer in individual_writers.values():
            writer.release()

    reports = [stats[algorithm.name].report() for algorithm in algorithms]
    summary = {
        "input": str(args.input),
        "frames_processed": frame_id,
        "source_fps": fps,
        "source_size": [frame_width, frame_height],
        "comparison_video": str(comparison_path),
        "algorithms": reports,
    }
    _write_reports(args.output, reports, summary)
    print("\nSummary:")
    for report in reports:
        print(
            f"  {report['algorithm']:18s} dual={report['dual_ratio']:.1%} "
            f"lost={report['lost_ratio']:.1%} flips={report['action_flips']} "
            f"p95={report['p95_processing_ms']:.2f} ms"
        )
    print(f"\nComparison video: {comparison_path}")
    print(f"Metrics JSON/CSV: {args.output}")
    return 0


def draw_estimate(frame: np.ndarray, estimate: LaneEstimate, frame_id: int) -> np.ndarray:
    output = frame.copy()
    mask = cv2.resize(estimate.mask, (frame.shape[1], frame.shape[0]), interpolation=cv2.INTER_NEAREST)
    tint = np.zeros_like(output)
    tint[:, :, 1] = mask
    output = cv2.addWeighted(output, 1.0, tint, 0.18, 0.0)
    _draw_curve(output, estimate.left, (255, 80, 0), 3)
    _draw_curve(output, estimate.right, (0, 70, 255), 3)
    _draw_curve(output, estimate.center, (0, 255, 0) if estimate.valid else (0, 210, 255), 3)
    height, width = output.shape[:2]
    body_x = width // 2
    cv2.line(output, (body_x, int(height * 0.45)), (body_x, height - 1), (180, 180, 180), 1, cv2.LINE_AA)
    if estimate.control_point is not None:
        x, y = (int(round(estimate.control_point[0])), int(round(estimate.control_point[1])))
        cv2.circle(output, (x, y), 8, (0, 255, 255), -1, cv2.LINE_AA)
        cv2.line(output, (body_x, y), (x, y), (0, 255, 255), 2, cv2.LINE_AA)

    panel_bottom = 126
    cv2.rectangle(output, (8, 8), (590, panel_bottom), (0, 0, 0), -1)
    color = (0, 255, 0) if estimate.valid else (0, 0, 255)
    cv2.putText(output, estimate.algorithm, (20, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(output, f"{estimate.action} [{estimate.mode}]", (20, 63), cv2.FONT_HERSHEY_SIMPLEX, 0.68, color, 2, cv2.LINE_AA)
    offset = "N/A" if estimate.offset is None else f"{estimate.offset:+.3f}"
    heading = "N/A" if estimate.heading is None else f"{estimate.heading:+.3f}"
    curvature = "N/A" if estimate.curvature is None else f"{estimate.curvature:+.5f}"
    cv2.putText(
        output,
        f"offset {offset}  heading {heading}  curve {curvature}",
        (20, 89),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.48,
        (230, 230, 230),
        1,
        cv2.LINE_AA,
    )
    width_text = "N/A" if estimate.lane_width is None else f"{estimate.lane_width:.0f}"
    cv2.putText(
        output,
        f"conf {estimate.confidence:.2f}  width {width_text}  {estimate.processing_ms:.2f} ms  {estimate.reason[:28]}",
        (20, 113),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (200, 200, 200),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(output, f"frame {frame_id}", (width - 150, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1)
    return output


def make_comparison_frame(frames: list[np.ndarray], thumb_size: tuple[int, int]) -> np.ndarray:
    tiles = [cv2.resize(frame, thumb_size, interpolation=cv2.INTER_AREA) for frame in frames]
    blank = np.zeros_like(tiles[0])
    while len(tiles) < 6:
        tiles.append(blank.copy())
    return cv2.vconcat([cv2.hconcat(tiles[0:2]), cv2.hconcat(tiles[2:4]), cv2.hconcat(tiles[4:6])])


def _draw_curve(frame: np.ndarray, points: np.ndarray | None, color: tuple[int, int, int], thickness: int) -> None:
    if points is None or len(points) < 2:
        return
    array = np.rint(points).astype(np.int32).reshape((-1, 1, 2))
    cv2.polylines(frame, [array], False, color, thickness, cv2.LINE_AA)


def _open_writer(path: Path, codec: int, fps: float, size: tuple[int, int]) -> cv2.VideoWriter:
    writer = cv2.VideoWriter(str(path), codec, fps, size)
    if not writer.isOpened():
        raise RuntimeError(f"Cannot create video writer: {path}")
    return writer


def _write_reports(output: Path, reports: list[dict[str, object]], summary: dict[str, object]) -> None:
    (output / "benchmark_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    columns = [
        "algorithm", "frames", "dual_ratio", "prediction_ratio", "lost_ratio", "invalid_geometry_frames",
        "action_flips", "lane_width_cv", "mean_processing_ms", "p95_processing_ms", "max_processing_ms",
    ]
    with (output / "benchmark_summary.csv").open("w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=columns)
        writer.writeheader()
        for report in reports:
            writer.writerow({column: report.get(column) for column in columns})


def _turn_direction(action: str) -> str | None:
    if action.endswith("LEFT"):
        return "LEFT"
    if action.endswith("RIGHT"):
        return "RIGHT"
    return None


def _ratio(numerator: int, denominator: int) -> float:
    return 0.0 if denominator == 0 else numerator / denominator


def _round_or_none(value: float | None) -> float | None:
    return None if value is None else round(value, 4)


if __name__ == "__main__":
    raise SystemExit(main())
