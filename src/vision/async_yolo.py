from __future__ import annotations

import multiprocessing as mp
import os
import queue
import time
from dataclasses import dataclass, field
from typing import Any

import numpy as np

VALID_MODES = {"OFF", "MONITOR", "ACTIVE"}


@dataclass(frozen=True)
class AsyncYoloResult:
    detections: list[Any] = field(default_factory=list)
    latency_ms: float = 0.0
    generation: int = 0
    timestamp: float = 0.0
    ready: bool = False
    error: str = ""


def _worker_main(frame_queue: Any, result_queue: Any, model_cfg: dict[str, Any]) -> None:
    from src.vision.yolo_detector import YoloDetector

    try:
        os.nice(10)
    except OSError:
        pass
    detector = None
    max_fps = max(0.5, float(model_cfg.get("async_max_fps", 2.0)))
    min_interval = 1.0 / max_fps
    generation = 0
    try:
        while True:
            frame = frame_queue.get()
            if frame is None:
                return
            started = time.perf_counter()
            try:
                if detector is None:
                    detector = YoloDetector(
                        model_path=model_cfg.get("path"),
                        labels_path=model_cfg.get("labels"),
                        class_num=int(model_cfg.get("class_num", 80)),
                        input_shape=(
                            int(model_cfg.get("input_height", 640)),
                            int(model_cfg.get("input_width", 640)),
                        ),
                        conf_thres=float(model_cfg.get("conf_thres", 0.25)),
                        iou_thres=float(model_cfg.get("iou_thres", 0.5)),
                        device_id=int(model_cfg.get("device_id", 0)),
                        no_detector_ok=bool(model_cfg.get("no_detector_ok", False)),
                    )
                    print("async YOLO process initialized", flush=True)
                detections = detector.detect(frame)
                generation += 1
                payload = (
                    list(detections),
                    (time.perf_counter() - started) * 1000.0,
                    generation,
                    time.monotonic(),
                    "",
                )
            except Exception as exc:
                generation += 1
                payload = ([], 0.0, generation, time.monotonic(), repr(exc))
                print(f"async YOLO process error: {exc!r}", flush=True)
                if detector is not None:
                    try:
                        detector.close()
                    except Exception:
                        pass
                    detector = None
            try:
                while True:
                    result_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                result_queue.put_nowait(payload)
            except queue.Full:
                pass
            remaining = min_interval - (time.perf_counter() - started)
            if remaining > 0:
                time.sleep(remaining)
    finally:
        if detector is not None:
            detector.close()


class AsyncYoloWorker:
    """Low-priority YOLO process using a one-frame overwrite queue."""

    def __init__(self, model_cfg: dict[str, Any], logger: Any):
        self.model_cfg = dict(model_cfg)
        self.logger = logger
        self._ctx = mp.get_context("spawn")
        self._frames = self._ctx.Queue(maxsize=1)
        self._results = self._ctx.Queue(maxsize=2)
        self._mode = "OFF"
        self._generation_offset = 0
        self._result = AsyncYoloResult()
        self._process = self._ctx.Process(
            target=_worker_main,
            args=(self._frames, self._results, self.model_cfg),
            name="async-yolo",
            daemon=True,
        )
        self._process.start()

    def set_mode(self, mode: str) -> str:
        normalized = str(mode or "OFF").strip().upper()
        if normalized not in VALID_MODES:
            normalized = "OFF"
        if normalized != self._mode:
            self._mode = normalized
            if normalized == "OFF":
                self._generation_offset = self._result.generation + 1
                self._result = AsyncYoloResult(generation=self._generation_offset)
                self._drain(self._frames)
                self._drain(self._results)
        return normalized

    def submit(self, frame: np.ndarray) -> None:
        if self._mode == "OFF" or not self._process.is_alive():
            return
        try:
            self._frames.put_nowait(frame.copy())
            return
        except queue.Full:
            pass
        self._drain(self._frames)
        try:
            self._frames.put_nowait(frame.copy())
        except queue.Full:
            pass

    def latest(self) -> AsyncYoloResult:
        while True:
            try:
                detections, latency_ms, generation, timestamp, error = self._results.get_nowait()
            except queue.Empty:
                break
            self._result = AsyncYoloResult(
                detections=list(detections),
                latency_ms=float(latency_ms),
                generation=self._generation_offset + int(generation),
                timestamp=float(timestamp),
                ready=not bool(error),
                error=str(error),
            )
        if not self._process.is_alive() and self._mode != "OFF":
            return AsyncYoloResult(
                generation=self._result.generation + 1,
                timestamp=time.monotonic(),
                error=f"YOLO process exited: {self._process.exitcode}",
            )
        return self._result

    def close(self) -> None:
        self._drain(self._frames)
        try:
            self._frames.put_nowait(None)
        except queue.Full:
            pass
        self._process.join(timeout=4.0)
        if self._process.is_alive():
            self._process.terminate()
            self._process.join(timeout=1.0)
        self._frames.close()
        self._results.close()

    @staticmethod
    def _drain(target: Any) -> None:
        try:
            while True:
                target.get_nowait()
        except queue.Empty:
            pass
