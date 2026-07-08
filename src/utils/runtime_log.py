from __future__ import annotations

import json
import os
from dataclasses import asdict, dataclass
from typing import Any, TextIO


@dataclass
class RuntimeLogRecord:
    frame_id: int
    timestamp_ms: int
    source: str
    detections_count: int = 0
    traffic_raw: str = "UNKNOWN"
    traffic_stable: str = "UNKNOWN"
    lane_offset: float | None = None
    line_valid: bool = False
    lane_detected: bool = False
    lane_confidence: float = 0.0
    lane_mode: str = "UNKNOWN"
    lane_identity: str = "UNKNOWN"
    lane_reason: str = ""
    lead_car_present: bool = False
    lead_car_offset: float | None = None
    lead_car_distance_level: str = "UNKNOWN"
    lead_car_confidence: float = 0.0
    behavior_mode: str = ""
    motion_error: float | None = None
    motion_angle: float | None = None
    motion_wz: float | None = None
    motion_command: str = ""
    serial_tx: str = ""
    serial_status: str = ""
    serial_rx: str = ""
    latency_ms: float = 0.0
    event: str = "frame"
    reason: str = ""

    def to_json(self) -> str:
        return json.dumps(asdict(self), ensure_ascii=False, sort_keys=True)


class RuntimeRecorder:
    def __init__(self, logger: Any, output_path: str | None = None):
        self.logger = logger
        self.output_path = output_path
        self._file: TextIO | None = None

        if output_path:
            parent = os.path.dirname(os.path.abspath(output_path))
            if parent:
                os.makedirs(parent, exist_ok=True)
            self._file = open(output_path, "a", encoding="utf-8")

    def record(self, record: RuntimeLogRecord) -> None:
        line = record.to_json()
        self.logger.info("runtime_record=%s", line)
        if self._file is not None:
            self._file.write(line + "\n")
            self._file.flush()

    def close(self) -> None:
        if self._file is not None:
            self._file.close()
            self._file = None
