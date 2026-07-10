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
    lane_type: str = "unknown"
    lane_confidence: float = 0.0
    lane_width: float | None = None
    lane_reason: str = ""
    lane_rejected_votes: int = 0
    line_valid: bool = False
    lead_car_present: bool = False
    lead_car_label: str = ""
    lead_car_offset: float | None = None
    lead_car_distance_level: str = "UNKNOWN"
    lead_car_confidence: float = 0.0
    lead_car_box_height_ratio: float = 0.0
    lead_car_box_area_ratio: float = 0.0
    lead_car_bottom_ratio: float = 0.0
    lead_car_stable_frames: int = 0
    lead_car_lost_frames: int = 0
    obstacle_present: bool = False
    obstacle_label: str = ""
    obstacle_confidence: float = 0.0
    obstacle_center_offset: float | None = None
    obstacle_side: str = "UNKNOWN"
    obstacle_distance_level: str = "UNKNOWN"
    obstacle_threat_level: str = "CLEAR"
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
