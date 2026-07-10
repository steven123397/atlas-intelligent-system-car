from __future__ import annotations

from typing import Optional

import cv2
import numpy as np


def draw_lane_overlay(
    frame: np.ndarray,
    lane_offset: Optional[float],
    lane_valid: bool,
    center_x: Optional[float] = None,
    left_x: Optional[float] = None,
    right_x: Optional[float] = None,
    line_type: str = "unknown",
    confidence: float = 0.0,
    lane_width: Optional[float] = None,
    reason: str = "",
    rejected_votes: int = 0,
    left_curve: object = None,
    right_curve: object = None,
    center_curve: object = None,
    control_point: tuple[float, int] | None = None,
) -> np.ndarray:
    h, w = frame.shape[:2]
    out = frame.copy()

    if lane_offset is not None and center_x is None:
        center_x = int((0.5 + float(lane_offset) * 0.5) * w)

    drew_left_curve = _draw_curve(out, left_curve, (255, 0, 0), 3)
    drew_right_curve = _draw_curve(out, right_curve, (0, 0, 255), 3)
    drew_center_curve = _draw_curve(out, center_curve, (0, 255, 0) if lane_valid else (0, 255, 255), 3)

    if left_x is not None and not drew_left_curve:
        cv2.line(out, (int(left_x), 0), (int(left_x), h), (255, 0, 0), 2)
    if right_x is not None and not drew_right_curve:
        cv2.line(out, (int(right_x), 0), (int(right_x), h), (0, 0, 255), 2)

    if center_x is not None and lane_valid:
        color = (0, 255, 0)
    elif center_x is not None:
        color = (0, 255, 255)
    else:
        color = (0, 0, 255)

    if center_x is not None and not drew_center_curve:
        cv2.line(out, (int(center_x), 0), (int(center_x), h), color, 2)
        for y in range(0, h, 40):
            cv2.circle(out, (int(center_x), y), 3, color, -1)

    cx = w // 2
    cv2.line(out, (cx, 0), (cx, h), (128, 128, 128), 1)
    cv2.putText(out, "body", (cx + 5, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (160, 160, 160), 1)
    if control_point is not None:
        px = int(round(control_point[0]))
        py = int(control_point[1])
        cv2.circle(out, (px, py), 7, (0, 255, 255), -1)
        cv2.circle(out, (px, py), 11, (0, 0, 0), 2)
        cv2.line(out, (cx, py), (px, py), (0, 255, 255), 2)

    offset_text = f"offset: {lane_offset:.3f}" if lane_offset is not None else "offset: N/A"
    valid_text = "VALID" if lane_valid else "LOST"
    type_text = f" [{line_type}]" if line_type != "unknown" else ""
    width_text = "width: N/A" if lane_width is None else f"width: {lane_width:.0f}"
    reason_text = reason[:30] if reason else ""

    cv2.rectangle(out, (5, 5), (390, 92), (0, 0, 0), -1)
    cv2.putText(out, offset_text + type_text, (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cv2.putText(out, valid_text, (15, 58), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                (0, 255, 0) if lane_valid else (0, 0, 255), 2)
    cv2.putText(
        out,
        f"conf: {confidence:.2f}  {width_text}  rej: {rejected_votes}",
        (105, 58),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.48,
        (220, 220, 220),
        1,
    )
    if reason_text:
        cv2.putText(out, reason_text, (15, 82), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (200, 200, 200), 1)

    return out


def _draw_curve(frame: np.ndarray, curve: object, color: tuple[int, int, int], thickness: int) -> bool:
    points = getattr(curve, "points", None)
    if not points or len(points) < 2:
        return False
    arr = np.array(points, dtype=np.int32).reshape((-1, 1, 2))
    cv2.polylines(frame, [arr], isClosed=False, color=color, thickness=thickness, lineType=cv2.LINE_AA)
    return True


def draw_control_overlay(
    frame: np.ndarray,
    mode: str = "",
    vx: float = 0.0,
    wz: float = 0.0,
    error: float = 0.0,
    angle: float = 0.0,
    reason: str = "",
) -> np.ndarray:
    h, w = frame.shape[:2]
    out = frame.copy()

    panel_h = 110
    cv2.rectangle(out, (0, h - panel_h), (w, h), (0, 0, 0), -1)

    cv2.putText(out, f"MODE: {mode}", (15, h - 85), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    cv2.putText(out, f"vx: {vx:.0f}  wz: {wz:.0f}", (15, h - 60), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    cv2.putText(out, f"err: {error:.3f}  angle: {angle:.1f}", (15, h - 38), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
    if reason:
        cv2.putText(out, f"reason: {reason}", (200, h - 85), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

    bar_w = 200
    bar_x = w - bar_w - 15
    bar_y = h - 75
    cv2.rectangle(out, (bar_x, bar_y), (bar_x + bar_w, bar_y + 12), (60, 60, 60), -1)
    center = bar_x + bar_w // 2
    cv2.line(out, (center, bar_y - 2), (center, bar_y + 14), (128, 128, 128), 1)
    steer = max(-1.0, min(1.0, angle / 45.0))
    fill_x = int(center + steer * bar_w // 2)
    fill_color = (0, 255, 0) if abs(steer) < 0.3 else (0, 255, 255) if abs(steer) < 0.6 else (0, 0, 255)
    if steer >= 0:
        cv2.rectangle(out, (center, bar_y), (fill_x, bar_y + 12), fill_color, -1)
    else:
        cv2.rectangle(out, (fill_x, bar_y), (center, bar_y + 12), fill_color, -1)

    cv2.putText(out, "L", (bar_x - 12, bar_y + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
    cv2.putText(out, "R", (bar_x + bar_w + 4, bar_y + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)

    return out


def draw_obstacle_overlay(
    frame: np.ndarray,
    present: bool = False,
    label: str = "",
    confidence: float = 0.0,
    center_offset: Optional[float] = None,
    side: str = "UNKNOWN",
    distance_level: str = "UNKNOWN",
    threat_level: str = "CLEAR",
) -> np.ndarray:
    h, w = frame.shape[:2]
    out = frame.copy()

    color = (0, 255, 0)
    threat = (threat_level or "CLEAR").upper()
    if threat == "WATCH":
        color = (0, 255, 255)
    elif threat == "BLOCKED":
        color = (0, 128, 255)
    elif threat == "CRITICAL":
        color = (0, 0, 255)

    x0 = max(5, w - 315)
    y0 = 5
    cv2.rectangle(out, (x0, y0), (w - 5, y0 + 82), (0, 0, 0), -1)
    cv2.putText(out, f"OBSTACLE: {threat}", (x0 + 10, y0 + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
    if present:
        offset_text = "N/A" if center_offset is None else f"{center_offset:.2f}"
        name = label[:14] if label else "object"
        cv2.putText(
            out,
            f"{name} {confidence:.2f} {side}",
            (x0 + 10, y0 + 48),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (255, 255, 255),
            1,
        )
        cv2.putText(
            out,
            f"dist: {distance_level}  off: {offset_text}",
            (x0 + 10, y0 + 70),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (220, 220, 220),
            1,
        )
    else:
        cv2.putText(out, "clear", (x0 + 10, y0 + 52), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (220, 220, 220), 1)
    return out


def draw_follow_overlay(
    frame: np.ndarray,
    present: bool = False,
    label: str = "",
    confidence: float = 0.0,
    center_offset: Optional[float] = None,
    distance_level: str = "UNKNOWN",
    stable_frames: int = 0,
    lost_frames: int = 0,
) -> np.ndarray:
    h, _ = frame.shape[:2]
    out = frame.copy()

    x0 = 5
    y0 = 98
    color = (0, 255, 0) if present else (0, 0, 255)
    if distance_level == "NEAR":
        color = (0, 255, 255)
    elif distance_level == "TOO_CLOSE":
        color = (0, 0, 255)

    cv2.rectangle(out, (x0, y0), (360, y0 + 82), (0, 0, 0), -1)
    status = "PRESENT" if present else "LOST"
    cv2.putText(out, f"LEAD: {status}", (x0 + 10, y0 + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
    if present:
        offset_text = "N/A" if center_offset is None else f"{center_offset:.2f}"
        name = label[:14] if label else "lead_car"
        cv2.putText(
            out,
            f"{name} {confidence:.2f} dist:{distance_level}",
            (x0 + 10, y0 + 48),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (255, 255, 255),
            1,
        )
        cv2.putText(
            out,
            f"off:{offset_text} stable:{stable_frames} lost:{lost_frames}",
            (x0 + 10, y0 + 70),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (220, 220, 220),
            1,
        )
    else:
        cv2.putText(
            out,
            f"lost:{lost_frames}",
            (x0 + 10, min(h - 10, y0 + 52)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (220, 220, 220),
            1,
        )
    return out


def draw_yolo_overlay(frame: np.ndarray, detections: list) -> np.ndarray:
    from src.vision.yolo_postprocess import draw_detections
    return draw_detections(frame, detections)
