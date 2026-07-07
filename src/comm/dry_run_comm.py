from __future__ import annotations

import threading
import time
from dataclasses import dataclass


MAX_SPEED = 1000
MAX_TURN_ANGLE = 90


@dataclass
class CommResult:
    status: str
    line: str = ""

    @property
    def ok(self) -> bool:
        return self.status == "OK"


class DryRunComm:
    def __init__(self, min_send_interval: float = 0.05):
        self.min_send_interval = max(0.0, min_send_interval)
        self._last_send_time = 0.0
        self.mode = "SAFE"
        self.armed = False
        self.failsafe = False
        self.default_speed = 500
        self.hb_seq = 0
        self.wheels = (0, 0, 0, 0)
        self._io_lock = threading.Lock()

    def open(self) -> None:
        print("[dry-run] open")

    def send_line(self, command: str) -> CommResult:
        with self._io_lock:
            return self._send_line_locked(self._normalize_command(command))

    def _send_line_locked(self, command: str) -> CommResult:
        self._wait_for_send_slot()
        text = command.strip()
        print(f"[dry-run] TX: {text}")
        self._last_send_time = time.monotonic()
        upper = text.upper()
        parts = upper.split()
        head = parts[0] if parts else ""
        if head == "MODE":
            return self._handle_mode(parts)
        if head == "ARM":
            if self.mode != "RC":
                return CommResult("ERR", f"ERR ARM mode={self.mode}")
            self.armed = True
            self.failsafe = False
            return CommResult("OK", "OK ARM mode=RC timeout=500")
        if head == "DISARM":
            self.armed = False
            self._stop()
            return CommResult("OK", f"OK DISARM mode={self.mode}")
        if head == "HB":
            if len(parts) > 1:
                try:
                    self.hb_seq = int(parts[1])
                except ValueError:
                    self.hb_seq += 1
            else:
                self.hb_seq += 1
            return CommResult(
                "OK",
                f"OK HB seq={self.hb_seq} mode={self.mode} armed={int(self.armed)} failsafe={int(self.failsafe)}",
            )
        if upper == "PING":
            return CommResult("OK", "OK PONG")
        if upper == "HELP":
            return CommResult("OK", "OK HELP PING ST SPD MODE ARM DISARM HB F B SL SR T V S W")
        if upper == "ST":
            return CommResult(
                "OK",
                "OK ST ver=1 "
                f"mode={self.mode} armed={int(self.armed)} failsafe={int(self.failsafe)} "
                f"default={self.default_speed} timeout=500 max={MAX_SPEED} step_limit=1000 "
                f"step_hz=4000 en=1 fl={self.wheels[0]} fr={self.wheels[1]} "
                f"rl={self.wheels[2]} rr={self.wheels[3]}",
            )
        if head == "SPD":
            if len(parts) > 1:
                try:
                    value = int(parts[1])
                except ValueError:
                    return CommResult("ERR", f"ERR SPD value={parts[1]}")
                if not 0 <= value <= MAX_SPEED:
                    return CommResult("ERR", "ERR USAGE: SPD speed")
                self.default_speed = value
            return CommResult("OK", f"OK SPD default={self.default_speed}")
        if upper == "S":
            self._stop()
            return self._motion_response("S")
        if head in {"F", "B", "SL", "SR", "T", "V", "W"} and not self._motion_allowed():
            return CommResult(
                "ERR",
                f"ERR LOCKED cmd={head} mode={self.mode} armed={int(self.armed)} failsafe={int(self.failsafe)}",
            )
        if head in {"F", "B", "SL", "SR"}:
            return self._handle_directional_motion(head, parts)
        if head == "T":
            return self._handle_turn(parts)
        if head == "V":
            return self._handle_vector(parts)
        if head == "W":
            return self._handle_raw_wheels(parts)
        return CommResult("ERR", f"ERR UNKNOWN CMD: {text}")

    def close(self) -> None:
        print("[dry-run] close")

    def _wait_for_send_slot(self) -> None:
        if self._last_send_time <= 0:
            return
        elapsed = time.monotonic() - self._last_send_time
        remaining = self.min_send_interval - elapsed
        if remaining > 0:
            time.sleep(remaining)

    @staticmethod
    def _normalize_command(command: str) -> str:
        text = " ".join(command.strip().split())
        if not text:
            raise ValueError("empty serial command")
        try:
            text.encode("ascii")
        except UnicodeEncodeError as exc:
            raise ValueError(f"non-ascii serial command: {command!r}") from exc
        return text.upper()

    def _handle_mode(self, parts: list[str]) -> CommResult:
        if len(parts) == 1:
            return CommResult("OK", f"OK MODE mode={self.mode} armed={int(self.armed)} failsafe={int(self.failsafe)}")
        mode = parts[1]
        if mode not in {"SAFE", "RC", "TEST", "AUTO"}:
            return CommResult("ERR", f"ERR MODE mode={mode}")
        self._stop()
        self.mode = mode
        self.failsafe = False
        self.armed = mode == "TEST"
        return CommResult("OK", f"OK MODE mode={self.mode} armed={int(self.armed)} failsafe=0")

    def _motion_allowed(self) -> bool:
        return self.mode == "TEST" or (self.mode == "RC" and self.armed and not self.failsafe)

    def _stop(self) -> None:
        self.wheels = (0, 0, 0, 0)

    def _handle_directional_motion(self, head: str, parts: list[str]) -> CommResult:
        if len(parts) > 2:
            return CommResult("ERR", f"ERR USAGE: {head} [speed]")
        if len(parts) == 2:
            speed = self._parse_int(parts[1])
            if speed is None or not 0 <= speed <= MAX_SPEED:
                return CommResult("ERR", f"ERR USAGE: {head} [speed]")
        else:
            speed = self.default_speed

        if head == "F":
            self.wheels = (speed, speed, speed, speed)
        elif head == "B":
            self.wheels = (-speed, -speed, -speed, -speed)
        elif head == "SL":
            self.wheels = (-speed, speed, speed, -speed)
        elif head == "SR":
            self.wheels = (speed, -speed, -speed, speed)
        return self._motion_response(head)

    def _handle_turn(self, parts: list[str]) -> CommResult:
        if len(parts) != 3:
            return CommResult("ERR", "ERR USAGE: T speed angle")
        speed = self._parse_int(parts[1])
        angle = self._parse_int(parts[2])
        if speed is None or not -MAX_SPEED <= speed <= MAX_SPEED:
            return CommResult("ERR", "ERR USAGE: T speed angle")
        if angle is None or not -MAX_TURN_ANGLE <= angle <= MAX_TURN_ANGLE:
            return CommResult("ERR", "ERR USAGE: T speed angle")
        turn = int(round(speed * angle / MAX_TURN_ANGLE))
        self.wheels = self._clip_wheels((speed - turn, speed + turn, speed - turn, speed + turn))
        return self._motion_response("T")

    def _handle_vector(self, parts: list[str]) -> CommResult:
        if len(parts) != 4:
            return CommResult("ERR", "ERR USAGE: V vx vy wz")
        values = [self._parse_int(item) for item in parts[1:]]
        if any(value is None or not -MAX_SPEED <= value <= MAX_SPEED for value in values):
            return CommResult("ERR", "ERR USAGE: V vx vy wz")
        vx, vy, wz = (int(value) for value in values)
        self.wheels = self._clip_wheels((vx - vy - wz, vx + vy + wz, vx + vy - wz, vx - vy + wz))
        return self._motion_response("V")

    def _handle_raw_wheels(self, parts: list[str]) -> CommResult:
        if len(parts) != 5:
            return CommResult("ERR", "ERR USAGE: W fl fr rl rr")
        values = [self._parse_int(item) for item in parts[1:]]
        if any(value is None or not -MAX_SPEED <= value <= MAX_SPEED for value in values):
            return CommResult("ERR", "ERR USAGE: W fl fr rl rr")
        self.wheels = tuple(int(value) for value in values)
        return self._motion_response("W")

    def _motion_response(self, head: str) -> CommResult:
        return CommResult(
            "OK",
            f"OK {head} mode={self.mode} armed={int(self.armed)} failsafe={int(self.failsafe)} "
            f"en=1 fl={self.wheels[0]} fr={self.wheels[1]} rl={self.wheels[2]} rr={self.wheels[3]}",
        )

    @staticmethod
    def _parse_int(value: str) -> int | None:
        try:
            return int(value)
        except ValueError:
            return None

    @staticmethod
    def _clip_wheels(values: tuple[int, int, int, int]) -> tuple[int, int, int, int]:
        return tuple(max(-MAX_SPEED, min(MAX_SPEED, int(value))) for value in values)
