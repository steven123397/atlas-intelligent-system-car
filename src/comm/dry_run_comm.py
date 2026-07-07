from __future__ import annotations

import threading
import time
from dataclasses import dataclass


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
        self._io_lock = threading.Lock()

    def open(self) -> None:
        print("[dry-run] open")

    def send_line(self, command: str) -> CommResult:
        with self._io_lock:
            return self._send_line_locked(command)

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
        if upper == "ST":
            return CommResult(
                "OK",
                "OK ST ver=1 "
                f"mode={self.mode} armed={int(self.armed)} failsafe={int(self.failsafe)} "
                f"default={self.default_speed} timeout=500 max=1000 step_limit=1000 "
                "step_hz=4000 en=1 fl=0 fr=0 rl=0 rr=0",
            )
        if head == "SPD":
            if len(parts) > 1:
                try:
                    self.default_speed = max(0, min(1000, int(parts[1])))
                except ValueError:
                    return CommResult("ERR", f"ERR SPD value={parts[1]}")
            return CommResult("OK", f"OK SPD default={self.default_speed}")
        if upper == "S":
            self._stop()
            return CommResult("OK", "OK S")
        if head in {"F", "B", "SL", "SR", "T", "V", "W"} and not self._motion_allowed():
            return CommResult(
                "ERR",
                f"ERR LOCKED cmd={head} mode={self.mode} armed={int(self.armed)} failsafe={int(self.failsafe)}",
            )
        return CommResult("OK", f"OK {text}")

    def close(self) -> None:
        print("[dry-run] close")

    def _wait_for_send_slot(self) -> None:
        if self._last_send_time <= 0:
            return
        elapsed = time.monotonic() - self._last_send_time
        remaining = self.min_send_interval - elapsed
        if remaining > 0:
            time.sleep(remaining)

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
        return None
