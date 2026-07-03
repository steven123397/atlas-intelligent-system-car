from __future__ import annotations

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

    def open(self) -> None:
        print("[dry-run] open")

    def send_line(self, command: str) -> CommResult:
        self._wait_for_send_slot()
        text = command.strip()
        print(f"[dry-run] TX: {text}")
        self._last_send_time = time.monotonic()
        upper = text.upper()
        if upper == "MODE TEST":
            return CommResult("OK", "OK MODE mode=TEST armed=1 failsafe=0")
        if upper == "PING":
            return CommResult("OK", "OK PONG")
        if upper == "ST":
            return CommResult("OK", "OK ST default=500 step_limit=1000 fl=0 fr=0 rl=0 rr=0")
        if upper == "S":
            return CommResult("OK", "OK S")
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
