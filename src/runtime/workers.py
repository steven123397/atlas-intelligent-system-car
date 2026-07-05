from __future__ import annotations

import threading
from dataclasses import dataclass
from typing import Callable


@dataclass
class WorkerStatus:
    name: str
    running: bool = False
    error: str = ""

    @property
    def ok(self) -> bool:
        return not self.error


class RuntimeWorker:
    def __init__(self, name: str, target: Callable[[threading.Event], None]):
        self.name = name
        self._target = target
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self.status = WorkerStatus(name=name)

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self.status = WorkerStatus(name=self.name, running=True)
        self._thread = threading.Thread(target=self._run, name=self.name, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()

    def join(self, timeout: float | None = None) -> None:
        if self._thread is not None:
            self._thread.join(timeout=timeout)
        self.status.running = self._thread is not None and self._thread.is_alive()

    def _run(self) -> None:
        try:
            self._target(self._stop_event)
        except Exception as exc:
            self.status.error = f"{type(exc).__name__}: {exc}"
        finally:
            self.status.running = False
