from __future__ import annotations

import queue
from typing import Generic, TypeVar


T = TypeVar("T")


class LatestQueue(Generic[T]):
    def __init__(self, maxsize: int = 1):
        self._queue: queue.Queue[T] = queue.Queue(maxsize=max(1, maxsize))

    def put_latest(self, item: T) -> None:
        while self._queue.full():
            try:
                self._queue.get_nowait()
            except queue.Empty:
                break
        self._queue.put_nowait(item)

    def get(self, timeout: float | None = None) -> T:
        if timeout is None:
            return self._queue.get()
        return self._queue.get(timeout=timeout)

    def get_nowait(self) -> T:
        return self._queue.get_nowait()

    def clear(self) -> None:
        while True:
            try:
                self._queue.get_nowait()
            except queue.Empty:
                return

    def qsize(self) -> int:
        return self._queue.qsize()
