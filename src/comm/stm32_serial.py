from __future__ import annotations

import os
import select
import threading
import time
from dataclasses import dataclass

from .serial_lease import SerialLease

try:
    import termios
except ImportError:  # pragma: no cover - Windows local dry-run support
    termios = None


@dataclass
class SerialResult:
    status: str
    line: str = ""

    @property
    def ok(self) -> bool:
        return self.status == "OK"


class Stm32Serial:
    def __init__(
        self,
        device: str = "/dev/ttyAMA0",
        baudrate: int = 115200,
        read_timeout: float = 0.1,
        min_send_interval: float = 0.05,
    ):
        self.device = device
        self.baudrate = baudrate
        self.read_timeout = read_timeout
        self.min_send_interval = max(0.0, min_send_interval)
        self.fd: int | None = None
        self._rx_buffer = bytearray()
        self._last_send_time = 0.0
        self._io_lock = threading.Lock()
        self._lease = SerialLease(device)

    def open(self) -> None:
        if termios is None:
            raise RuntimeError("termios is unavailable; Stm32Serial must run on Atlas/Linux")
        self._lease.acquire()
        try:
            self.fd = os.open(self.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            attrs = termios.tcgetattr(self.fd)
            baud = self._baud_constant(self.baudrate)
            attrs[0] = 0
            attrs[1] = 0
            attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
            attrs[3] = 0
            attrs[4] = baud
            attrs[5] = baud
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except Exception:
            if self.fd is not None:
                os.close(self.fd)
                self.fd = None
            self._lease.release()
            raise

    def send_line(self, command: str) -> SerialResult:
        with self._io_lock:
            return self._send_line_locked(self._normalize_command(command))

    def _send_line_locked(self, command: str) -> SerialResult:
        if self.fd is None:
            raise RuntimeError("serial port is not open")
        self._wait_for_send_slot()
        line = command.strip().encode("ascii") + b"\n"
        os.write(self.fd, line)
        self._last_send_time = time.monotonic()
        response = self._readline(self.read_timeout)
        if response is None:
            return SerialResult("timeout", "")
        text = response.decode("ascii", errors="replace").strip()
        if text.startswith("OK"):
            return SerialResult("OK", text)
        if text.startswith("ERR"):
            return SerialResult("ERR", text)
        return SerialResult("UNKNOWN", text)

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

    def _wait_for_send_slot(self) -> None:
        if self._last_send_time <= 0:
            return
        elapsed = time.monotonic() - self._last_send_time
        remaining = self.min_send_interval - elapsed
        if remaining > 0:
            time.sleep(remaining)

    def close(self) -> None:
        try:
            if self.fd is not None:
                try:
                    os.close(self.fd)
                finally:
                    self.fd = None
        finally:
            self._lease.release()

    def _readline(self, timeout: float) -> bytes | None:
        if self.fd is None:
            return None
        deadline = time.time() + timeout
        while time.time() < deadline:
            wait = max(0.0, deadline - time.time())
            readable, _, _ = select.select([self.fd], [], [], wait)
            if not readable:
                continue
            chunk = os.read(self.fd, 256)
            if not chunk:
                continue
            self._rx_buffer.extend(chunk)
            for sep in (b"\n", b"\r"):
                if sep in self._rx_buffer:
                    idx = self._rx_buffer.index(sep)
                    line = bytes(self._rx_buffer[:idx])
                    del self._rx_buffer[: idx + 1]
                    if line:
                        return line
        return None

    @staticmethod
    def _baud_constant(baudrate: int) -> int:
        if termios is None:
            raise RuntimeError("termios is unavailable; Stm32Serial must run on Atlas/Linux")
        baud_map = {
            9600: termios.B9600,
            19200: termios.B19200,
            38400: termios.B38400,
            57600: termios.B57600,
            115200: termios.B115200,
        }
        if baudrate not in baud_map:
            raise ValueError(f"unsupported baudrate: {baudrate}")
        return baud_map[baudrate]
