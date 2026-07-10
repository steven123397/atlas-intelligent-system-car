from __future__ import annotations

import os
import re

try:
    import fcntl
except ImportError:  # pragma: no cover - Windows does not open the live serial port
    fcntl = None


class SerialLeaseError(RuntimeError):
    pass


class SerialLease:
    """Process-wide ownership guard for one physical serial device."""

    def __init__(self, device: str, lock_dir: str = "/tmp"):
        safe_name = re.sub(r"[^A-Za-z0-9_.-]+", "_", device).strip("_") or "serial"
        self.path = os.path.join(lock_dir, f"smartcar-{safe_name}.lock")
        self.fd: int | None = None

    def acquire(self) -> None:
        if self.fd is not None:
            return
        if fcntl is None:
            raise SerialLeaseError("serial lease requires Linux fcntl")

        fd = os.open(self.path, os.O_RDWR | os.O_CREAT, 0o644)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            owner = os.read(fd, 64).decode("ascii", errors="replace").strip()
            os.close(fd)
            suffix = f" (owner pid {owner})" if owner else ""
            raise SerialLeaseError(f"serial device is controlled by another process{suffix}") from exc

        os.ftruncate(fd, 0)
        os.write(fd, str(os.getpid()).encode("ascii"))
        os.fsync(fd)
        self.fd = fd

    def release(self) -> None:
        fd = self.fd
        self.fd = None
        if fd is None:
            return
        if fcntl is not None:
            fcntl.flock(fd, fcntl.LOCK_UN)
        os.close(fd)

