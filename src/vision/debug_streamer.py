from __future__ import annotations

import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional

import cv2
import numpy as np


class DebugStreamer:
    def __init__(self, port: int = 8080, quality: int = 60, fps_target: float = 15.0):
        self.port = int(port)
        self.quality = int(quality)
        self.fps_target = float(fps_target)
        self._frame: Optional[np.ndarray] = None
        self._lock = threading.Lock()
        self._server: Optional[ThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._frame_count = 0
        self._last_send = 0.0

    def update(self, frame: np.ndarray) -> None:
        with self._lock:
            self._frame = frame.copy()
            self._frame_count += 1

    def _get_latest(self) -> Optional[np.ndarray]:
        with self._lock:
            return None if self._frame is None else self._frame.copy()

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass

            def do_GET(self):
                if self.path in ("/", "/stream", "/stream.mjpg"):
                    self.send_response(200)
                    self.send_header("Age", 0)
                    self.send_header("Cache-Control", "no-cache, private")
                    self.send_header("Pragma", "no-cache")
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()
                    try:
                        while not outer._stop_event.is_set():
                            frame = outer._get_latest()
                            if frame is None:
                                time.sleep(0.05)
                                continue
                            now = time.time()
                            interval = 1.0 / outer.fps_target
                            delta = now - outer._last_send
                            if delta < interval:
                                time.sleep(interval - delta)
                                continue
                            outer._last_send = now
                            ok, buf = cv2.imencode(
                                ".jpg",
                                frame,
                                [int(cv2.IMWRITE_JPEG_QUALITY), outer.quality],
                            )
                            if not ok:
                                continue
                            data = buf.tobytes()
                            self.wfile.write(b"--frame\r\n")
                            self.send_header("Content-Type", "image/jpeg")
                            self.send_header("Content-Length", str(len(data)))
                            self.end_headers()
                            self.wfile.write(data)
                            self.wfile.write(b"\r\n")
                    except (BrokenPipeError, ConnectionResetError):
                        pass
                else:
                    self.send_response(404)
                    self.end_headers()
                    self.wfile.write(b"not found")

        self._server = ThreadingHTTPServer(("0.0.0.0", self.port), Handler)
        self._thread = threading.Thread(target=self._serve, daemon=True)
        self._thread.start()

    def _serve(self) -> None:
        try:
            if self._server is not None:
                self._server.serve_forever()
        except Exception:
            pass

    def stop(self) -> None:
        self._stop_event.set()
        if self._server is not None:
            try:
                self._server.shutdown()
            except Exception:
                pass
            self._server = None
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    @property
    def url(self) -> str:
        return f"http://<device-ip>:{self.port}/stream"
