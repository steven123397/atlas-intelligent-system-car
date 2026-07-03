from __future__ import annotations

from typing import Optional

import cv2
import numpy as np


class LaneDetector:
    def __init__(self, min_pixels: int = 80):
        self.min_pixels = min_pixels

    def detect(self, frame: np.ndarray) -> Optional[float]:
        h, w = frame.shape[:2]
        roi = frame[int(h * 0.55) : h, :]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        _, binary = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        ys, xs = np.nonzero(binary)
        if xs.size < self.min_pixels:
            return None
        center = float(np.mean(xs))
        offset = (center - (w / 2.0)) / (w / 2.0)
        return float(np.clip(offset, -1.0, 1.0))
