from __future__ import annotations

import glob
import os
from typing import List, Optional, Tuple

import cv2
import numpy as np


IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp"}


class FrameSource:
    def __init__(self, source: str, input_path: Optional[str] = None, camera_id: int = 0):
        self.source = source
        self.input_path = input_path
        self.camera_id = camera_id
        self.cap = None
        self.image_paths: List[str] = []
        self.image_index = 0
        self.single_frame = None
        self.single_used = False

        if source == "none":
            return
        if source == "camera":
            self.cap = cv2.VideoCapture(camera_id)
            return
        if source == "video":
            if not input_path:
                raise ValueError("--input is required for video source")
            self.cap = cv2.VideoCapture(input_path)
            return
        if source == "image":
            if not input_path:
                raise ValueError("--input is required for image source")
            if os.path.isdir(input_path):
                paths = []
                for ext in IMAGE_EXTS:
                    paths.extend(glob.glob(os.path.join(input_path, f"*{ext}")))
                    paths.extend(glob.glob(os.path.join(input_path, f"*{ext.upper()}")))
                self.image_paths = sorted(set(paths))
            else:
                self.single_frame = cv2.imread(input_path, cv2.IMREAD_COLOR)
                if self.single_frame is None:
                    raise ValueError(f"failed to read image: {input_path}")
            return
        raise ValueError(f"unsupported source: {source}")

    def read(self) -> Tuple[bool, Optional[np.ndarray]]:
        if self.source == "none":
            return False, None
        if self.source in {"camera", "video"}:
            if self.cap is None or not self.cap.isOpened():
                return False, None
            return self.cap.read()
        if self.source == "image":
            if self.single_frame is not None:
                if self.single_used:
                    return False, None
                self.single_used = True
                return True, self.single_frame.copy()
            if self.image_index >= len(self.image_paths):
                return False, None
            path = self.image_paths[self.image_index]
            self.image_index += 1
            frame = cv2.imread(path, cv2.IMREAD_COLOR)
            return frame is not None, frame
        return False, None

    def release(self) -> None:
        if self.cap is not None:
            self.cap.release()
