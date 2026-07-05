from __future__ import annotations

import os
from typing import Dict, List, Tuple

import numpy as np

from .yolo_postprocess import Detection, load_labels, postprocess, preprocess_frame


class YoloDetector:
    def __init__(
        self,
        model_path: str | None,
        labels_path: str | None,
        class_num: int,
        input_shape: Tuple[int, int] = (640, 640),
        conf_thres: float = 0.25,
        iou_thres: float = 0.5,
        device_id: int = 0,
        no_detector_ok: bool = False,
    ):
        self.model_path = model_path
        self.class_num = class_num
        self.input_shape = input_shape
        self.conf_thres = conf_thres
        self.iou_thres = iou_thres
        if labels_path and os.path.exists(labels_path):
            self.labels: Dict[int, str] = load_labels(labels_path, class_num)
        elif labels_path and not no_detector_ok:
            raise FileNotFoundError(labels_path)
        else:
            self.labels = load_labels(None, class_num)
        self.enabled = False
        self.acl_resource = None
        self.model = None

        if not model_path:
            if no_detector_ok:
                return
            raise ValueError("--model is required unless --no-detector-ok is set")
        if not os.path.exists(model_path):
            if no_detector_ok:
                return
            raise FileNotFoundError(model_path)

        from src.ascend.acl_model import Model
        from src.ascend.acl_resource import AclResource

        self.acl_resource = AclResource(device_id=device_id)
        self.acl_resource.init()
        self.model = Model(self.acl_resource, model_path)
        self.enabled = True

    def detect(self, frame: np.ndarray) -> List[Detection]:
        if not self.enabled or self.model is None:
            return []

        img, ratio_pad = preprocess_frame(frame, self.input_shape, dtype=np.float16)
        outputs = self.model.execute([img])
        if outputs is None:
            return []
        return postprocess(
            outputs=outputs,
            original_shape=frame.shape,
            ratio_pad=ratio_pad,
            labels=self.labels,
            class_num=self.class_num,
            input_shape=self.input_shape,
            conf_thres=self.conf_thres,
            iou_thres=self.iou_thres,
        )

    def close(self) -> None:
        if self.model is not None:
            release = getattr(self.model, "release", None)
            if callable(release):
                release()
            self.model = None
        if self.acl_resource is not None:
            release = getattr(self.acl_resource, "release", None)
            if callable(release):
                release()
            self.acl_resource = None
