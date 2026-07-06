from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterable, List, Sequence, Tuple

import cv2
import numpy as np


@dataclass
class Detection:
    label: str
    class_id: int
    score: float
    box: Tuple[int, int, int, int]


def load_labels(path: str | None, class_num: int) -> Dict[int, str]:
    labels: Dict[int, str] = {}
    if path:
        with open(path, "r", encoding="utf-8") as f:
            for idx, line in enumerate(f):
                name = line.strip()
                if name:
                    labels[idx] = name
    for idx in range(class_num):
        labels.setdefault(idx, str(idx))
    return labels


def letterbox(
    img: np.ndarray,
    new_shape: Tuple[int, int] = (640, 640),
    color: Tuple[int, int, int] = (114, 114, 114),
) -> Tuple[np.ndarray, Tuple[float, float], Tuple[float, float]]:
    shape = img.shape[:2]
    r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
    ratio = (r, r)
    new_unpad = (int(round(shape[1] * r)), int(round(shape[0] * r)))
    dw = new_shape[1] - new_unpad[0]
    dh = new_shape[0] - new_unpad[1]
    dw /= 2
    dh /= 2

    if shape[::-1] != new_unpad:
        img = cv2.resize(img, new_unpad, interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    img = cv2.copyMakeBorder(img, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return img, ratio, (dw, dh)


def preprocess_frame(
    frame: np.ndarray,
    input_shape: Tuple[int, int],
    dtype: np.dtype = np.float16,
) -> Tuple[np.ndarray, Tuple[Tuple[float, float], Tuple[float, float]]]:
    padded, ratio, pad = letterbox(frame, input_shape)
    img = padded[:, :, ::-1].transpose(2, 0, 1)
    img = np.ascontiguousarray(img, dtype=dtype) / 255.0
    return img, (ratio, pad)


def clip_boxes(boxes: np.ndarray, shape: Sequence[int]) -> np.ndarray:
    boxes[:, [0, 2]] = boxes[:, [0, 2]].clip(0, shape[1])
    boxes[:, [1, 3]] = boxes[:, [1, 3]].clip(0, shape[0])
    return boxes


def scale_coords(
    input_shape: Tuple[int, int],
    coords: np.ndarray,
    original_shape: Sequence[int],
    ratio_pad: Tuple[Tuple[float, float], Tuple[float, float]],
) -> np.ndarray:
    ratio, pad = ratio_pad
    gain = ratio[0]
    coords[:, [0, 2]] -= pad[0]
    coords[:, [1, 3]] -= pad[1]
    coords[:, :4] /= gain
    return clip_boxes(coords, original_shape)


def xywh2xyxy(x: np.ndarray) -> np.ndarray:
    y = np.zeros_like(x)
    y[:, 0] = x[:, 0] - x[:, 2] / 2
    y[:, 1] = x[:, 1] - x[:, 3] / 2
    y[:, 2] = x[:, 0] + x[:, 2] / 2
    y[:, 3] = x[:, 1] + x[:, 3] / 2
    return y


def box_iou(box: np.ndarray, boxes: np.ndarray) -> np.ndarray:
    x1 = np.maximum(box[0], boxes[:, 0])
    y1 = np.maximum(box[1], boxes[:, 1])
    x2 = np.minimum(box[2], boxes[:, 2])
    y2 = np.minimum(box[3], boxes[:, 3])
    inter = np.maximum(0, x2 - x1) * np.maximum(0, y2 - y1)
    area1 = max(0.0, (box[2] - box[0]) * (box[3] - box[1]))
    area2 = np.maximum(0, boxes[:, 2] - boxes[:, 0]) * np.maximum(0, boxes[:, 3] - boxes[:, 1])
    return inter / np.maximum(area1 + area2 - inter, 1e-6)


def nms_numpy(dets: np.ndarray, iou_thres: float) -> np.ndarray:
    if dets.size == 0:
        return dets
    keep = []
    order = dets[:, 4].argsort()[::-1]
    while order.size > 0:
        i = order[0]
        keep.append(i)
        if order.size == 1:
            break
        ious = box_iou(dets[i, :4], dets[order[1:], :4])
        order = order[1:][ious < iou_thres]
    return dets[keep]


def decode_yolov5_heads(
    outputs: Sequence[np.ndarray],
    input_shape: Tuple[int, int],
    class_num: int,
) -> np.ndarray:
    anchors = [
        [10, 13, 16, 30, 33, 23],
        [30, 61, 62, 45, 59, 119],
        [116, 90, 156, 198, 373, 326],
    ]
    anchor_grid = np.array(anchors, dtype=np.float32).reshape(3, 1, -1, 1, 1, 2)
    strides = [8, 16, 32]
    decoded = []
    for idx, output in enumerate(outputs):
        pred = output
        if pred.ndim != 5:
            continue
        _, _, h, w, _ = pred.shape
        xv, yv = np.meshgrid(np.arange(w), np.arange(h))
        grid = np.stack((xv, yv), 2).reshape((1, 1, h, w, 2)).astype(np.float32)
        y = 1.0 / (1.0 + np.exp(-pred.astype(np.float32)))
        y[..., 0:2] = (y[..., 0:2] * 2.0 - 0.5 + grid) * strides[idx]
        y[..., 2:4] = (y[..., 2:4] * 2.0) ** 2 * anchor_grid[idx]
        decoded.append(y.reshape(1, -1, 5 + class_num))
    if not decoded:
        return np.zeros((1, 0, 5 + class_num), dtype=np.float32)
    return np.concatenate(decoded, axis=1)


def _decoded_prediction(output: np.ndarray, class_num: int) -> np.ndarray | None:
    pred = output
    if pred.ndim == 2:
        pred = pred.reshape(1, pred.shape[0], pred.shape[1])
    if pred.ndim == 3 and pred.shape[1] == 5 + class_num and pred.shape[2] != 5 + class_num:
        pred = pred.transpose(0, 2, 1)
    if pred.ndim == 3 and pred.shape[-1] >= 6:
        return pred.astype(np.float32)
    return None


def normalize_prediction(outputs: Sequence[np.ndarray], class_num: int, input_shape: Tuple[int, int]) -> np.ndarray:
    for output in outputs:
        pred = _decoded_prediction(output, class_num)
        if pred is not None:
            return pred

    head_outputs = [output for output in outputs if output.ndim == 5]
    if len(head_outputs) >= 3:
        head_outputs = sorted(head_outputs, key=lambda output: output.shape[2], reverse=True)
        decoded = decode_yolov5_heads(head_outputs[:3], input_shape, class_num)
        if decoded.shape[1] > 0:
            return decoded
    return np.zeros((1, 0, 5 + class_num), dtype=np.float32)


def postprocess(
    outputs: Sequence[np.ndarray],
    original_shape: Sequence[int],
    ratio_pad: Tuple[Tuple[float, float], Tuple[float, float]],
    labels: Dict[int, str],
    class_num: int,
    input_shape: Tuple[int, int],
    conf_thres: float,
    iou_thres: float,
) -> List[Detection]:
    prediction = normalize_prediction(outputs, class_num, input_shape)
    if prediction.shape[1] == 0:
        return []

    pred = prediction[0]
    effective_class_num = max(1, min(class_num, pred.shape[-1] - 5))
    pred = pred[pred[:, 4] > conf_thres]
    if pred.size == 0:
        return []

    class_scores = pred[:, 5 : 5 + effective_class_num] * pred[:, 4:5]
    class_ids = class_scores.argmax(axis=1)
    scores = class_scores.max(axis=1)
    mask = scores > conf_thres
    if not np.any(mask):
        return []

    boxes = xywh2xyxy(pred[mask, :4])
    scores = scores[mask]
    class_ids = class_ids[mask]
    dets = np.concatenate([boxes, scores[:, None], class_ids[:, None]], axis=1)

    results = []
    for class_id in sorted(set(class_ids.tolist())):
        class_dets = dets[dets[:, 5] == class_id]
        results.append(nms_numpy(class_dets, iou_thres))
    if not results:
        return []

    merged = np.concatenate(results, axis=0)
    coords = scale_coords(input_shape, merged[:, :4].copy(), original_shape, ratio_pad)
    detections = []
    for row, box in zip(merged, coords):
        class_id = int(row[5])
        x1, y1, x2, y2 = [int(round(v)) for v in box]
        detections.append(
            Detection(
                label=labels.get(class_id, str(class_id)),
                class_id=class_id,
                score=float(row[4]),
                box=(x1, y1, x2, y2),
            )
        )
    detections.sort(key=lambda item: item.score, reverse=True)
    return detections


def draw_detections(frame: np.ndarray, detections: Iterable[Detection]) -> np.ndarray:
    out = frame.copy()
    for det in detections:
        x1, y1, x2, y2 = det.box
        cv2.rectangle(out, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(
            out,
            f"{det.label} {det.score:.2f}",
            (max(0, x1), max(16, y1 - 4)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 0, 255),
            1,
            cv2.LINE_AA,
        )
    return out
