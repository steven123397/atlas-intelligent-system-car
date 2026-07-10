from __future__ import annotations

import os
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent))

from src.vision.lane_detector import LaneDetector, LaneDetectorConfig
from src.vision.overlay import draw_lane_overlay, draw_control_overlay


OUT_DIR = Path(__file__).parent / "lane_debug_out"
OUT_DIR.mkdir(exist_ok=True)


def make_straight_frame(w: int = 640, h: int = 480) -> np.ndarray:
    """生成带有轻微透视收敛的直线赛道图，模拟你截图里的直道。"""
    frame = np.full((h, w, 3), 90, dtype=np.uint8)  # 深灰路面
    # 近端（底部）两条白线位置
    left_near = 145
    right_near = 505
    # 远端（顶部 ROI 内）略窄
    left_far = 210
    right_far = 430
    # ROI 顶部约在 0.52*h 处
    y_top = int(h * 0.52)
    y_bot = int(h * 0.98)
    thickness = 14
    cv2.line(frame, (left_near, y_bot), (left_far, y_top), (255, 255, 255), thickness)
    cv2.line(frame, (right_near, y_bot), (right_far, y_top), (255, 255, 255), thickness)
    # 加一些路面噪点
    noise = np.random.randint(0, 25, (h, w, 3), dtype=np.uint8)
    frame = cv2.add(frame, noise)
    return frame


def run_on_image(frame: np.ndarray, name: str) -> None:
    detector = LaneDetector(config=LaneDetectorConfig())
    offset = detector.detect(frame)
    debug = detector.last_debug

    h, w = frame.shape[:2]
    overlay = draw_lane_overlay(
        frame,
        lane_offset=offset,
        lane_valid=debug.valid if debug else False,
        center_x=debug.center_x if debug else None,
        left_x=debug.left_x if debug else None,
        right_x=debug.right_x if debug else None,
        line_type=debug.line_type if debug else "unknown",
        confidence=debug.confidence if debug else 0.0,
        lane_width=debug.lane_width if debug else None,
        reason=debug.reason if debug else "",
        rejected_votes=debug.rejected_votes if debug else 0,
        left_curve=debug.left_curve if debug else None,
        right_curve=debug.right_curve if debug else None,
        center_curve=debug.center_curve if debug else None,
        control_point=(debug.control_x, debug.control_y) if debug and debug.control_x is not None else None,
    )
    cv2.imwrite(str(OUT_DIR / f"{name}_overlay.png"), overlay)

    masks = detector.draw_masks_debug(frame)
    cv2.imwrite(str(OUT_DIR / f"{name}_masks.png"), masks)

    # 独立的 band 调试图
    band_viz = np.zeros_like(frame)
    if debug:
        for band in debug.bands:
            y = debug.roi_y0 + band.y
            cv2.line(band_viz, (0, y), (w - 1, y), (40, 40, 40), 1)
            for comp in band.components:
                x = int(round(comp.center))
                half = max(2, comp.width // 2)
                cv2.line(band_viz, (max(0, x - half), y), (min(w - 1, x + half), y), (180, 0, 180), 2)
                cv2.circle(band_viz, (x, y), 3, (180, 0, 180), -1)
            if band.center_x is not None:
                cv2.circle(band_viz, (int(round(band.center_x)), y), 5, (0, 255, 255), -1)
            if band.left_x is not None and band.right_x is not None:
                cv2.circle(band_viz, (int(round(band.left_x)), y), 4, (255, 0, 0), -1)
                cv2.circle(band_viz, (int(round(band.right_x)), y), 4, (0, 0, 255), -1)
    cv2.imwrite(str(OUT_DIR / f"{name}_bands.png"), band_viz)

    print(f"[{name}] offset={offset}, valid={debug.valid if debug else False}, type={debug.line_type if debug else 'N/A'}, reason={debug.reason if debug else 'N/A'}")
    if debug:
        print(f"  center_x={debug.center_x:.1f}, left_x={debug.left_x}, right_x={debug.right_x}, lane_width={debug.lane_width}")
        dual = sum(1 for b in debug.bands if b.line_type == "dual")
        left = sum(1 for b in debug.bands if b.line_type == "left_only")
        right = sum(1 for b in debug.bands if b.line_type == "right_only")
        print(f"  bands: dual={dual} left={left} right={right} rejected={debug.rejected_votes}")


def main() -> None:
    # 1) 先用合成直线图跑，复现问题
    straight = make_straight_frame()
    run_on_image(straight, "synthetic_straight")

    # 2) 如果用户把真实截图放到 tests/images/ 下，也一起跑
    img_dir = Path(__file__).parent / "images"
    if img_dir.exists():
        for img_path in sorted(img_dir.glob("*")):
            if img_path.suffix.lower() in (".png", ".jpg", ".jpeg", ".webp", ".bmp"):
                frame = cv2.imread(str(img_path))
                if frame is not None:
                    run_on_image(frame, img_path.stem)
                else:
                    print(f"无法读取 {img_path}")

    print(f"\n结果图已保存到: {OUT_DIR}")


if __name__ == "__main__":
    main()
