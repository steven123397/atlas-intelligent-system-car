from __future__ import annotations

import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from lane_benchmark_algorithms import (
    ComponentRansacTracker,
    DynamicPathTracker,
    DynamicScanTracker,
    EightNeighborTracker,
    white_line_mask,
)


def track_frame(
    left: list[tuple[int, int]] | None = None,
    right: list[tuple[int, int]] | None = None,
    noise: bool = False,
) -> np.ndarray:
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    if left is None:
        left = [(145, 479), (180, 320), (220, 190)]
    if right is None:
        right = [(510, 479), (470, 320), (420, 190)]
    if left:
        cv2.polylines(frame, [np.asarray(left, dtype=np.int32)], False, (255, 255, 255), 13)
    if right:
        cv2.polylines(frame, [np.asarray(right, dtype=np.int32)], False, (255, 255, 255), 13)
    if noise:
        cv2.rectangle(frame, (300, 250), (355, 275), (255, 255, 255), -1)
        cv2.circle(frame, (80, 300), 10, (255, 255, 255), -1)
    return frame


class TraditionalBenchmarkAlgorithmTests(unittest.TestCase):
    def test_white_mask_keeps_lane_paint_and_crops_far_background(self) -> None:
        mask, _, _ = white_line_mask(track_frame(), DynamicScanTracker().cfg)
        self.assertGreater(np.count_nonzero(mask), 100)
        self.assertEqual(int(np.count_nonzero(mask[:150])), 0)

    def test_all_new_trackers_find_straight_dual_boundary(self) -> None:
        frame = track_frame()
        for tracker_type in (DynamicScanTracker, EightNeighborTracker, ComponentRansacTracker, DynamicPathTracker):
            with self.subTest(tracker=tracker_type.__name__):
                estimate = tracker_type().process(frame)
                self.assertEqual(estimate.mode, "DUAL", estimate.reason)
                self.assertIsNotNone(estimate.center)
                self.assertIsNotNone(estimate.control_point)
                self.assertLess(abs(estimate.offset or 0.0), 0.12)

    def test_curve_produces_a_turn_action(self) -> None:
        frame = track_frame(
            left=[(120, 479), (170, 390), (310, 275), (340, 190)],
            right=[(490, 479), (510, 390), (550, 275), (555, 190)],
        )
        estimate = DynamicScanTracker().process(frame)
        self.assertTrue(estimate.valid, estimate.reason)
        self.assertNotEqual(estimate.action, "STRAIGHT")

    def test_single_line_is_short_term_prediction_then_lost(self) -> None:
        tracker = DynamicScanTracker()
        tracker.process(track_frame())
        single = track_frame(right=[])
        self.assertEqual(tracker.process(single).mode, "PREDICT")
        for _ in range(tracker.cfg.max_prediction_frames + 1):
            estimate = tracker.process(np.zeros_like(single))
        self.assertEqual(estimate.mode, "LOST")
        self.assertEqual(estimate.action, "LOST_STOP")

    def test_noise_does_not_swap_left_and_right(self) -> None:
        estimate = ComponentRansacTracker().process(track_frame(noise=True))
        self.assertTrue(estimate.valid, estimate.reason)
        self.assertIsNotNone(estimate.left)
        self.assertIsNotNone(estimate.right)
        control_y = int(round(estimate.control_point[1]))
        left_x = np.interp(control_y, estimate.left[:, 1], estimate.left[:, 0])
        right_x = np.interp(control_y, estimate.right[:, 1], estimate.right[:, 0])
        self.assertLess(left_x, right_x)


if __name__ == "__main__":
    unittest.main()
