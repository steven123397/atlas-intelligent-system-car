from __future__ import annotations

import unittest
from dataclasses import dataclass

import numpy as np

from src.vision.follow_car import FAR, MID, NEAR, TOO_CLOSE, FollowCarRecognizer


@dataclass(frozen=True)
class FakeDetection:
    label: str
    class_id: int
    score: float
    box: tuple[int, int, int, int]


def frame() -> np.ndarray:
    return np.zeros((480, 640, 3), dtype=np.uint8)


def det(label: str, score: float, box: tuple[int, int, int, int]) -> FakeDetection:
    return FakeDetection(label=label, class_id=0, score=score, box=box)


class FollowCarRecognizerTests(unittest.TestCase):
    def test_no_detection_returns_not_present(self) -> None:
        state = FollowCarRecognizer(lead_labels=["lead_car"]).update(frame(), [])

        self.assertFalse(state.present)
        self.assertEqual(state.distance_level, "UNKNOWN")

    def test_ignores_non_lead_label_and_low_confidence(self) -> None:
        recognizer = FollowCarRecognizer(lead_labels=["lead_car"], min_confidence=0.5)
        state = recognizer.update(
            frame(),
            [
                det("obstacle", 0.9, (280, 260, 360, 340)),
                det("lead_car", 0.2, (280, 260, 360, 340)),
            ],
        )

        self.assertFalse(state.present)

    def test_single_lead_car_outputs_offset_and_distance(self) -> None:
        state = FollowCarRecognizer(lead_labels=["lead_car"]).update(
            frame(),
            [det("lead_car", 0.8, (280, 260, 360, 340))],
        )

        self.assertTrue(state.present)
        self.assertEqual(state.label, "lead_car")
        self.assertAlmostEqual(state.center_offset or 0.0, 0.0, delta=0.01)
        self.assertEqual(state.distance_level, MID)
        self.assertGreater(state.bottom_ratio, 0.30)

    def test_too_close_is_immediate(self) -> None:
        recognizer = FollowCarRecognizer(lead_labels=["lead_car"], distance_hold_frames=5)
        self.assertEqual(
            recognizer.update(frame(), [det("lead_car", 0.8, (280, 260, 360, 340))]).distance_level,
            MID,
        )
        state = recognizer.update(frame(), [det("lead_car", 0.8, (210, 120, 430, 420))])

        self.assertEqual(state.distance_level, TOO_CLOSE)

    def test_short_loss_holds_previous_target(self) -> None:
        recognizer = FollowCarRecognizer(lead_labels=["lead_car"], hold_frames=2)
        recognizer.update(frame(), [det("lead_car", 0.8, (280, 260, 360, 340))])
        state = recognizer.update(frame(), [])

        self.assertTrue(state.present)
        self.assertEqual(state.lost_frames, 1)

    def test_long_loss_exits_follow(self) -> None:
        recognizer = FollowCarRecognizer(lead_labels=["lead_car"], hold_frames=1, lost_timeout_frames=2)
        recognizer.update(frame(), [det("lead_car", 0.8, (280, 260, 360, 340))])
        recognizer.update(frame(), [])
        state = recognizer.update(frame(), [])

        self.assertFalse(state.present)
        self.assertEqual(state.lost_frames, 2)

    def test_distance_levels(self) -> None:
        recognizer = FollowCarRecognizer(lead_labels=["lead_car"], distance_hold_frames=1)
        self.assertEqual(
            recognizer.update(frame(), [det("lead_car", 0.8, (300, 300, 340, 340))]).distance_level,
            FAR,
        )
        self.assertEqual(
            recognizer.update(frame(), [det("lead_car", 0.8, (270, 230, 370, 390))]).distance_level,
            NEAR,
        )


if __name__ == "__main__":
    unittest.main()
