from __future__ import annotations

import unittest
from dataclasses import dataclass

import numpy as np

from src.vision.obstacle import BLOCKED, CLEAR, CRITICAL, LEFT, ObstacleRecognizer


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


class ObstacleRecognizerTests(unittest.TestCase):
    def test_no_detection_returns_clear(self) -> None:
        state = ObstacleRecognizer(labels=["obstacle"]).update(frame(), [])

        self.assertFalse(state.present)
        self.assertEqual(state.threat_level, CLEAR)

    def test_ignores_non_obstacle_label_and_low_confidence(self) -> None:
        recognizer = ObstacleRecognizer(labels=["obstacle"], min_confidence=0.5)
        state = recognizer.update(
            frame(),
            [
                det("traffic_light", 0.9, (280, 260, 360, 370)),
                det("obstacle", 0.2, (280, 260, 360, 370)),
            ],
        )

        self.assertFalse(state.present)
        self.assertEqual(state.threat_level, CLEAR)

    def test_center_mid_obstacle_is_blocked(self) -> None:
        state = ObstacleRecognizer(labels=["obstacle"]).update(
            frame(),
            [det("obstacle", 0.8, (280, 250, 360, 360))],
        )

        self.assertTrue(state.present)
        self.assertEqual(state.threat_level, BLOCKED)
        self.assertEqual(state.distance_level, "MID")

    def test_too_close_bottom_obstacle_is_critical(self) -> None:
        state = ObstacleRecognizer(labels=["obstacle"]).update(
            frame(),
            [det("obstacle", 0.8, (250, 220, 390, 400))],
        )

        self.assertTrue(state.present)
        self.assertEqual(state.threat_level, CRITICAL)

    def test_left_obstacle_reports_side(self) -> None:
        state = ObstacleRecognizer(labels=["cone"]).update(
            frame(),
            [det("cone", 0.8, (100, 250, 200, 360))],
        )

        self.assertTrue(state.present)
        self.assertEqual(state.side, LEFT)


if __name__ == "__main__":
    unittest.main()
