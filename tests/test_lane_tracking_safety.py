import time
import unittest

import cv2
import numpy as np

from src.control.state import DetectionSnapshot, FramePacket
from src.control.state_estimator import StateEstimator, StateEstimatorConfig
from src.control.tracking_controller import TrackingController
from src.vision.lane_detector import LaneDetector


def make_double_lane_frame() -> np.ndarray:
    frame = np.full((480, 640, 3), 220, dtype=np.uint8)
    cv2.rectangle(frame, (0, 200), (639, 479), (20, 20, 20), -1)
    cv2.line(frame, (160, 220), (170, 470), (245, 245, 245), 8)
    cv2.line(frame, (470, 220), (480, 470), (245, 245, 245), 8)
    return frame


class TrackingControllerSafetyTest(unittest.TestCase):
    def test_traffic_state_caps_vector_speed(self) -> None:
        cases = {
            "GREEN": "V 340 0 0",
            "YELLOW": "V 300 0 0",
            "UNKNOWN": "V 250 0 0",
        }
        for traffic, expected in cases.items():
            with self.subTest(traffic=traffic):
                controller = TrackingController()
                motion = controller.update(
                    line_valid=True,
                    line_center_x=None,
                    image_width=640,
                    line_error=0.0,
                    traffic_state=traffic,
                    lane_confidence=1.0,
                    lane_mode="DOUBLE",
                    now=100.0,
                )
                self.assertEqual(motion.command, expected)


class StateEstimatorSafetyTest(unittest.TestCase):
    def test_coast_offset_counts_toward_line_lost_timeout(self) -> None:
        estimator = StateEstimator(StateEstimatorConfig(line_lost_timeout_ms=1))
        frame = FramePacket.create(frame_id=1, source="test", image=None)
        detection = DetectionSnapshot()

        first = estimator.update(
            frame=frame,
            detection=detection,
            traffic_light="GREEN",
            lane_offset=0.05,
            image_width=640,
            lane_detected=False,
            lane_confidence=0.25,
            lane_mode="COAST",
        )
        self.assertTrue(first.lane_valid)
        self.assertFalse(first.lane_detected)
        self.assertFalse(first.line_lost_timed_out)

        time.sleep(0.005)
        second = estimator.update(
            frame=frame,
            detection=detection,
            traffic_light="GREEN",
            lane_offset=0.05,
            image_width=640,
            lane_detected=False,
            lane_confidence=0.25,
            lane_mode="COAST",
        )
        self.assertTrue(second.lane_valid)
        self.assertFalse(second.lane_detected)
        self.assertTrue(second.line_lost_timed_out)

        recovered = estimator.update(
            frame=frame,
            detection=detection,
            traffic_light="GREEN",
            lane_offset=0.02,
            image_width=640,
            lane_detected=True,
            lane_confidence=1.0,
            lane_mode="DOUBLE",
        )
        self.assertTrue(recovered.lane_detected)
        self.assertFalse(recovered.line_lost_timed_out)
        self.assertEqual(recovered.line_lost_ms, 0)


class LaneDetectorSafetyTest(unittest.TestCase):
    def test_lost_frames_clear_stale_lane_history(self) -> None:
        detector = LaneDetector()
        detected = detector.detect_state(make_double_lane_frame())
        self.assertTrue(detected.valid)
        self.assertEqual(detected.mode, "DOUBLE")
        self.assertIsNotNone(detector.last_center_x)
        self.assertIsNotNone(detector.last_left_x)
        self.assertIsNotNone(detector.last_right_x)

        blank = np.full((480, 640, 3), 220, dtype=np.uint8)
        modes = []
        for _ in range(detector.config.coast_frames + detector.config.lost_history_reset_frames):
            modes.append(detector.detect_state(blank).mode)

        self.assertEqual(modes[: detector.config.coast_frames], ["COAST"] * detector.config.coast_frames)
        self.assertIn("LOST", modes[detector.config.coast_frames :])
        self.assertIsNone(detector.last_center_x)
        self.assertIsNone(detector.last_left_x)
        self.assertIsNone(detector.last_right_x)
        self.assertEqual(detector.last_identity, "UNKNOWN")


if __name__ == "__main__":
    unittest.main()
