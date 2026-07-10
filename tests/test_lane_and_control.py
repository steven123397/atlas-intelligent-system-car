from __future__ import annotations

import unittest

import cv2
import numpy as np

from src.control.tracking_controller import GREEN, UNKNOWN, YELLOW, TrackingConfig, TrackingController
from src.control.decision import DecisionEngine, ObstacleControlConfig
from src.control.state import PerceptionState
from src.vision.lane_detector import LaneDetector
from src.vision.obstacle import ObstacleRecognizer
from src.vision.yolo_postprocess import Detection
from src.main import DEFAULT_CONFIG, make_lane_detector


def lane_frame(*line_x: int) -> np.ndarray:
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    for x in line_x:
        cv2.line(frame, (x, 250), (x, 479), (255, 255, 255), 10)
    return frame


def curved_lane_frame(left_points: list[tuple[int, int]], right_points: list[tuple[int, int]]) -> np.ndarray:
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.polylines(frame, [np.array(left_points, dtype=np.int32)], False, (255, 255, 255), 10)
    cv2.polylines(frame, [np.array(right_points, dtype=np.int32)], False, (255, 255, 255), 10)
    return frame


class LaneDetectorTests(unittest.TestCase):
    def test_dual_lines_produce_lane_curves(self) -> None:
        detector = LaneDetector()
        offset = detector.detect(
            curved_lane_frame(
                [(220, 250), (235, 330), (260, 479)],
                [(530, 250), (550, 330), (590, 479)],
            )
        )

        self.assertIsNotNone(offset)
        self.assertIsNotNone(detector.last_debug)
        self.assertTrue(detector.last_debug.left_curve.valid)
        self.assertTrue(detector.last_debug.right_curve.valid)
        self.assertTrue(detector.last_debug.center_curve.valid)
        self.assertIsNotNone(detector.last_debug.control_x)
        self.assertGreater(detector.last_debug.control_y or 0, 400)

    def test_right_curve_keeps_direction_when_only_left_line_remains(self) -> None:
        detector = LaneDetector()
        dual_offset = detector.detect(lane_frame(230, 550))
        single_offset = detector.detect(lane_frame(230))

        self.assertIsNotNone(dual_offset)
        self.assertIsNotNone(single_offset)
        self.assertGreater(dual_offset, 0.0)
        self.assertGreater(single_offset, 0.0)
        self.assertEqual(detector.line_type, "left_only")

    def test_left_curve_keeps_direction_when_only_right_line_remains(self) -> None:
        detector = LaneDetector()
        dual_offset = detector.detect(lane_frame(60, 380))
        single_offset = detector.detect(lane_frame(380))

        self.assertIsNotNone(dual_offset)
        self.assertIsNotNone(single_offset)
        self.assertLess(dual_offset, 0.0)
        self.assertLess(single_offset, 0.0)
        self.assertEqual(detector.line_type, "right_only")

    def test_single_line_uses_learned_lane_width(self) -> None:
        detector = LaneDetector()
        detector.detect(lane_frame(230, 550))
        detector.detect(lane_frame(230))

        self.assertIsNotNone(detector.last_debug)
        self.assertAlmostEqual(detector.last_debug.center_x, 390.0, delta=1.0)
        self.assertAlmostEqual(detector.last_debug.lane_width_history, 320.0, delta=1.0)

    def test_single_line_identity_jump_becomes_unreliable(self) -> None:
        detector = LaneDetector()
        detector.detect(lane_frame(230, 550))
        detector.detect(lane_frame(230))
        jumped = detector.detect(lane_frame(520))

        self.assertIsNone(jumped)
        self.assertIsNotNone(detector.last_debug)
        self.assertEqual(detector.last_debug.line_type, "unreliable")
        self.assertIn(detector.last_debug.reason, {"near_center_out_of_bounds", "unstable_center_votes"})

    def test_sudden_dual_boundary_replacement_degrades_to_single_line_after_history(self) -> None:
        detector = LaneDetector()
        self.assertIsNotNone(detector.detect(lane_frame(180, 500)))
        self.assertIsNotNone(detector.detect(lane_frame(0, 300)))
        self.assertIn(detector.line_type, {"left_only", "right_only"})

    def test_legacy_lane_config_is_constructed_from_runtime_config(self) -> None:
        cfg = {**DEFAULT_CONFIG, "lane": {**DEFAULT_CONFIG["lane"], "roi_top_ratio": 0.60}}
        detector = make_lane_detector(cfg)
        self.assertAlmostEqual(detector.config.roi_top_ratio, 0.60)


class TrackingControllerTests(unittest.TestCase):
    def test_traffic_speed_caps_reach_final_vector_command(self) -> None:
        cfg = TrackingConfig(yellow_base_speed=280, unknown_base_speed=230)
        yellow = TrackingController(cfg).update(
            line_valid=True, line_center_x=None, image_width=640,
            line_error=0.0, traffic_state=YELLOW, confidence=1.0, now=1.0,
        )
        unknown = TrackingController(cfg).update(
            line_valid=True, line_center_x=None, image_width=640,
            line_error=0.0, traffic_state=UNKNOWN, confidence=1.0, now=1.0,
        )

        self.assertLessEqual(yellow.speed, 280)
        self.assertLessEqual(unknown.speed, 230)

    def test_single_line_confidence_limits_speed_and_turn(self) -> None:
        cfg = TrackingConfig(low_confidence_speed_limit=210, low_confidence_wz_limit=240)
        command = TrackingController(cfg).update(
            line_valid=True, line_center_x=None, image_width=640,
            line_error=0.30, traffic_state=GREEN, confidence=0.55, now=1.0,
        )

        self.assertLessEqual(command.speed, 210)
        self.assertLessEqual(abs(command.wz or 0), 240)

    def test_line_loss_holds_briefly_then_stops(self) -> None:
        controller = TrackingController(TrackingConfig(line_lost_timeout=0.2))
        controller.update(
            line_valid=True, line_center_x=None, image_width=640,
            line_error=0.2, traffic_state=GREEN, confidence=1.0, now=1.0,
        )
        coast = controller.update(
            line_valid=False, line_center_x=None, image_width=640,
            traffic_state=GREEN, now=1.1,
        )
        stopped = controller.update(
            line_valid=False, line_center_x=None, image_width=640,
            traffic_state=GREEN, now=1.31,
        )

        self.assertEqual(coast.mode, "line_lost")
        self.assertEqual(stopped.command, "S")

    def test_unreliable_lane_state_stops_immediately(self) -> None:
        command = DecisionEngine().decide(
            PerceptionState(
                lane_valid=False,
                lane_offset=None,
                lane_type="unreliable",
                lane_reason="center_jump_rejected",
                traffic_light=GREEN,
            )
        )

        self.assertEqual(command.mode, "LANE_UNRELIABLE")
        self.assertEqual(command.command, "S")


class FollowAndObstacleDecisionTests(unittest.TestCase):
    def test_follow_car_mid_distance_uses_vector_command(self) -> None:
        command = DecisionEngine().decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.0,
                traffic_light=GREEN,
                lead_car_visible=True,
                lead_car_offset=0.4,
                lead_car_distance_level="MID",
            )
        )

        self.assertEqual(command.mode, "FOLLOW")
        self.assertTrue(command.command.startswith("V 320 0 "))
        self.assertGreater(command.wz or 0, 0)

    def test_follow_car_too_close_stops(self) -> None:
        command = DecisionEngine().decide(
            PerceptionState(
                traffic_light=GREEN,
                lead_car_visible=True,
                lead_car_offset=0.0,
                lead_car_distance_level="TOO_CLOSE",
            )
        )

        self.assertEqual(command.mode, "FOLLOW_STOP")
        self.assertEqual(command.command, "S")

    def test_obstacle_near_in_path_stops_before_follow(self) -> None:
        command = DecisionEngine().decide(
            PerceptionState(
                traffic_light=GREEN,
                obstacle_visible=True,
                obstacle_in_path=True,
                obstacle_offset=0.0,
                obstacle_distance_level="NEAR",
                lead_car_visible=True,
                lead_car_offset=0.2,
                lead_car_distance_level="MID",
            )
        )

        self.assertEqual(command.mode, "OBSTACLE_STOP")
        self.assertEqual(command.command, "S")

    def test_mid_obstacle_avoids_when_lane_is_valid(self) -> None:
        command = DecisionEngine(
            obstacle_config=ObstacleControlConfig(avoid_speed=160, avoid_bias=0.30)
        ).decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.0,
                traffic_light=GREEN,
                obstacle_visible=True,
                obstacle_in_path=True,
                obstacle_offset=0.25,
                obstacle_distance_level="MID",
                obstacle_avoid_direction="LEFT",
            )
        )

        self.assertEqual(command.mode, "OBSTACLE_AVOID")
        self.assertTrue(command.command.startswith("V 160 0 "))
        self.assertLess(command.wz or 0, 0)

    def test_mid_obstacle_without_lane_stops_conservatively(self) -> None:
        command = DecisionEngine().decide(
            PerceptionState(
                traffic_light=GREEN,
                obstacle_visible=True,
                obstacle_in_path=True,
                obstacle_offset=-0.1,
                obstacle_distance_level="MID",
                obstacle_avoid_direction="RIGHT",
            )
        )

        self.assertEqual(command.mode, "OBSTACLE_STOP")
        self.assertEqual(command.reason, "obstacle_no_lane")
        self.assertEqual(command.command, "S")


class ObstacleRecognizerTests(unittest.TestCase):
    def test_obstacle_recognizer_classifies_in_path_distance(self) -> None:
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        recognizer = ObstacleRecognizer(["obstacle"], min_confidence=0.2)
        state = recognizer.update(
            frame,
            [
                Detection(
                    label="obstacle",
                    class_id=2,
                    score=0.8,
                    box=(260, 300, 380, 440),
                )
            ],
        )

        self.assertTrue(state.present)
        self.assertTrue(state.in_path)
        self.assertEqual(state.distance_level, "NEAR")
        self.assertEqual(state.avoid_direction, "LEFT")


if __name__ == "__main__":
    unittest.main()
