from __future__ import annotations

import unittest

import cv2
import numpy as np

from src.control.tracking_controller import GREEN, UNKNOWN, YELLOW, TrackingConfig, TrackingController
from src.control.decision import DecisionEngine, ObstacleControlConfig
from src.control.state import PerceptionState
from src.vision.lane_detector import LaneDetector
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

    def test_critical_obstacle_stops_before_follow(self) -> None:
        command = DecisionEngine().decide(
            PerceptionState(
                lane_valid=True,
                lane_offset=0.0,
                traffic_light=GREEN,
                lead_car_visible=True,
                lead_car_distance_level="FAR",
                lead_car_offset=0.0,
                obstacle_present=True,
                obstacle_threat_level="CRITICAL",
                obstacle_center_offset=0.0,
                obstacle_stable_frames=3,
            )
        )

        self.assertEqual(command.mode, "OBSTACLE_STOP")
        self.assertEqual(command.command, "S")
        self.assertEqual(command.reason, "obstacle_critical")

    def test_blocked_obstacle_outputs_low_speed_avoid_vector(self) -> None:
        engine = DecisionEngine(
            obstacle_config=ObstacleControlConfig(
                avoid_vx=120,
                avoid_vy=180,
                avoid_wz_limit=120,
                side_threshold=0.15,
                confirm_frames=2,
            )
        )

        command = engine.decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.0,
                lane_type="dual",
                traffic_light=GREEN,
                obstacle_present=True,
                obstacle_threat_level="BLOCKED",
                obstacle_center_offset=-0.30,
                obstacle_stable_frames=2,
            )
        )

        self.assertEqual(command.mode, "OBSTACLE_STOP")
        self.assertEqual(command.command, "S")
        self.assertEqual(command.reason, "obstacle_stop_before_avoid")

    def test_blocked_obstacle_stops_when_lane_unreliable(self) -> None:
        command = DecisionEngine().decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.0,
                lane_type="unreliable",
                traffic_light=GREEN,
                obstacle_present=True,
                obstacle_threat_level="BLOCKED",
                obstacle_center_offset=0.30,
                obstacle_stable_frames=3,
            )
        )

        self.assertEqual(command.mode, "OBSTACLE_STOP")
        self.assertEqual(command.command, "S")
        self.assertEqual(command.reason, "obstacle_lane_unreliable")

    def test_watch_obstacle_limits_tracking_speed(self) -> None:
        command = DecisionEngine(
            obstacle_config=ObstacleControlConfig(watch_speed_limit=180)
        ).decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.0,
                traffic_light=GREEN,
                obstacle_present=True,
                obstacle_threat_level="WATCH",
            )
        )

        self.assertLessEqual(command.speed, 180)
        self.assertEqual(command.command, "V 180 0 0")

    def test_red_light_still_has_priority_over_obstacle(self) -> None:
        command = DecisionEngine().decide(
            PerceptionState(
                lane_valid=True,
                lane_offset=0.0,
                traffic_light="RED",
                obstacle_present=True,
                obstacle_threat_level="CRITICAL",
                obstacle_center_offset=0.0,
                obstacle_stable_frames=3,
            )
        )

        self.assertEqual(command.mode, "RED_STOP")
        self.assertEqual(command.command, "S")


if __name__ == "__main__":
    unittest.main()
