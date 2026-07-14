from __future__ import annotations

import unittest

from src.control.decision import DecisionEngine, FollowControlConfig
from src.control.state import PerceptionState
from src.control.tracking_controller import GREEN


class FollowDecisionTests(unittest.TestCase):
    def test_lead_only_ignores_lane_offset(self) -> None:
        engine = DecisionEngine(
            follow_config=FollowControlConfig(
                lateral_mode="lead_only",
                mid_speed=320,
                kp=100.0,
                vector_kp=1.0,
                angle_limit=35,
                angle_deadband=0,
            )
        )

        command = engine.decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.50,
                traffic_light=GREEN,
                lead_car_visible=True,
                lead_car_offset=-0.10,
                lead_car_distance_level="MID",
            )
        )

        self.assertEqual(command.mode, "FOLLOW")
        self.assertEqual(command.reason, "follow_lead_only")
        self.assertEqual(command.error, -0.10)
        self.assertEqual(command.command, "V 320 0 -10")

    def test_stop_on_sight_stops_far_visible_car(self) -> None:
        engine = DecisionEngine(
            follow_config=FollowControlConfig(
                stop_on_sight=True,
                stop_confidence=0.35,
                stop_confirm_frames=1,
            )
        )
        command = engine.decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.0,
                traffic_light=GREEN,
                lead_car_visible=True,
                lead_car_confidence=0.80,
                lead_car_stable_frames=1,
                lead_car_offset=0.0,
                lead_car_distance_level="FAR",
            )
        )

        self.assertEqual(command.mode, "FOLLOW_STOP")
        self.assertEqual(command.command, "S")
        self.assertEqual(command.reason, "lead_car_visible")

    def test_too_close_lead_car_stops(self) -> None:
        command = DecisionEngine().decide(
            PerceptionState(
                lane_valid=True,
                traffic_light=GREEN,
                lead_car_visible=True,
                lead_car_offset=0.0,
                lead_car_distance_level="TOO_CLOSE",
            )
        )

        self.assertEqual(command.mode, "FOLLOW_STOP")
        self.assertEqual(command.command, "S")

    def test_short_lost_hold_limits_speed(self) -> None:
        engine = DecisionEngine(
            follow_config=FollowControlConfig(
                lateral_mode="lead_only",
                far_speed=420,
                lost_speed_limit=180,
                kp=0.0,
            )
        )

        command = engine.decide(
            PerceptionState(
                lane_valid=True,
                traffic_light=GREEN,
                lead_car_visible=True,
                lead_car_offset=0.0,
                lead_car_distance_level="FAR",
                lead_car_lost_frames=1,
            )
        )

        self.assertEqual(command.mode, "FOLLOW")
        self.assertEqual(command.speed, 180)
        self.assertIn("lost_hold", command.reason)

    def test_obstacle_keeps_priority_over_follow(self) -> None:
        command = DecisionEngine().decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.0,
                lane_type="dual",
                traffic_light=GREEN,
                lead_car_visible=True,
                lead_car_offset=0.0,
                lead_car_distance_level="MID",
                obstacle_present=True,
                obstacle_threat_level="CRITICAL",
                obstacle_center_offset=0.0,
                obstacle_stable_frames=3,
            )
        )

        self.assertEqual(command.mode, "OBSTACLE_STOP")
        self.assertEqual(command.command, "S")

    def test_no_lead_car_falls_back_to_tracking(self) -> None:
        command = DecisionEngine().decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.0,
                confidence=1.0,
                traffic_light=GREEN,
                lead_car_visible=False,
            )
        )

        self.assertEqual(command.mode, "GREEN_GO")
        self.assertEqual(command.command, "V 340 0 0")


if __name__ == "__main__":
    unittest.main()
