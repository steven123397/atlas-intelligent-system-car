from __future__ import annotations

import unittest

from src.control.decision import DecisionEngine, ObstacleControlConfig
from src.control.state import PerceptionState
from src.control.tracking_controller import GREEN


class ObstacleDecisionTests(unittest.TestCase):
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

        self.assertEqual(command.mode, "AVOID")
        self.assertEqual(command.command, "V 120 180 0")
        self.assertEqual(command.reason, "obstacle_avoid_right")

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

    def test_clear_after_avoid_rejoins_before_tracking(self) -> None:
        engine = DecisionEngine(
            obstacle_config=ObstacleControlConfig(
                avoid_vx=120,
                avoid_vy=180,
                avoid_clear_frames=1,
                rejoin_enabled=True,
                rejoin_vx=100,
                rejoin_vy=140,
                rejoin_center_threshold=0.08,
                rejoin_confirm_frames=2,
                side_threshold=0.15,
                confirm_frames=1,
            )
        )
        avoid = engine.decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.20,
                lane_type="dual",
                traffic_light=GREEN,
                obstacle_present=True,
                obstacle_threat_level="BLOCKED",
                obstacle_center_offset=-0.30,
                obstacle_stable_frames=1,
            )
        )
        rejoin = engine.decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.20,
                lane_type="dual",
                traffic_light=GREEN,
                obstacle_present=False,
                obstacle_threat_level="CLEAR",
            )
        )

        self.assertEqual(avoid.mode, "AVOID")
        self.assertEqual(avoid.command, "V 120 180 32")
        self.assertEqual(rejoin.mode, "REJOIN")
        self.assertEqual(rejoin.command, "V 100 -140 32")

    def test_rejoin_finishes_after_center_confirm_then_tracks(self) -> None:
        engine = DecisionEngine(
            obstacle_config=ObstacleControlConfig(
                avoid_clear_frames=1,
                rejoin_enabled=True,
                rejoin_center_threshold=0.08,
                rejoin_confirm_frames=2,
                side_threshold=0.15,
                confirm_frames=1,
            )
        )
        engine.decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.20,
                lane_type="dual",
                traffic_light=GREEN,
                obstacle_present=True,
                obstacle_threat_level="BLOCKED",
                obstacle_center_offset=-0.30,
                obstacle_stable_frames=1,
            )
        )
        first_center = engine.decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.03,
                lane_type="dual",
                confidence=1.0,
                traffic_light=GREEN,
                obstacle_present=False,
                obstacle_threat_level="CLEAR",
            )
        )
        tracked = engine.decide(
            PerceptionState(
                lane_valid=True,
                line_valid=True,
                lane_offset=0.03,
                lane_type="dual",
                confidence=1.0,
                traffic_light=GREEN,
                obstacle_present=False,
                obstacle_threat_level="CLEAR",
            )
        )

        self.assertEqual(first_center.mode, "REJOIN")
        self.assertEqual(tracked.mode, "GREEN_GO")
        self.assertTrue((tracked.command or "").startswith("V "))


if __name__ == "__main__":
    unittest.main()
