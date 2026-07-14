from __future__ import annotations

import time
import unittest

from src.control.decision import DecisionEngine, ObstacleControlConfig
from src.control.state import PerceptionState, RuntimeHealth
from src.control.tracking_controller import GREEN


LEFT_STRAIGHT = ((120, 80), (130, 180), (140, 300))
RIGHT_STRAIGHT = ((520, 80), (510, 180), (500, 300))
CENTER_STRAIGHT = ((320, 80), (320, 180), (320, 300))


def lane_state(**overrides: object) -> PerceptionState:
    values: dict[str, object] = {
        "lane_valid": True,
        "line_valid": True,
        "lane_offset": 0.0,
        "lane_type": "dual",
        "lane_left_x": 140.0,
        "lane_right_x": 500.0,
        "lane_left_curve": LEFT_STRAIGHT,
        "lane_right_curve": RIGHT_STRAIGHT,
        "lane_center_curve": CENTER_STRAIGHT,
        "image_width": 640,
        "confidence": 1.0,
        "traffic_light": GREEN,
        "obstacle_present": True,
        "obstacle_threat_level": "BLOCKED",
        "obstacle_center_offset": -0.45,
        "obstacle_distance_level": "MID",
        "obstacle_stable_frames": 3,
    }
    values.update(overrides)
    return PerceptionState(**values)


def test_config(**overrides: object) -> ObstacleControlConfig:
    values: dict[str, object] = {
        "confirm_frames": 1,
        "shift_seconds": 0.5,
        "pass_min_seconds": 0.1,
        "pass_max_seconds": 1.0,
        "pass_progress_scale": 1.0,
        "return_max_seconds": 0.5,
        "entry_blend_seconds": 0.2,
        "return_blend_seconds": 0.1,
    }
    values.update(overrides)
    return ObstacleControlConfig(**values)


class ObstacleDecisionTests(unittest.TestCase):
    def test_confirmed_obstacle_starts_moving_without_stop(self) -> None:
        engine = DecisionEngine(obstacle_config=test_config())

        command = engine.decide(lane_state())

        self.assertEqual(engine.avoid_phase, "SHIFT_OUT")
        self.assertEqual(command.mode, "AVOID_SHIFT")
        self.assertNotEqual(command.command, "S")
        self.assertRegex(command.command or "", r"^V -?\d+ -?\d+ -?\d+$")
        self.assertNotEqual(command.command, "V 0 0 0")
        self.assertNotEqual(command.vy, 0)
        self.assertEqual(command.wz, 0)

    def test_active_avoidance_ignores_later_obstacle_changes(self) -> None:
        engine = DecisionEngine(obstacle_config=test_config())
        engine.decide(lane_state())
        direction = engine.last_avoid_direction

        disappeared = engine.decide(
            lane_state(
                obstacle_present=False,
                obstacle_threat_level="CLEAR",
                obstacle_center_offset=None,
                obstacle_stable_frames=0,
            )
        )
        moved = engine.decide(
            lane_state(
                obstacle_present=True,
                obstacle_threat_level="CRITICAL",
                obstacle_center_offset=0.80,
                obstacle_stable_frames=1,
            )
        )

        self.assertNotEqual(disappeared.command, "S")
        self.assertNotEqual(moved.command, "S")
        self.assertEqual(engine.last_avoid_direction, direction)
        self.assertEqual(engine.avoid_phase, "SHIFT_OUT")

    def test_visible_single_line_continues_when_global_lane_flag_is_unreliable(self) -> None:
        engine = DecisionEngine(obstacle_config=test_config())
        engine.decide(lane_state())

        command = engine.decide(
            lane_state(
                lane_valid=False,
                line_valid=False,
                lane_type="unreliable",
                lane_left_x=170.0,
                lane_right_x=None,
                lane_left_curve=((150, 80), (160, 180), (170, 300)),
                lane_right_curve=(),
                lane_center_curve=(),
                obstacle_present=False,
                obstacle_threat_level="CLEAR",
            )
        )

        self.assertNotEqual(command.command, "S")
        self.assertRegex(command.command or "", r"^V ")
        self.assertEqual(engine.avoid_active_line_role, "left")

    def test_single_line_geometry_gap_stops_translation_and_searches(self) -> None:
        engine = DecisionEngine(obstacle_config=test_config())
        first = engine.decide(lane_state())

        gap = engine.decide(
            lane_state(
                lane_valid=False,
                line_valid=False,
                lane_type="unreliable",
                lane_left_x=None,
                lane_right_x=None,
                lane_left_curve=(),
                lane_right_curve=(),
                lane_center_curve=(),
                obstacle_present=False,
                obstacle_threat_level="CLEAR",
            )
        )

        self.assertNotEqual(first.command, "S")
        self.assertNotEqual(gap.command, "S")
        self.assertRegex(gap.command or "", r"^V 0 0 -?\d+$")
        self.assertEqual(gap.vx, 0)
        self.assertEqual(gap.vy, 0)
        self.assertNotEqual(gap.wz, 0)
        self.assertNotEqual(engine.avoid_phase, "FAULT")

    def test_line_reacquisition_resumes_live_closed_loop_motion(self) -> None:
        engine = DecisionEngine(obstacle_config=test_config())
        engine.decide(lane_state())
        gap = lane_state(
            lane_valid=False,
            line_valid=False,
            lane_type="unreliable",
            lane_left_x=None,
            lane_right_x=None,
            lane_left_curve=(),
            lane_right_curve=(),
            lane_center_curve=(),
            obstacle_present=False,
            obstacle_threat_level="CLEAR",
        )
        engine.decide(gap)

        reacquired = engine.decide(
            lane_state(
                lane_valid=False,
                line_valid=False,
                lane_type="left_only",
                lane_left_x=170.0,
                lane_right_x=None,
                lane_left_curve=((150, 80), (160, 180), (170, 300)),
                lane_right_curve=(),
                lane_center_curve=(),
                obstacle_present=False,
                obstacle_threat_level="CLEAR",
            )
        )

        self.assertEqual(reacquired.mode, "AVOID_SHIFT")
        self.assertGreater(reacquired.vx or 0, 0)
        self.assertNotEqual(reacquired.vy, 0)
        self.assertEqual(reacquired.wz, 0)
        self.assertEqual(engine.avoid_search_started, 0.0)

    def test_heading_deadband_keeps_rough_parallel_without_disabling_curves(self) -> None:
        engine = DecisionEngine(
            obstacle_config=test_config(
                center_heading_tolerance=8.0,
                single_line_heading_kp=7.0,
            )
        )

        self.assertEqual(engine._heading_wz_target(7.9), 0.0)
        self.assertAlmostEqual(engine._heading_wz_target(10.0), 14.0)
        self.assertAlmostEqual(engine._heading_wz_target(-10.0), -14.0)

    def test_curved_lane_still_generates_curve_yaw(self) -> None:
        engine = DecisionEngine(obstacle_config=test_config())

        command = engine.decide(
            lane_state(
                lane_left_x=120.0,
                lane_right_x=480.0,
                lane_left_curve=((160, 80), (140, 180), (120, 300)),
                lane_right_curve=((560, 80), (520, 180), (480, 300)),
                lane_center_curve=((360, 80), (330, 180), (300, 300)),
            )
        )

        self.assertNotEqual(command.command, "S")
        self.assertGreater(command.wz or 0, 0)

    def test_pass_completion_does_not_wait_for_obstacle_clear(self) -> None:
        engine = DecisionEngine(obstacle_config=test_config())
        engine.decide(lane_state())
        engine.avoid_phase = "PASS"
        engine.avoid_phase_started = time.monotonic() - 0.2
        engine.avoid_pass_last_update = time.monotonic() - 0.2
        engine.avoid_pass_progress = 0.0
        engine.avoid_pass_target = 1.0
        engine.avoid_last_vx = 100

        command = engine.decide(
            lane_state(
                obstacle_present=True,
                obstacle_threat_level="BLOCKED",
                obstacle_center_offset=0.0,
            )
        )

        self.assertEqual(engine.avoid_phase, "RETURN")
        self.assertEqual(command.mode, "AVOID_RETURN")
        self.assertNotEqual(command.command, "S")

    def test_phase_timeouts_advance_or_finish_without_fault_stop(self) -> None:
        engine = DecisionEngine(obstacle_config=test_config())
        engine.decide(lane_state())
        engine.avoid_phase = "PASS"
        engine.avoid_phase_started = time.monotonic() - 2.0
        engine.avoid_pass_last_update = time.monotonic() - 0.1

        returning = engine.decide(lane_state(obstacle_present=False, obstacle_threat_level="CLEAR"))
        self.assertEqual(engine.avoid_phase, "RETURN")
        self.assertNotEqual(returning.command, "S")

        engine.avoid_phase_started = time.monotonic() - 1.0
        finished = engine.decide(lane_state(obstacle_present=False, obstacle_threat_level="CLEAR"))
        self.assertEqual(engine.avoid_phase, "TRACK")
        self.assertNotEqual(finished.command, "S")

    def test_complete_normal_sequence_never_emits_stop(self) -> None:
        engine = DecisionEngine(obstacle_config=test_config())
        commands = [engine.decide(lane_state())]

        engine.avoid_phase_started = time.monotonic() - 0.6
        commands.append(
            engine.decide(
                lane_state(
                    lane_type="left_only",
                    lane_right_x=None,
                    lane_right_curve=(),
                    obstacle_present=False,
                    obstacle_threat_level="CLEAR",
                )
            )
        )

        engine.avoid_phase = "PASS"
        engine.avoid_phase_started = time.monotonic() - 0.2
        engine.avoid_pass_last_update = time.monotonic() - 0.2
        engine.avoid_pass_target = 1.0
        engine.avoid_last_vx = 100
        commands.append(
            engine.decide(
                lane_state(
                    lane_type="left_only",
                    lane_right_x=None,
                    lane_right_curve=(),
                    obstacle_present=False,
                    obstacle_threat_level="CLEAR",
                )
            )
        )

        engine.avoid_dual_since = time.monotonic() - 0.2
        commands.append(
            engine.decide(
                lane_state(
                    lane_offset=0.0,
                    obstacle_present=False,
                    obstacle_threat_level="CLEAR",
                )
            )
        )

        self.assertTrue(commands)
        self.assertNotIn("S", [command.command for command in commands])
        self.assertEqual(engine.avoid_phase, "TRACK")

    def test_confirmed_obstacle_with_occluded_line_starts_search_without_stop(self) -> None:
        command = DecisionEngine(obstacle_config=test_config()).decide(
            lane_state(
                lane_valid=False,
                line_valid=False,
                lane_type="unreliable",
                lane_left_curve=(),
                lane_right_curve=(),
                lane_center_curve=(),
            )
        )

        self.assertNotEqual(command.command, "S")
        self.assertRegex(command.command or "", r"^V 0 0 -?\d+$")
        self.assertEqual(command.vx, 0)
        self.assertEqual(command.vy, 0)

    def test_unstable_obstacle_with_visible_lane_keeps_tracking(self) -> None:
        command = DecisionEngine(obstacle_config=test_config(confirm_frames=3)).decide(
            lane_state(obstacle_stable_frames=1)
        )

        self.assertNotEqual(command.command, "S")
        self.assertNotEqual(command.mode, "OBSTACLE_STOP")

    def test_shift_entry_keeps_all_mecanum_targets_out_of_deadzone(self) -> None:
        engine = DecisionEngine(obstacle_config=test_config(min_lateral_vy=70))

        command = engine.decide(lane_state(obstacle_center_offset=-0.45))
        wheels = engine._wheel_targets(command.vx or 0, command.vy or 0, command.wz or 0)

        self.assertTrue(all(abs(value) >= 40 for value in wheels), wheels)

    def test_watch_obstacle_limits_tracking_speed(self) -> None:
        command = DecisionEngine(
            obstacle_config=test_config(watch_speed_limit=180)
        ).decide(
            lane_state(
                obstacle_present=True,
                obstacle_threat_level="WATCH",
                obstacle_center_offset=None,
            )
        )

        self.assertLessEqual(command.speed, 180)
        self.assertEqual(command.command, "V 180 0 0")

    def test_red_light_and_health_error_keep_stop_priority(self) -> None:
        engine = DecisionEngine(obstacle_config=test_config())
        engine.decide(lane_state())

        red = engine.decide(lane_state(traffic_light="RED"))
        unhealthy = engine.decide(
            lane_state(
                obstacle_present=False,
                obstacle_threat_level="CLEAR",
                health=RuntimeHealth(serial_ok=False, error_reason="serial"),
            )
        )

        self.assertEqual(red.command, "S")
        self.assertEqual(red.mode, "RED_STOP")
        self.assertEqual(unhealthy.command, "S")
        self.assertEqual(unhealthy.mode, "ERROR_STOP")


if __name__ == "__main__":
    unittest.main()
