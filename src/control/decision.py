from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Optional

from .motion_command import MotionCommand, clamp
from .state import PerceptionState
from .tracking_controller import TrackingConfig, TrackingController


VisionState = PerceptionState


@dataclass
class FollowControlConfig:
    enabled: bool = True
    stop_on_sight: bool = False
    stop_confidence: float = 0.35
    stop_confirm_frames: int = 1
    speed_scale: float = 1.0
    near_speed: int = 250
    mid_speed: int = 320
    far_speed: int = 420
    unknown_speed: int = 250
    lost_speed_limit: int = 180
    kp: float = 32.0
    vector_kp: float = 8.0
    wz_limit: int = 400
    angle_deadband: int = 3
    lane_weight: float = 0.65
    lead_weight: float = 0.35
    angle_limit: int = 35
    lateral_mode: str = "lead_only"
    target_distance_min_cm: int = 25
    target_distance_max_cm: int = 35


@dataclass
class ObstacleControlConfig:
    enabled: bool = True
    avoid_enabled: bool = True
    avoid_vx: int = 180
    avoid_vy: int = 180
    avoid_wz_limit: int = 120
    avoid_wz_kp: float = 160.0
    watch_speed_limit: int = 180
    side_threshold: float = 0.15
    confirm_frames: int = 2
    center_default_direction: str = "RIGHT"
    stop_seconds: float = 0.2
    shift_seconds: float = 1.5
    pass_clear_seconds: float = 0.7
    pass_min_seconds: float = 6.0
    pass_max_seconds: float = 35.0
    return_max_seconds: float = 5.0
    center_tolerance: float = 0.10
    return_vy: int = 180
    single_line_target_ratio: float = 0.50
    single_line_tolerance: float = 0.05
    single_line_vy_kp: float = 500.0
    return_vy_kp: float = 500.0
    min_lateral_vy: int = 70
    entry_blend_seconds: float = 0.8
    return_blend_seconds: float = 1.0
    return_vx: int = 90
    single_line_heading_kp: float = 7.0
    center_heading_tolerance: float = 8.0
    vx_step_limit: int = 18
    vy_step_limit: int = 24
    wz_step_limit: int = 28
    clearance_bias: float = 0.07
    clearance_stable_seconds: float = 0.35
    lane_cache_seconds: float = 2.0
    fault_recovery_seconds: float = 0.5
    pass_far_multiplier: float = 1.5
    pass_mid_multiplier: float = 1.3
    pass_near_multiplier: float = 1.15
    max_line_jump_ratio: float = 0.25
    safe_edge_offset: float = 0.55
    pass_progress_scale: float = 3.0
    search_wz: int = 60
    search_leg_seconds: float = 0.6


class DecisionEngine:
    def __init__(
        self,
        safe_speed: float = 0.25,
        lane_deadband: float = 0.08,
        tracking_config: Optional[TrackingConfig] = None,
        follow_config: Optional[FollowControlConfig] = None,
        obstacle_config: Optional[ObstacleControlConfig] = None,
    ):
        self.safe_speed = safe_speed
        self.lane_deadband = lane_deadband
        self.comm_error = False
        self.tracking = TrackingController(tracking_config)
        follow_cfg = follow_config or FollowControlConfig()
        fscale = max(0.1, float(follow_cfg.speed_scale))
        follow_cfg.near_speed = int(round(follow_cfg.near_speed * fscale))
        follow_cfg.mid_speed = int(round(follow_cfg.mid_speed * fscale))
        follow_cfg.far_speed = int(round(follow_cfg.far_speed * fscale))
        follow_cfg.unknown_speed = int(round(follow_cfg.unknown_speed * fscale))
        follow_cfg.lost_speed_limit = int(round(follow_cfg.lost_speed_limit * fscale))
        self.follow_config = follow_cfg
        self.obstacle_config = obstacle_config or ObstacleControlConfig()
        self.last_avoid_direction = 0
        self.avoid_phase = "TRACK"
        self.avoid_phase_started = 0.0
        self.avoid_selected_line = ""
        self.avoid_active_line_role = ""
        self.avoid_dual_since = 0.0
        self.avoid_last_vx = 0
        self.avoid_last_vy = 0
        self.avoid_last_wz = 0
        self.lane_width_profile: tuple[tuple[int, float], ...] = ()
        self.lane_cache_updated = 0.0
        self.avoid_width_profile: tuple[tuple[int, float], ...] = ()
        self.avoid_last_line_x: float | None = None
        self.avoid_last_geometry: tuple[float, float] | None = None
        self.avoid_clearance_since = 0.0
        self.avoid_pass_progress = 0.0
        self.avoid_pass_target = 0.0
        self.avoid_pass_last_update = 0.0
        self.avoid_initial_distance = "UNKNOWN"
        self.avoid_search_started = 0.0

    def set_comm_error(self, has_error: bool) -> None:
        self.comm_error = has_error

    def decide(self, state: PerceptionState) -> MotionCommand:
        self._update_lane_cache(state, time.monotonic())
        if not state.health.ok:
            self._reset_avoidance()
            return MotionCommand(
                mode="ERROR_STOP",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason=state.health.error_reason or "runtime_health",
                command="S",
            )
        if state.traffic_light == "RED":
            self._reset_avoidance()
            return MotionCommand(
                mode="RED_STOP",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason="red_light",
                command="S",
            )

        obstacle_motion = self._obstacle_command(state)
        if obstacle_motion is not None:
            return obstacle_motion

        follow_motion = self._follow_command(state)
        if follow_motion is not None:
            return self._apply_obstacle_watch_limit(follow_motion, state)

        if state.line_lost_timed_out:
            return MotionCommand(
                mode="LINE_LOST",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason="line_lost_timeout",
                command="S",
                error=state.lane_offset or 0.0,
            )

        if (state.lane_type or "").lower() == "unreliable":
            return MotionCommand(
                mode="LANE_UNRELIABLE",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason=state.lane_reason or "lane_unreliable",
                command="S",
                error=state.lane_offset or 0.0,
            )

        line_valid = state.line_valid
        if line_valid is None:
            line_valid = state.lane_offset is not None or (
                state.line_center_x is not None and state.image_width is not None
            )

        motion = self.tracking.update(
            line_valid=bool(line_valid),
            line_center_x=state.line_center_x,
            image_width=state.image_width,
            traffic_state=state.traffic_light,
            confidence=state.confidence,
            line_error=state.lane_offset,
            frame_ok=state.frame_ok,
            comm_error=self.comm_error,
        )
        return self._apply_obstacle_watch_limit(motion, state)

    def _obstacle_command(self, state: PerceptionState) -> MotionCommand | None:
        cfg = self.obstacle_config
        now = time.monotonic()
        if self.avoid_phase != "TRACK":
            return self._continue_avoidance(state, now)
        if not cfg.enabled or not state.obstacle_present:
            if self.avoid_search_started > 0.0:
                self.avoid_search_started = 0.0
                self.last_avoid_direction = 0
                self._set_avoid_command_memory(0, 0, 0)
            return None

        threat = (state.obstacle_threat_level or state.obstacle_state or "CLEAR").upper()
        if threat == "CLEAR":
            return None
        if threat == "WATCH" and not self._obstacle_inside_lane(state):
            return None
        if threat not in {"WATCH", "BLOCKED", "CRITICAL"}:
            return None

        if not cfg.avoid_enabled:
            return self._obstacle_stop(state, "obstacle_avoid_disabled")
        if state.obstacle_stable_frames < max(1, cfg.confirm_frames):
            if self._has_usable_lane_geometry(state):
                self.avoid_search_started = 0.0
                self.last_avoid_direction = 0
                self._set_avoid_command_memory(0, 0, 0)
                return None
            provisional_direction = self._avoid_direction(state)
            if provisional_direction == 0:
                return None
            self.last_avoid_direction = provisional_direction
            return self._search_line_command(
                state,
                now,
                mode="AVOID_SEARCH",
                reason="obstacle_candidate_search_line",
            )
        if state.obstacle_center_offset is None:
            return self._obstacle_stop(state, "obstacle_no_offset")

        direction = self._avoid_direction(state)
        if direction == 0:
            return self._obstacle_stop(state, "obstacle_direction_unknown")

        self.last_avoid_direction = direction
        self.avoid_search_started = 0.0
        self.avoid_selected_line = "right" if direction > 0 else "left"
        self.avoid_active_line_role = self.avoid_selected_line
        self.avoid_width_profile = (
            self.lane_width_profile if self._lane_cache_is_valid(now) else ()
        )
        initial_points = self._preferred_line_points(state)
        self.avoid_last_line_x = self._near_x(initial_points)
        self.avoid_last_geometry = self._selected_line_geometry(state)
        self.avoid_initial_distance = (
            state.obstacle_distance_level or "UNKNOWN"
        ).upper()
        self.avoid_pass_target = self._pass_progress_target()
        self.avoid_pass_progress = 0.0
        self.avoid_pass_last_update = 0.0
        self.avoid_clearance_since = 0.0
        self.avoid_phase = "SHIFT_OUT"
        self.avoid_phase_started = now
        return self._continue_avoidance(state, now)

    def _continue_avoidance(self, state: PerceptionState, now: float) -> MotionCommand | None:
        cfg = self.obstacle_config
        direction = self.last_avoid_direction
        selected_line = self.avoid_selected_line

        if self.avoid_phase == "STOP":
            self.avoid_phase = "SHIFT_OUT"
            self.avoid_phase_started = now
        if direction == 0 or selected_line not in {"left", "right"}:
            return self._search_line_command(
                state,
                now,
                mode="AVOID_SHIFT",
                reason="obstacle_plan_search_line",
            )

        if self.avoid_phase == "SHIFT_OUT":
            geometry = self._selected_line_geometry(state)
            if geometry is None:
                return self._search_line_command(
                    state,
                    now,
                    mode="AVOID_SHIFT",
                    reason="obstacle_shift_search_line",
                )
            self._resume_after_line_search(now)
            self.avoid_last_geometry = geometry
            line_error, heading_error = geometry
            elapsed = now - self.avoid_phase_started
            if abs(line_error) <= max(0.01, cfg.single_line_tolerance):
                if self.avoid_clearance_since <= 0.0:
                    self.avoid_clearance_since = now
            else:
                self.avoid_clearance_since = 0.0

            clearance_ok = (
                self.avoid_clearance_since > 0.0
                and now - self.avoid_clearance_since
                >= max(0.1, cfg.clearance_stable_seconds)
            )
            if clearance_ok or elapsed >= max(0.1, cfg.shift_seconds):
                self.avoid_phase = "PASS"
                self.avoid_phase_started = now
                self.avoid_pass_progress = 0.0
                self.avoid_pass_last_update = now
                self.avoid_pass_target = self._pass_progress_target()

            blend = max(
                self._minimum_entry_blend(),
                float(clamp(elapsed / max(0.1, cfg.entry_blend_seconds), 0.0, 1.0)),
            )
            return self._continuous_avoid_command(
                state,
                mode="AVOID_SHIFT",
                vx_target=max(0, int(cfg.return_vx)) * blend,
                vy_target=line_error * cfg.single_line_vy_kp * blend,
                wz_target=self._heading_wz_target(heading_error) * blend,
                reason=f"obstacle_shift_away_follow_{selected_line}",
                error=line_error,
            )

        if self.avoid_phase == "PASS":
            geometry = self._selected_line_geometry(state)
            if geometry is None:
                return self._search_line_command(
                    state,
                    now,
                    mode="AVOID_PASS",
                    reason="obstacle_pass_search_line",
                )
            self._resume_after_line_search(now)
            self.avoid_last_geometry = geometry
            line_error, heading_error = geometry
            elapsed = now - self.avoid_phase_started
            if elapsed >= max(0.1, cfg.pass_max_seconds):
                self.avoid_phase = "RETURN"
                self.avoid_phase_started = now
                self.avoid_dual_since = 0.0
            else:
                dt = max(0.0, min(0.25, now - self.avoid_pass_last_update))
                self.avoid_pass_progress += max(0, self.avoid_last_vx) * dt
                self.avoid_pass_last_update = now
                time_ok = elapsed >= max(0.1, cfg.pass_min_seconds)
                progress_ok = self.avoid_pass_progress >= self.avoid_pass_target
                if time_ok and progress_ok:
                    self.avoid_phase = "RETURN"
                    self.avoid_phase_started = now
                    self.avoid_dual_since = 0.0
                else:
                    return self._continuous_avoid_command(
                        state,
                        mode="AVOID_PASS",
                        vx_target=max(0, int(cfg.avoid_vx)),
                        vy_target=line_error * cfg.single_line_vy_kp,
                        wz_target=self._heading_wz_target(heading_error),
                        reason=(
                            f"obstacle_pass_{selected_line}_"
                            f"{int(self.avoid_pass_progress)}/{int(self.avoid_pass_target)}"
                        ),
                        error=line_error,
                    )

        if self.avoid_phase == "RETURN":
            if now - self.avoid_phase_started >= max(0.1, cfg.return_max_seconds):
                self.tracking.reset()
                self._reset_avoidance()
                return None

            if self._has_dual_lane_geometry(state) and state.lane_offset is not None:
                if self.avoid_dual_since <= 0.0:
                    self.avoid_dual_since = now
                blend = float(
                    clamp(
                        (now - self.avoid_dual_since)
                        / max(0.1, cfg.return_blend_seconds),
                        0.0,
                        1.0,
                    )
                )
                center_heading = self._curve_heading(state.lane_center_curve)
                selected_geometry = self._selected_line_geometry(state)
                if center_heading is None:
                    return self._search_line_command(
                        state,
                        now,
                        mode="AVOID_RETURN",
                        reason="obstacle_return_search_center",
                    )
                self._resume_after_line_search(now)
                selected_heading = (
                    selected_geometry[1]
                    if selected_geometry is not None
                    else center_heading
                )
                inward_vy = -direction * abs(int(cfg.return_vy))
                center_error = float(state.lane_offset)
                center_vy = center_error * cfg.return_vy_kp
                vy_target = (1.0 - blend) * inward_vy + blend * center_vy
                heading_target = (
                    (1.0 - blend) * selected_heading + blend * center_heading
                )
                command = self._continuous_avoid_command(
                    state,
                    mode="AVOID_RETURN",
                    vx_target=max(0, int(cfg.return_vx)),
                    vy_target=vy_target,
                    wz_target=self._heading_wz_target(heading_target),
                    reason="obstacle_blend_to_dual_lane",
                    error=center_error,
                )
                centered = (
                    blend >= 1.0
                    and abs(center_error) <= max(0.01, cfg.center_tolerance)
                )
                if centered:
                    self.tracking.reset()
                    self._reset_avoidance()
                    return None
                return command

            self.avoid_dual_since = 0.0
            geometry = self._selected_line_geometry(state)
            if geometry is None:
                return self._search_line_command(
                    state,
                    now,
                    mode="AVOID_RETURN",
                    reason="obstacle_return_search_line",
                )
            self._resume_after_line_search(now)
            self.avoid_last_geometry = geometry
            line_error, heading_error = geometry
            return self._continuous_avoid_command(
                state,
                mode="AVOID_RETURN",
                vx_target=max(0, int(cfg.return_vx)),
                vy_target=-direction * abs(int(cfg.return_vy)),
                wz_target=self._heading_wz_target(heading_error),
                reason="obstacle_seek_dual_lane",
                error=line_error,
            )

        self._reset_avoidance()
        return None

    def _selected_line_geometry(
        self,
        state: PerceptionState,
    ) -> tuple[float, float] | None:
        image_width = float(state.image_width or 0)
        if image_width <= 0:
            return None
        selection = self._continuous_selected_line(state)
        if selection is None:
            return None
        role, points = selection
        ordered = sorted(points, key=lambda point: point[1])
        near_x = float(ordered[-1][0])
        cfg = self.obstacle_config
        target = float(cfg.single_line_target_ratio)
        if role == "left":
            target += abs(float(cfg.clearance_bias))
        elif role == "right":
            target -= abs(float(cfg.clearance_bias))
        target = float(clamp(target, 0.35, 0.65))
        line_error = float(clamp(near_x / image_width - target, -1.0, 1.0))
        virtual_center = self._virtual_center_curve(tuple(ordered), role)
        heading_error = self._curve_heading(virtual_center or tuple(ordered))
        if heading_error is None:
            return None
        return line_error, heading_error

    @staticmethod
    def _has_usable_lane_geometry(state: PerceptionState) -> bool:
        return len(state.lane_left_curve) >= 2 or len(state.lane_right_curve) >= 2

    @staticmethod
    def _has_dual_lane_geometry(state: PerceptionState) -> bool:
        return len(state.lane_left_curve) >= 2 and len(state.lane_right_curve) >= 2

    def _update_lane_cache(self, state: PerceptionState, now: float) -> None:
        if (state.lane_type or "").lower() != "dual":
            return
        left = tuple(sorted(state.lane_left_curve, key=lambda point: point[1]))
        right = tuple(sorted(state.lane_right_curve, key=lambda point: point[1]))
        if len(left) < 2 or len(right) < 2:
            return
        profile: list[tuple[int, float]] = []
        for lx, ly in left:
            rx, ry = min(right, key=lambda point: abs(point[1] - ly))
            if abs(ry - ly) <= 20 and rx > lx:
                profile.append((int(ly), float(rx - lx)))
        if len(profile) >= 2:
            self.lane_width_profile = tuple(profile)
            self.lane_cache_updated = now

    def _lane_cache_is_valid(self, now: float) -> bool:
        return bool(self.lane_width_profile) and (
            now - self.lane_cache_updated
            <= max(0.1, self.obstacle_config.lane_cache_seconds)
        )

    def _obstacle_inside_lane(self, state: PerceptionState) -> bool:
        if state.image_width is None or state.obstacle_center_offset is None:
            return False
        if state.lane_left_x is None or state.lane_right_x is None:
            return False
        obstacle_x = (
            float(state.obstacle_center_offset) + 1.0
        ) * float(state.image_width) / 2.0
        left_x = float(state.lane_left_x)
        right_x = float(state.lane_right_x)
        margin = max(8.0, (right_x - left_x) * 0.08)
        return left_x - margin <= obstacle_x <= right_x + margin

    def _preferred_line_points(
        self, state: PerceptionState
    ) -> tuple[tuple[int, int], ...]:
        if self.avoid_selected_line == "left":
            return tuple(state.lane_left_curve)
        if self.avoid_selected_line == "right":
            return tuple(state.lane_right_curve)
        return ()

    @staticmethod
    def _near_x(points: tuple[tuple[int, int], ...]) -> float | None:
        if not points:
            return None
        return float(max(points, key=lambda point: point[1])[0])

    def _continuous_selected_line(
        self, state: PerceptionState
    ) -> tuple[str, tuple[tuple[int, int], ...]] | None:
        left = tuple(state.lane_left_curve or ())
        right = tuple(state.lane_right_curve or ())
        candidates = {
            role: points
            for role, points in (("left", left), ("right", right))
            if len(points) >= 2
        }
        if not candidates:
            return None

        previous_role = self.avoid_active_line_role
        if previous_role in candidates:
            role = previous_role
        elif self.avoid_selected_line in candidates:
            role = self.avoid_selected_line
        elif len(candidates) == 1:
            role = next(iter(candidates))
        elif self.avoid_last_line_x is None:
            role = next(iter(candidates))
        else:
            role = min(
                candidates,
                key=lambda candidate_role: abs(
                    float(self._near_x(candidates[candidate_role]) or 0.0)
                    - self.avoid_last_line_x
                ),
            )
        points = candidates[role]
        near_x = self._near_x(points)
        if near_x is None:
            return None

        same_role = bool(previous_role) and role == previous_role
        if same_role and self.avoid_last_line_x is not None and state.image_width:
            max_jump = (
                float(state.image_width)
                * max(0.05, self.obstacle_config.max_line_jump_ratio)
            )
            if (
                self.avoid_search_started <= 0.0
                and abs(near_x - self.avoid_last_line_x) > max_jump
            ):
                return None

        self.avoid_active_line_role = role
        self.avoid_last_line_x = near_x
        return role, tuple(points)

    def _virtual_center_curve(
        self,
        points: tuple[tuple[int, int], ...],
        role: str,
    ) -> tuple[tuple[int, int], ...]:
        if not self.avoid_width_profile:
            return ()
        sign = 1.0 if role == "left" else -1.0
        virtual: list[tuple[int, int]] = []
        for x, y in points:
            width = min(
                self.avoid_width_profile,
                key=lambda sample: abs(sample[0] - y),
            )[1]
            virtual.append((int(round(x + sign * width * 0.5)), int(y)))
        return tuple(virtual)

    def _pass_progress_target(self) -> float:
        cfg = self.obstacle_config
        multiplier = 1.0
        if self.avoid_initial_distance == "FAR":
            multiplier = cfg.pass_far_multiplier
        elif self.avoid_initial_distance == "MID":
            multiplier = cfg.pass_mid_multiplier
        elif self.avoid_initial_distance == "NEAR":
            multiplier = cfg.pass_near_multiplier
        return (
            max(1, int(cfg.avoid_vx))
            * max(0.1, cfg.pass_min_seconds)
            * max(1.0, float(multiplier))
            * max(1.0, float(cfg.pass_progress_scale))
        )

    @staticmethod
    def _curve_heading(points: tuple[tuple[int, int], ...]) -> float | None:
        if len(points) < 2:
            return None
        ordered = sorted(points, key=lambda point: point[1])
        near = ordered[-1]
        far = ordered[max(0, len(ordered) - 8)]
        dx = float(near[0] - far[0])
        dy = float(near[1] - far[1])
        if abs(dy) < 1.0:
            return None
        return float(-math.degrees(math.atan2(dx, dy)))

    def _heading_wz_target(self, heading_error: float) -> float:
        cfg = self.obstacle_config
        tolerance = max(0.0, float(cfg.center_heading_tolerance))
        magnitude = abs(float(heading_error))
        if magnitude <= tolerance:
            return 0.0
        correction = magnitude - tolerance
        return math.copysign(correction * float(cfg.single_line_heading_kp), heading_error)

    def _minimum_entry_blend(self) -> float:
        cfg = self.obstacle_config
        vx_ratio = abs(int(cfg.vx_step_limit)) / max(1.0, abs(float(cfg.return_vx)))
        vy_ratio = abs(int(cfg.vy_step_limit)) / max(1.0, abs(float(cfg.avoid_vy)))
        return float(clamp(max(0.05, vx_ratio, vy_ratio), 0.05, 1.0))

    def _search_line_command(
        self,
        state: PerceptionState,
        now: float,
        *,
        mode: str,
        reason: str,
    ) -> MotionCommand:
        cfg = self.obstacle_config
        if self.avoid_search_started <= 0.0:
            self.avoid_search_started = now
        elapsed = max(0.0, now - self.avoid_search_started)
        base_direction = self.last_avoid_direction or 1
        if mode == "AVOID_RETURN":
            base_direction = -base_direction
        leg_seconds = max(0.2, float(cfg.search_leg_seconds))
        if elapsed < leg_seconds:
            search_direction = base_direction
        else:
            traverse = max(0.4, leg_seconds * 2.0)
            leg_index = int((elapsed - leg_seconds) / traverse)
            search_direction = -base_direction if leg_index % 2 == 0 else base_direction
        search_wz = min(abs(int(cfg.search_wz)), abs(int(cfg.avoid_wz_limit)))
        search_wz = max(1, search_wz) * search_direction
        self._set_avoid_command_memory(0, 0, search_wz)
        wheels = self._wheel_targets(0, 0, search_wz)
        return MotionCommand(
            mode=mode,
            speed=0,
            vx=0,
            vy=0,
            wz=search_wz,
            traffic_light=state.traffic_light,
            reason=f"{reason}|wheel={wheels[0]},{wheels[1]},{wheels[2]},{wheels[3]}",
            command=f"V 0 0 {search_wz}",
            error=0.0,
        )

    def _resume_after_line_search(self, now: float) -> None:
        if self.avoid_search_started <= 0.0:
            return
        paused = max(0.0, now - self.avoid_search_started)
        if self.avoid_phase_started > 0.0:
            self.avoid_phase_started += paused
        if self.avoid_pass_last_update > 0.0:
            self.avoid_pass_last_update = now
        self.avoid_search_started = 0.0

    def _continuous_avoid_command(
        self,
        state: PerceptionState,
        *,
        mode: str,
        vx_target: float,
        vy_target: float,
        wz_target: float,
        reason: str,
        error: float,
    ) -> MotionCommand:
        cfg = self.obstacle_config
        vx = self._slew_value(
            self.avoid_last_vx,
            clamp(vx_target, 0, max(cfg.avoid_vx, cfg.return_vx)),
            cfg.vx_step_limit,
        )
        vy = self._slew_value(
            self.avoid_last_vy,
            clamp(vy_target, -abs(cfg.avoid_vy), abs(cfg.avoid_vy)),
            cfg.vy_step_limit,
        )
        min_lateral = min(abs(int(cfg.min_lateral_vy)), abs(int(cfg.avoid_vy)))
        lateral_required = abs(float(vy_target)) >= min_lateral or (
            mode == "AVOID_SHIFT"
            and abs(float(error)) > max(0.01, float(cfg.single_line_tolerance))
        )
        if (
            min_lateral > 0
            and lateral_required
            and 0 < abs(vy) < min_lateral
            and float(vy) * float(vy_target) > 0.0
        ):
            vy = int(math.copysign(min_lateral, vy_target))
        wz = self._slew_value(
            self.avoid_last_wz,
            clamp(wz_target, -abs(cfg.avoid_wz_limit), abs(cfg.avoid_wz_limit)),
            cfg.wz_step_limit,
        )
        if abs(float(wz_target)) < 0.5:
            wz = 0
        self._set_avoid_command_memory(vx, vy, wz)
        wheels = self._wheel_targets(vx, vy, wz)
        return MotionCommand(
            mode=mode,
            speed=vx,
            vx=vx,
            vy=vy,
            wz=wz,
            traffic_light=state.traffic_light,
            reason=f"{reason}|wheel={wheels[0]},{wheels[1]},{wheels[2]},{wheels[3]}",
            command=f"V {vx} {vy} {wz}",
            error=error,
        )

    @staticmethod
    def _wheel_targets(vx: int, vy: int, wz: int) -> tuple[int, int, int, int]:
        return (
            int(vx) + int(vy) + int(wz),
            int(vx) - int(vy) - int(wz),
            int(vx) - int(vy) + int(wz),
            int(vx) + int(vy) - int(wz),
        )

    @staticmethod
    def _slew_value(current: int, target: float, step: int) -> int:
        target_int = int(round(target))
        max_step = max(1, abs(int(step)))
        delta = target_int - int(current)
        if delta > max_step:
            return int(current) + max_step
        if delta < -max_step:
            return int(current) - max_step
        return target_int

    def _set_avoid_command_memory(self, vx: int, vy: int, wz: int) -> None:
        self.avoid_last_vx = int(vx)
        self.avoid_last_vy = int(vy)
        self.avoid_last_wz = int(wz)

    def _reset_avoidance(self) -> None:
        self.avoid_phase = "TRACK"
        self.avoid_phase_started = 0.0
        self.avoid_dual_since = 0.0
        self.last_avoid_direction = 0
        self.avoid_selected_line = ""
        self.avoid_active_line_role = ""
        self.avoid_width_profile = ()
        self.avoid_last_line_x = None
        self.avoid_last_geometry = None
        self.avoid_clearance_since = 0.0
        self.avoid_pass_progress = 0.0
        self.avoid_pass_target = 0.0
        self.avoid_pass_last_update = 0.0
        self.avoid_initial_distance = "UNKNOWN"
        self.avoid_search_started = 0.0
        self._set_avoid_command_memory(0, 0, 0)

    def _avoid_direction(self, state: PerceptionState) -> int:
        cfg = self.obstacle_config
        obstacle_offset = state.obstacle_center_offset
        if obstacle_offset is None:
            return 0
        if (
            state.image_width
            and state.lane_left_x is not None
            and state.lane_right_x is not None
        ):
            image_width = float(state.image_width)
            obstacle_x = (float(obstacle_offset) + 1.0) * image_width / 2.0
            left_space = max(0.0, obstacle_x - float(state.lane_left_x))
            right_space = max(0.0, float(state.lane_right_x) - obstacle_x)
            gap_margin = image_width * 0.03
            if right_space > left_space + gap_margin:
                return 1
            if left_space > right_space + gap_margin:
                return -1

        lane_offset = state.lane_offset or 0.0
        relative_offset = obstacle_offset - lane_offset
        threshold = max(0.0, float(cfg.side_threshold))
        if relative_offset < -threshold:
            return 1
        if relative_offset > threshold:
            return -1
        if self.last_avoid_direction:
            return self.last_avoid_direction
        default_direction = (cfg.center_default_direction or "").strip().upper()
        if default_direction == "RIGHT":
            return 1
        if default_direction == "LEFT":
            return -1
        return 0

    def _obstacle_stop(
        self,
        state: PerceptionState,
        reason: str,
        reset_direction: bool = True,
    ) -> MotionCommand:
        if reset_direction:
            self.last_avoid_direction = 0
        return MotionCommand(
            mode="OBSTACLE_STOP",
            speed=0.0,
            traffic_light=state.traffic_light,
            reason=reason,
            command="S",
            error=state.obstacle_center_offset or 0.0,
        )

    def _apply_obstacle_watch_limit(self, motion: MotionCommand, state: PerceptionState) -> MotionCommand:
        cfg = self.obstacle_config
        if not cfg.enabled or not state.obstacle_present:
            return motion
        threat = (state.obstacle_threat_level or state.obstacle_state or "CLEAR").upper()
        if threat != "WATCH":
            return motion
        limit = max(0, int(cfg.watch_speed_limit))
        if motion.speed <= limit:
            return motion
        speed = limit
        wz = int(motion.wz or 0)
        return MotionCommand(
            mode=motion.mode,
            speed=speed,
            angle=motion.angle,
            vx=speed,
            vy=motion.vy,
            wz=motion.wz,
            traffic_light=motion.traffic_light,
            reason=f"{motion.reason}|obstacle_watch",
            command=f"V {speed} {int(round(motion.vy))} {wz}",
            error=motion.error,
        )

    def _follow_command(self, state: PerceptionState) -> MotionCommand | None:
        cfg = self.follow_config
        if not cfg.enabled or not state.lead_car_visible:
            return None

        if cfg.stop_on_sight:
            if state.lead_car_confidence < float(cfg.stop_confidence):
                return None
            if state.lead_car_stable_frames < max(1, int(cfg.stop_confirm_frames)):
                return None
            return MotionCommand(
                mode="FOLLOW_STOP",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason="lead_car_visible",
                command="S",
                error=state.lead_car_offset or 0.0,
            )

        distance = (state.lead_car_distance_level or "UNKNOWN").upper()
        if distance == "TOO_CLOSE":
            return MotionCommand(
                mode="FOLLOW_STOP",
                speed=0.0,
                traffic_light=state.traffic_light,
                reason="lead_car_too_close",
                command="S",
                error=state.lead_car_offset or 0.0,
            )

        lead_error = state.lead_car_offset
        lane_error = state.lane_offset if state.line_valid else None
        error = self._follow_error(lead_error, lane_error)
        if error is None:
            return None

        speed = self._follow_speed(distance)
        reason = self._follow_reason(lead_error, lane_error)
        if state.lead_car_lost_frames > 0:
            speed = min(speed, cfg.lost_speed_limit)
            reason = f"{reason}_lost_hold"
        angle_error = int(round(clamp(cfg.kp * error, -cfg.angle_limit, cfg.angle_limit)))
        if abs(angle_error) < cfg.angle_deadband:
            angle_error = 0
        wz = int(round(clamp(angle_error * cfg.vector_kp, -cfg.wz_limit, cfg.wz_limit)))
        return MotionCommand(
            mode="FOLLOW",
            speed=speed,
            angle=angle_error,
            wz=wz,
            traffic_light=state.traffic_light,
            reason=reason,
            command=f"V {speed} 0 {wz}",
            error=error,
        )

    def _follow_error(self, lead_error: float | None, lane_error: float | None) -> float | None:
        cfg = self.follow_config
        mode = (cfg.lateral_mode or "lead_only").lower()
        if mode == "lead_only":
            return lead_error
        if mode == "lane_first":
            if lane_error is not None:
                return lane_error
            return lead_error
        if lead_error is not None and lane_error is not None:
            return cfg.lane_weight * lane_error + cfg.lead_weight * lead_error
        if lead_error is not None:
            return lead_error
        return lane_error

    def _follow_reason(self, lead_error: float | None, lane_error: float | None) -> str:
        mode = (self.follow_config.lateral_mode or "lead_only").lower()
        if mode == "lead_only":
            return "follow_lead_only"
        if mode == "lane_first":
            return "follow_lane_first" if lane_error is not None else "follow_lead_only"
        if lead_error is not None and lane_error is not None:
            return "follow_lane_and_lead"
        if lead_error is not None:
            return "follow_lead_only"
        return "follow_lane_only"

    def _follow_speed(self, distance: str) -> int:
        cfg = self.follow_config
        if distance == "NEAR":
            return cfg.near_speed
        if distance == "MID":
            return cfg.mid_speed
        if distance == "FAR":
            return cfg.far_speed
        return cfg.unknown_speed
