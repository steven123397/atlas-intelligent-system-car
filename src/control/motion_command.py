from __future__ import annotations

from dataclasses import dataclass
from typing import Optional


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


@dataclass
class MotionCommand:
    mode: str = "idle"
    speed: float = 0.0
    steer: float = 0.0
    strafe: float = 0.0
    angle: float = 0.0
    vx: Optional[float] = None
    vy: float = 0.0
    wz: Optional[float] = None
    traffic_light: str = "UNKNOWN"
    reason: str = ""
    command: Optional[str] = None
    error: float = 0.0

    def to_stm32(
        self,
        max_speed_int: int = 800,
        max_turn_angle: int = 45,
        lane_deadband: float = 0.08,
        *,
        use_vector_motion: bool = True,
        vector_kp: float = 8.0,
        vector_wz_limit: int = 400,
        vector_dead_zone: float = 3.0,
    ) -> str:
        if self.command:
            return self.command
        mode = (self.mode or "").lower()
        if mode in {"error", "error_stop", "stop_red", "red_stop", "idle"} or self.traffic_light == "RED":
            return "S"

        if self.speed <= 1.0:
            speed_int = int(round(clamp(self.speed, 0.0, 1.0) * max_speed_int))
        else:
            speed_int = int(round(self.speed))
        speed_int = int(clamp(speed_int, 0, max_speed_int))

        if mode == "avoid" and abs(self.strafe) > lane_deadband:
            strafe_speed = max(1, int(round(abs(self.strafe) * max_speed_int)))
            return f"{'SR' if self.strafe > 0 else 'SL'} {strafe_speed}"

        if mode in {"lane", "go_green", "follow", "track", "yellow_slow", "green_go", "unknown_slow", "line_lost"}:
            if speed_int <= 0:
                return "S"
            if self.wz is not None:
                angle = self.wz
            elif self.angle:
                angle = self.angle
            else:
                angle = clamp(self.steer, -1.0, 1.0) * max_turn_angle
            angle_int = int(round(clamp(angle, -max_turn_angle, max_turn_angle)))
            if use_vector_motion:
                vx = self.vx if self.vx is not None else speed_int
                vx_int = int(round(clamp(vx, -max_speed_int, max_speed_int)))
                vy_int = int(round(clamp(self.vy, -max_speed_int, max_speed_int)))
                if self.wz is not None:
                    wz = int(round(clamp(self.wz, -max_speed_int, max_speed_int)))
                    return f"V {vx_int} {vy_int} {wz}"
                if abs(angle_int) < vector_dead_zone:
                    angle_int = 0
                wz = int(round(clamp(angle_int * vector_kp, -vector_wz_limit, vector_wz_limit)))
                return f"V {vx_int} {vy_int} {wz}"
            return f"T {speed_int} {angle_int}"

        return "S"
