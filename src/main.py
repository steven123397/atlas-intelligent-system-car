from __future__ import annotations

import argparse
import copy
import os
import signal
import sys
import threading
import time
from dataclasses import asdict
from typing import Any, Dict

import cv2
import numpy as np

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(CURRENT_DIR)
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from src.comm.dry_run_comm import DryRunComm
from src.comm.stm32_serial import Stm32Serial
from src.control.control_tick import ControlTick, ControlTickConfig
from src.control.decision import DecisionEngine, FollowControlConfig, ObstacleControlConfig, VisionState
from src.control.motion_command import MotionCommand
from src.control.state import DetectionSnapshot, FramePacket
from src.control.state_estimator import StateEstimator, StateEstimatorConfig
from src.control.tracking_controller import TrackingConfig
from src.utils.config import deep_update, load_yaml_config
from src.utils.logger import setup_logger
from src.utils.runtime_log import RuntimeLogRecord, RuntimeRecorder
from src.vision.frame_source import FrameSource
from src.vision.follow_car import FollowCarRecognizer
from src.vision.lane_detector import LaneDetector, LaneDetectorConfig
from src.vision.obstacle import ObstacleRecognizer
from src.vision.traffic_light import TrafficLightRecognizer
from src.vision.async_yolo import AsyncYoloWorker, VALID_MODES
from src.vision.yolo_postprocess import draw_detections
from src.vision.debug_streamer import DebugStreamer
from src.vision.overlay import draw_lane_overlay, draw_control_overlay, draw_obstacle_overlay, draw_follow_overlay


DEFAULT_CONFIG: Dict[str, Any] = {
    "runtime": {
        "source": "none",
        "input": None,
        "camera_id": 0,
        "max_frames": 0,
        "show": False,
        "save_debug": None,
        "runtime_log": None,
        "web_stream": False,
        "web_port": 8080,
        "web_fps": 15,
        "web_quality": 60,
        "camera_warmup_seconds": 10.0,
    },
    "lane": asdict(LaneDetectorConfig()),
    "model": {
        "path": None,
        "labels": None,
        "class_num": 80,
        "input_width": 640,
        "input_height": 640,
        "conf_thres": 0.25,
        "iou_thres": 0.5,
        "device_id": 0,
        "no_detector_ok": True,
        "default_mode": "MONITOR",
        "async_max_fps": 2.0,
        "mode_file": os.path.join(PROJECT_ROOT, "tmp", "yolo_mode.txt"),
    },
    "control": {
        "speed_scale": 1.0,
        "lane_warmup_stable_frames": 8,
        "lane_warmup_confidence": 0.50,
        "safe_speed": 0.25,
        "max_speed_int": 1000,
        "max_turn_angle": 90,
        "lane_deadband": 0.08,
        "base_speed": 500,
        "yellow_base_speed": 300,
        "unknown_base_speed": 250,
        "min_speed": 180,
        "speed_min": 150,
        "speed_max": 450,
        "kp": 100.0,
        "kd": 8.0,
        "kp_curve_boost": 1.6,
        "kp_low_conf_mult": 0.6,
        "slow_ratio": 0.65,
        "angle_limit": 60,
        "large_error_threshold": 0.25,
        "curve_error_threshold": 0.10,
        "curve_min_angle": 24,
        "curve_boost_full_error": 0.22,
        "curve_hold_time": 0.6,
        "curve_hold_speed": 260,
        "vector_kp": 8.0,
        "wz_limit": 400,
        "vx_straight": 340,
        "vx_small_turn": 300,
        "vx_medium_turn": 240,
        "vx_large_turn": 170,
        "vx_small_angle": 5,
        "vx_medium_angle": 15,
        "vx_large_angle": 30,
        "opposite_error_threshold": 0.08,
        "opposite_error_confirm_frames": 3,
        "strafe_speed": 300,
        "use_strafe_for_large_error": False,
        "large_error_strafe_delay": 0.4,
        "line_lost_search_speed": 180,
        "line_lost_search_angle": 30,
        "line_lost_wz_limit": 160,
        "line_lost_timeout": 0.2,
        "unknown_timeout": 1.0,
        "error_filter_alpha": 0.6,
        "error_filter_alpha_low_conf": 0.35,
        "max_error_step": 0.18,
        "max_error_step_low_conf": 0.10,
        "angle_deadband": 3,
        "angle_rate_limit": 40,
        "wz_rate_limit": 240,
        "speed_rate_limit": 80,
        "low_confidence_threshold": 0.7,
        "frame_stale_timeout": 0.5,
        "perception_stale_timeout": 0.5,
        "send_interval": 0.05,
        "red_stop_interval": 0.3,
        "lane_keepalive_interval": 0.05,
        "lane_speed_delta": 20,
        "lane_angle_delta": 8,
        "control_repeat_interval": 0.05,
        "follow_enabled": True,
        "follow_stop_on_sight": True,
        "follow_stop_confidence": 0.35,
        "follow_stop_confirm_frames": 1,
        "follow_near_speed": 250,
        "follow_mid_speed": 320,
        "follow_far_speed": 420,
        "follow_unknown_speed": 250,
        "follow_lost_speed_limit": 180,
        "follow_kp": 32.0,
        "follow_vector_kp": 8.0,
        "follow_wz_limit": 400,
        "follow_angle_deadband": 3,
        "follow_lane_weight": 0.65,
        "follow_lead_weight": 0.35,
        "follow_angle_limit": 35,
        "follow_lateral_mode": "lead_only",
        "follow_target_distance_min_cm": 25,
        "follow_target_distance_max_cm": 35,
        "obstacle_enabled": True,
        "obstacle_avoid_enabled": True,
        "obstacle_avoid_vx": 180,
        "obstacle_avoid_vy": 180,
        "obstacle_avoid_wz_limit": 120,
        "obstacle_avoid_wz_kp": 160.0,
        "obstacle_watch_speed_limit": 180,
        "obstacle_side_threshold": 0.15,
        "obstacle_confirm_frames": 2,
        "obstacle_center_default_direction": "RIGHT",
        "obstacle_stop_seconds": 0.2,
        "obstacle_shift_seconds": 1.5,
        "obstacle_pass_clear_seconds": 0.7,
        "obstacle_pass_min_seconds": 6.0,
        "obstacle_pass_max_seconds": 35.0,
        "obstacle_return_max_seconds": 5.0,
        "obstacle_center_tolerance": 0.10,
        "obstacle_return_vy": 180,
        "obstacle_single_line_target_ratio": 0.50,
        "obstacle_single_line_tolerance": 0.05,
        "obstacle_single_line_vy_kp": 500.0,
        "obstacle_return_vy_kp": 500.0,
        "obstacle_min_lateral_vy": 70,
        "obstacle_entry_blend_seconds": 0.8,
        "obstacle_return_blend_seconds": 1.0,
        "obstacle_return_vx": 90,
        "obstacle_single_line_heading_kp": 7.0,
        "obstacle_center_heading_tolerance": 8.0,
        "obstacle_vx_step_limit": 18,
        "obstacle_vy_step_limit": 24,
        "obstacle_wz_step_limit": 28,
        "obstacle_clearance_bias": 0.07,
        "obstacle_clearance_stable_seconds": 0.35,
        "obstacle_lane_cache_seconds": 2.0,
        "obstacle_fault_recovery_seconds": 0.5,
        "obstacle_pass_far_multiplier": 1.5,
        "obstacle_pass_mid_multiplier": 1.3,
        "obstacle_pass_near_multiplier": 1.15,
        "obstacle_max_line_jump_ratio": 0.25,
        "obstacle_safe_edge_offset": 0.55,
        "obstacle_pass_progress_scale": 3.0,
    },
    "traffic_light": {
        "stable_frames": 3,
        "hold_frames": 8,
        "min_color_ratio": 0.02,
        "traffic_labels": [
            "traffic_light",
            "traffic light",
            "red_light",
            "yellow_light",
            "green_light",
        ],
    },
    "follow_car": {
        "lead_labels": [
            "lead_car",
        ],
        "min_confidence": 0.25,
        "hold_frames": 3,
        "lost_timeout_frames": 10,
        "lateral_limit": 0.75,
        "min_bottom_ratio": 0.30,
        "max_switch_offset_delta": 0.35,
        "max_switch_area_ratio_delta": 0.12,
        "switch_confirm_frames": 2,
        "distance_hold_frames": 2,
        "mid_height_ratio": 0.12,
        "near_height_ratio": 0.32,
        "too_close_height_ratio": 0.52,
        "mid_area_ratio": 0.02,
        "near_area_ratio": 0.10,
        "too_close_area_ratio": 0.22,
    },
    "obstacle": {
        "enabled": True,
        "labels": [
            "obstacle",
        ],
        "min_confidence": 0.30,
        "hold_frames": 3,
        "lateral_limit": 0.95,
        "corridor_half_width": 0.45,
        "roi_bottom_min_ratio": 0.45,
        "side_threshold": 0.15,
        "mid_height_ratio": 0.16,
        "near_height_ratio": 0.30,
        "too_close_height_ratio": 0.48,
        "mid_area_ratio": 0.025,
        "near_area_ratio": 0.10,
        "too_close_area_ratio": 0.22,
        "critical_bottom_ratio": 0.82,
    },
    "serial": {
        "comm": "dry-run",
        "device": "/dev/ttyUSB0",
        "baudrate": 115200,
        "read_timeout": 0.1,
        "min_send_interval": 0.05,
        "heartbeat_interval": 0.2,
        "motion_test_delay": 0.3,
        "motion_mode": "RC",
        "startup_test": True,
    },
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Atlas intelligent car upper-computer")
    parser.add_argument("--config", default=os.path.join(PROJECT_ROOT, "config.yaml"))
    parser.add_argument("--source", choices=["image", "video", "camera", "none"])
    parser.add_argument("--input")
    parser.add_argument("--camera-id", type=int)
    parser.add_argument("--max-frames", type=int)
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--save-debug")
    parser.add_argument("--runtime-log")
    parser.add_argument("--web-stream", action="store_true")
    parser.add_argument("--web-port", type=int)
    parser.add_argument("--web-fps", type=float)

    parser.add_argument("--model")
    parser.add_argument("--labels")
    parser.add_argument("--class-num", type=int)
    parser.add_argument("--conf-thres", type=float)
    parser.add_argument("--iou-thres", type=float)
    parser.add_argument("--input-width", type=int)
    parser.add_argument("--input-height", type=int)
    parser.add_argument("--no-detector-ok", action="store_true")
    parser.add_argument("--disable-detector", action="store_true")

    parser.add_argument("--comm", choices=["dry-run", "serial"])
    parser.add_argument("--serial")
    parser.add_argument("--baudrate", type=int)
    parser.add_argument("--read-timeout", type=float)
    parser.add_argument("--serial-test", action="store_true")
    parser.add_argument("--motion-test", action="store_true")
    parser.add_argument("--send")

    parser.add_argument("--safe-speed", type=float)
    parser.add_argument("--max-speed-int", type=int)
    parser.add_argument("--max-turn-angle", type=int)
    parser.add_argument("--lane-deadband", type=float)
    parser.add_argument("--speed-scale", type=float, help="Speed multiplier for auto-tracking (1.0 = default, 1.2 = 20%% faster, etc.)")
    return parser.parse_args()


def build_config(args: argparse.Namespace) -> Dict[str, Any]:
    cfg = deep_update(copy.deepcopy(DEFAULT_CONFIG), load_yaml_config(args.config))

    overrides: Dict[str, Dict[str, Any]] = {
        "runtime": {},
        "model": {},
        "control": {},
        "serial": {},
    }
    if args.source is not None:
        overrides["runtime"]["source"] = args.source
    if args.input is not None:
        overrides["runtime"]["input"] = args.input
    if args.camera_id is not None:
        overrides["runtime"]["camera_id"] = args.camera_id
    if args.max_frames is not None:
        overrides["runtime"]["max_frames"] = args.max_frames
    if args.show:
        overrides["runtime"]["show"] = True
    if args.save_debug is not None:
        overrides["runtime"]["save_debug"] = args.save_debug
    if args.runtime_log is not None:
        overrides["runtime"]["runtime_log"] = args.runtime_log
    if args.web_stream:
        overrides["runtime"]["web_stream"] = True
    if args.web_port is not None:
        overrides["runtime"]["web_port"] = args.web_port
    if args.web_fps is not None:
        overrides["runtime"]["web_fps"] = args.web_fps

    if args.model is not None:
        overrides["model"]["path"] = args.model
    if args.labels is not None:
        overrides["model"]["labels"] = args.labels
    if args.class_num is not None:
        overrides["model"]["class_num"] = args.class_num
    if args.conf_thres is not None:
        overrides["model"]["conf_thres"] = args.conf_thres
    if args.iou_thres is not None:
        overrides["model"]["iou_thres"] = args.iou_thres
    if args.input_width is not None:
        overrides["model"]["input_width"] = args.input_width
    if args.input_height is not None:
        overrides["model"]["input_height"] = args.input_height
    if args.no_detector_ok:
        overrides["model"]["no_detector_ok"] = True
    if args.disable_detector:
        overrides["model"]["enabled"] = False
        overrides["model"]["path"] = None
        overrides["model"]["no_detector_ok"] = True

    if args.comm is not None:
        overrides["serial"]["comm"] = args.comm
    if args.serial is not None:
        overrides["serial"]["device"] = args.serial
    if args.baudrate is not None:
        overrides["serial"]["baudrate"] = args.baudrate
    if args.read_timeout is not None:
        overrides["serial"]["read_timeout"] = args.read_timeout

    if args.safe_speed is not None:
        overrides["control"]["safe_speed"] = args.safe_speed
    if args.max_speed_int is not None:
        overrides["control"]["max_speed_int"] = args.max_speed_int
    if args.max_turn_angle is not None:
        overrides["control"]["max_turn_angle"] = args.max_turn_angle
        overrides["control"]["angle_limit"] = args.max_turn_angle
    if args.lane_deadband is not None:
        overrides["control"]["lane_deadband"] = args.lane_deadband
    if args.speed_scale is not None:
        overrides["control"]["speed_scale"] = args.speed_scale

    return deep_update(cfg, {key: value for key, value in overrides.items() if value})


def read_yolo_mode(model_cfg: Dict[str, Any]) -> str:
    default_mode = str(model_cfg.get("default_mode", "MONITOR")).strip().upper()
    if default_mode not in VALID_MODES:
        default_mode = "MONITOR"
    path = str(model_cfg.get("mode_file") or "").strip()
    if not path:
        return default_mode
    try:
        value = open(path, "r", encoding="utf-8").read().strip().upper()
    except OSError:
        return default_mode
    return value if value in VALID_MODES else default_mode


def make_comm(cfg: Dict[str, Any]):
    serial_cfg = cfg["serial"]
    if serial_cfg["comm"] == "serial":
        return Stm32Serial(
            device=serial_cfg["device"],
            baudrate=int(serial_cfg["baudrate"]),
            read_timeout=float(serial_cfg["read_timeout"]),
            min_send_interval=float(serial_cfg.get("min_send_interval", 0.05)),
        )
    return DryRunComm(min_send_interval=float(serial_cfg.get("min_send_interval", 0.05)))


def make_lane_detector(cfg: Dict[str, Any]) -> LaneDetector:
    """Build the Legacy Band detector from deployable YAML configuration."""
    defaults = asdict(LaneDetectorConfig())
    lane_cfg = cfg.get("lane", {})
    values = {key: lane_cfg[key] for key in defaults if key in lane_cfg}
    return LaneDetector(config=LaneDetectorConfig(**values))


def make_tracking_config(cfg: Dict[str, Any]) -> TrackingConfig:
    control = cfg["control"]
    return TrackingConfig(
        speed_scale=float(control.get("speed_scale", 1.0)),
        base_speed=int(control["base_speed"]),
        yellow_base_speed=int(control["yellow_base_speed"]),
        unknown_base_speed=int(control["unknown_base_speed"]),
        min_speed=int(control["min_speed"]),
        speed_min=int(control["speed_min"]),
        speed_max=int(control["speed_max"]),
        kp=float(control["kp"]),
        kd=float(control["kd"]),
        kp_curve_boost=float(control.get("kp_curve_boost", 1.6)),
        kp_low_conf_mult=float(control.get("kp_low_conf_mult", 0.6)),
        slow_ratio=float(control["slow_ratio"]),
        angle_limit=int(control["angle_limit"]),
        large_error_threshold=float(control["large_error_threshold"]),
        curve_error_threshold=float(control.get("curve_error_threshold", 0.10)),
        curve_min_angle=int(control.get("curve_min_angle", 24)),
        curve_boost_full_error=float(control.get("curve_boost_full_error", 0.22)),
        curve_hold_time=float(control.get("curve_hold_time", 0.6)),
        curve_hold_speed=int(control.get("curve_hold_speed", 260)),
        vector_kp=float(control.get("vector_kp", 8.0)),
        wz_limit=int(control.get("wz_limit", 400)),
        vx_straight=int(control.get("vx_straight", 340)),
        vx_small_turn=int(control.get("vx_small_turn", 300)),
        vx_medium_turn=int(control.get("vx_medium_turn", 240)),
        vx_large_turn=int(control.get("vx_large_turn", 170)),
        vx_small_angle=int(control.get("vx_small_angle", 5)),
        vx_medium_angle=int(control.get("vx_medium_angle", 15)),
        vx_large_angle=int(control.get("vx_large_angle", 30)),
        opposite_error_threshold=float(control.get("opposite_error_threshold", 0.08)),
        opposite_error_confirm_frames=int(control.get("opposite_error_confirm_frames", 3)),
        strafe_speed=int(control["strafe_speed"]),
        use_strafe_for_large_error=bool(control.get("use_strafe_for_large_error", False)),
        large_error_strafe_delay=float(control.get("large_error_strafe_delay", 0.4)),
        line_lost_search_speed=int(control["line_lost_search_speed"]),
        line_lost_search_angle=int(control.get("line_lost_search_angle", 18)),
        line_lost_wz_limit=int(control.get("line_lost_wz_limit", 160)),
        line_lost_timeout=float(control["line_lost_timeout"]),
        unknown_timeout=0.0,
        error_filter_alpha=float(control.get("error_filter_alpha", 0.45)),
        error_filter_alpha_low_conf=float(control.get("error_filter_alpha_low_conf", 0.35)),
        max_error_step=float(control.get("max_error_step", 0.12)),
        max_error_step_low_conf=float(control.get("max_error_step_low_conf", 0.10)),
        angle_deadband=int(control.get("angle_deadband", 3)),
        angle_rate_limit=int(control.get("angle_rate_limit", 40)),
        wz_rate_limit=int(control.get("wz_rate_limit", 240)),
        speed_rate_limit=int(control.get("speed_rate_limit", 80)),
        low_confidence_threshold=float(control.get("low_confidence_threshold", 0.7)),
        low_confidence_speed_limit=int(control.get("low_confidence_speed_limit", 220)),
        low_confidence_wz_limit=int(control.get("low_confidence_wz_limit", 260)),
    )


def make_state_estimator_config(cfg: Dict[str, Any]) -> StateEstimatorConfig:
    control = cfg["control"]
    return StateEstimatorConfig(
        unknown_hold_ms=int(float(control["unknown_timeout"]) * 1000),
        frame_stale_ms=int(float(control.get("frame_stale_timeout", 0.5)) * 1000),
        perception_stale_ms=int(float(control.get("perception_stale_timeout", 0.5)) * 1000),
        line_lost_timeout_ms=int(float(control["line_lost_timeout"]) * 1000),
    )


def make_control_tick_config(cfg: Dict[str, Any]) -> ControlTickConfig:
    control = cfg["control"]
    return ControlTickConfig(
        send_interval=float(control.get("send_interval", 0.1)),
        red_stop_interval=float(control.get("red_stop_interval", 0.3)),
        lane_keepalive_interval=float(control.get("lane_keepalive_interval", 0.25)),
        lane_speed_delta=int(control.get("lane_speed_delta", 25)),
        lane_angle_delta=int(control.get("lane_angle_delta", 3)),
    )


def make_follow_control_config(cfg: Dict[str, Any]) -> FollowControlConfig:
    control = cfg["control"]
    return FollowControlConfig(
        enabled=bool(control.get("follow_enabled", True)),
        stop_on_sight=bool(control.get("follow_stop_on_sight", True)),
        stop_confidence=float(control.get("follow_stop_confidence", 0.35)),
        stop_confirm_frames=int(control.get("follow_stop_confirm_frames", 1)),
        speed_scale=float(control.get("speed_scale", 1.0)),
        near_speed=int(control.get("follow_near_speed", 250)),
        mid_speed=int(control.get("follow_mid_speed", 320)),
        far_speed=int(control.get("follow_far_speed", 420)),
        unknown_speed=int(control.get("follow_unknown_speed", 250)),
        lost_speed_limit=int(control.get("follow_lost_speed_limit", 180)),
        kp=float(control.get("follow_kp", 32.0)),
        vector_kp=float(control.get("follow_vector_kp", control.get("vector_kp", 8.0))),
        wz_limit=int(control.get("follow_wz_limit", control.get("wz_limit", 400))),
        angle_deadband=int(control.get("follow_angle_deadband", control.get("angle_deadband", 3))),
        lane_weight=float(control.get("follow_lane_weight", 0.65)),
        lead_weight=float(control.get("follow_lead_weight", 0.35)),
        angle_limit=int(control.get("follow_angle_limit", control.get("angle_limit", 35))),
        lateral_mode=str(control.get("follow_lateral_mode", "lead_only")),
        target_distance_min_cm=int(control.get("follow_target_distance_min_cm", 25)),
        target_distance_max_cm=int(control.get("follow_target_distance_max_cm", 35)),
    )


def make_obstacle_control_config(cfg: Dict[str, Any]) -> ObstacleControlConfig:
    control = cfg["control"]
    return ObstacleControlConfig(
        enabled=bool(control.get("obstacle_enabled", True)),
        avoid_enabled=bool(control.get("obstacle_avoid_enabled", True)),
        avoid_vx=int(control.get("obstacle_avoid_vx", 180)),
        avoid_vy=int(control.get("obstacle_avoid_vy", 180)),
        avoid_wz_limit=int(control.get("obstacle_avoid_wz_limit", 120)),
        avoid_wz_kp=float(control.get("obstacle_avoid_wz_kp", 160.0)),
        watch_speed_limit=int(control.get("obstacle_watch_speed_limit", 180)),
        side_threshold=float(control.get("obstacle_side_threshold", 0.15)),
        confirm_frames=int(control.get("obstacle_confirm_frames", 2)),
        center_default_direction=str(control.get("obstacle_center_default_direction", "RIGHT")),
        stop_seconds=float(control.get("obstacle_stop_seconds", 0.2)),
        shift_seconds=float(control.get("obstacle_shift_seconds", 1.5)),
        pass_clear_seconds=float(control.get("obstacle_pass_clear_seconds", 0.7)),
        pass_min_seconds=float(control.get("obstacle_pass_min_seconds", 6.0)),
        pass_max_seconds=float(control.get("obstacle_pass_max_seconds", 35.0)),
        return_max_seconds=float(control.get("obstacle_return_max_seconds", 5.0)),
        center_tolerance=float(control.get("obstacle_center_tolerance", 0.10)),
        return_vy=int(control.get("obstacle_return_vy", 180)),
        single_line_target_ratio=float(control.get("obstacle_single_line_target_ratio", 0.50)),
        single_line_tolerance=float(control.get("obstacle_single_line_tolerance", 0.05)),
        single_line_vy_kp=float(control.get("obstacle_single_line_vy_kp", 500.0)),
        return_vy_kp=float(control.get("obstacle_return_vy_kp", 500.0)),
        min_lateral_vy=int(control.get("obstacle_min_lateral_vy", 70)),
        entry_blend_seconds=float(control.get("obstacle_entry_blend_seconds", 0.8)),
        return_blend_seconds=float(control.get("obstacle_return_blend_seconds", 1.0)),
        return_vx=int(control.get("obstacle_return_vx", 90)),
        single_line_heading_kp=float(control.get("obstacle_single_line_heading_kp", 7.0)),
        center_heading_tolerance=float(control.get("obstacle_center_heading_tolerance", 8.0)),
        vx_step_limit=int(control.get("obstacle_vx_step_limit", 18)),
        vy_step_limit=int(control.get("obstacle_vy_step_limit", 24)),
        wz_step_limit=int(control.get("obstacle_wz_step_limit", 28)),
        clearance_bias=float(control.get("obstacle_clearance_bias", 0.07)),
        clearance_stable_seconds=float(
            control.get("obstacle_clearance_stable_seconds", 0.35)
        ),
        lane_cache_seconds=float(control.get("obstacle_lane_cache_seconds", 2.0)),
        fault_recovery_seconds=float(
            control.get("obstacle_fault_recovery_seconds", 0.5)
        ),
        pass_far_multiplier=float(
            control.get("obstacle_pass_far_multiplier", 1.5)
        ),
        pass_mid_multiplier=float(
            control.get("obstacle_pass_mid_multiplier", 1.3)
        ),
        pass_near_multiplier=float(
            control.get("obstacle_pass_near_multiplier", 1.15)
        ),
        max_line_jump_ratio=float(
            control.get("obstacle_max_line_jump_ratio", 0.25)
        ),
        safe_edge_offset=float(control.get("obstacle_safe_edge_offset", 0.55)),
        pass_progress_scale=float(
            control.get("obstacle_pass_progress_scale", 3.0)
        ),
    )


def is_unsafe_serial_status(status: str) -> bool:
    return status in {"ERR", "timeout", "UNKNOWN"}


def command_requires_motion_mode(command: str) -> bool:
    stripped = command.strip()
    if not stripped:
        return False
    head = stripped.split(None, 1)[0].upper()
    return head in {"F", "B", "SL", "SR", "T", "S", "V", "W"}


def send_safe_stop(comm, logger, reason: str) -> None:
    try:
        result = comm.send_line("S")
        logger.info("%s -> TX=S status=%s RX=%s", reason, result.status, result.line)
    except Exception as exc:
        logger.warning("%s -> failed to send S: %s", reason, exc)


def send_and_log(comm, logger, command: str, label: str):
    result = comm.send_line(command)
    logger.info("%s TX=%s status=%s RX=%s", label, command, result.status, result.line)
    if is_unsafe_serial_status(result.status) and command.strip().upper() != "S":
        logger.warning("%s unsafe serial status=%s, entering safe stop", label, result.status)
        send_safe_stop(comm, logger, "unsafe_serial")
    return result


class HeartbeatSender:
    def __init__(self, comm, logger, interval: float = 0.2, start_seq: int = 2):
        self.comm = comm
        self.logger = logger
        self.interval = max(0.05, float(interval))
        self.seq = int(start_seq)
        self.failed = False
        self.error = ""
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="stm32-heartbeat", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=self.interval + 0.5)
            self._thread = None

    def _run(self) -> None:
        while not self._stop_event.wait(self.interval):
            command = f"HB {self.seq}"
            try:
                result = self.comm.send_line(command)
            except Exception as exc:
                self.failed = True
                self.error = str(exc)
                self.logger.warning("heartbeat failed: %s", exc)
                return
            if is_unsafe_serial_status(result.status):
                self.failed = True
                self.error = result.line or result.status
                self.logger.warning("heartbeat TX=%s status=%s RX=%s", command, result.status, result.line)
                return
            self.logger.debug("heartbeat TX=%s status=%s RX=%s", command, result.status, result.line)
            self.seq += 1


class ControlCommandRepeater:
    def __init__(self, comm, logger, interval: float = 0.05):
        self.comm = comm
        self.logger = logger
        self.interval = max(0.05, float(interval))
        self.failed = False
        self.error = ""
        self._latest: str | None = None
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="stm32-control-repeat", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=self.interval + 0.5)
            self._thread = None

    def update(self, command: str) -> None:
        with self._lock:
            self._latest = " ".join(command.strip().upper().split())

    def clear(self) -> None:
        with self._lock:
            self._latest = None

    def _current(self) -> str | None:
        with self._lock:
            return self._latest

    def _run(self) -> None:
        while not self._stop_event.wait(self.interval):
            command = self._current()
            if not command:
                continue
            try:
                result = self.comm.send_line(command)
            except Exception as exc:
                self.failed = True
                self.error = str(exc)
                self.logger.warning("control repeat failed: %s", exc)
                return
            if is_unsafe_serial_status(result.status):
                self.failed = True
                self.error = result.line or result.status
                self.logger.warning("control-repeat TX=%s status=%s RX=%s", command, result.status, result.line)
                return
            self.logger.debug("control-repeat TX=%s status=%s RX=%s", command, result.status, result.line)


def start_heartbeat_if_needed(comm, logger, cfg: Dict[str, Any]) -> HeartbeatSender | None:
    serial_cfg = cfg["serial"]
    motion_mode = str(serial_cfg.get("motion_mode", "RC")).strip().upper()
    if motion_mode != "RC":
        return None
    interval = float(serial_cfg.get("heartbeat_interval", 0.2))
    if interval <= 0:
        return None
    heartbeat = HeartbeatSender(comm, logger, interval=interval)
    heartbeat.start()
    return heartbeat


def start_control_repeater_if_needed(comm, logger, cfg: Dict[str, Any]) -> ControlCommandRepeater | None:
    interval = float(cfg["control"].get("control_repeat_interval", 0.0))
    if interval <= 0:
        return None
    repeater = ControlCommandRepeater(comm, logger, interval=interval)
    repeater.start()
    return repeater


def can_repeat_motion_command(command: str, motion: MotionCommand) -> bool:
    mode = (motion.mode or "").upper()
    if mode not in {"TRACK", "GREEN_GO", "YELLOW_SLOW", "UNKNOWN_SLOW", "LINE_LOST", "FOLLOW", "AVOID"}:
        return False
    return command.strip().upper().startswith("V ")


def enter_test_mode(comm, logger) -> bool:
    result = send_and_log(comm, logger, "MODE TEST", "motion-init")
    return result.ok


def run_startup_checks_if_needed(comm, logger, cfg: Dict[str, Any]) -> bool:
    serial_cfg = cfg["serial"]
    if not bool(serial_cfg.get("startup_test", True)):
        return True
    return run_command_sequence_open(comm, logger, ("PING", "ST"), "startup-check") == 0


def enter_rc_mode(comm, logger, cfg: Dict[str, Any]) -> bool:
    if not run_startup_checks_if_needed(comm, logger, cfg):
        return False
    for command in ("MODE RC", "ARM", "HB 1"):
        result = send_and_log(comm, logger, command, "motion-init")
        if not result.ok:
            return False
    return True


def enter_serial_mode_if_needed(comm, logger, cfg: Dict[str, Any]) -> bool:
    serial_cfg = cfg["serial"]
    motion_mode = str(serial_cfg.get("motion_mode", "RC")).strip().upper()
    if motion_mode in {"", "NONE"}:
        return True
    if motion_mode == "RC":
        return enter_rc_mode(comm, logger, cfg)
    if motion_mode == "TEST":
        return enter_test_mode(comm, logger)
    if motion_mode == "SAFE":
        result = send_and_log(comm, logger, "MODE SAFE", "motion-init")
        return result.ok
    logger.warning("unsupported serial motion_mode=%s", motion_mode)
    return False


def leave_serial_mode_if_needed(comm, logger, cfg: Dict[str, Any]) -> None:
    serial_cfg = cfg["serial"]
    motion_mode = str(serial_cfg.get("motion_mode", "RC")).strip().upper()
    if motion_mode == "RC":
        send_and_log(comm, logger, "DISARM", "motion-exit")
    elif motion_mode == "TEST":
        send_and_log(comm, logger, "DISARM", "motion-exit")
        send_and_log(comm, logger, "MODE SAFE", "motion-exit")


def warm_up_detector_if_needed(detector, cfg: Dict[str, Any], logger) -> None:
    if detector is None or not getattr(detector, "enabled", False):
        return
    model_cfg = cfg["model"]
    height = int(model_cfg["input_height"])
    width = int(model_cfg["input_width"])
    frame = np.zeros((height, width, 3), dtype=np.uint8)
    t0 = time.time()
    try:
        detections = detector.detect(frame)
    except Exception:
        logger.exception("detector warm-up failed")
        raise
    logger.info("detector warm-up detections=%d latency_ms=%.3f", len(detections), (time.time() - t0) * 1000.0)


def run_command_sequence_open(comm, logger, commands: tuple[str, ...], label: str, delay: float = 0.0) -> int:
    for command in commands:
        result = send_and_log(comm, logger, command, label)
        if is_unsafe_serial_status(result.status):
            return 1
        if delay > 0:
            time.sleep(delay)
    return 0


def run_command_sequence(comm, logger, commands: tuple[str, ...], label: str, delay: float = 0.0) -> int:
    comm.open()
    try:
        return run_command_sequence_open(comm, logger, commands, label, delay)
    finally:
        comm.close()


def run_mode_test_sequence(comm, logger) -> int:
    comm.open()
    try:
        if not enter_test_mode(comm, logger):
            return 1
        return run_command_sequence_open(comm, logger, ("F 300", "S"), "mode-test", delay=0.2)
    finally:
        send_safe_stop(comm, logger, "mode-test_exit")
        send_and_log(comm, logger, "DISARM", "mode-test_exit")
        send_and_log(comm, logger, "MODE SAFE", "mode-test_exit")
        comm.close()


def run_serial_test(comm, logger) -> int:
    return run_command_sequence(comm, logger, ("PING", "ST", "S"), "serial-test")


def run_motion_test(comm, logger, delay: float) -> int:
    comm.open()
    try:
        if not enter_test_mode(comm, logger):
            return 1
        return run_command_sequence_open(
            comm,
            logger,
            (
                "F 300",
                "S",
                "B 300",
                "S",
                "SR 300",
                "S",
                "SL 300",
                "S",
                "V 300 0 0",
                "S",
                "V -300 0 0",
                "S",
                "V 0 -300 0",
                "S",
                "V 0 300 0",
                "S",
                "V 300 0 -100",
                "S",
                "V 300 0 100",
                "S",
                "V 0 0 0",
                "S",
            ),
            "motion-test",
            delay=delay,
        )
    finally:
        send_safe_stop(comm, logger, "motion-test_exit")
        send_and_log(comm, logger, "DISARM", "motion-test_exit")
        send_and_log(comm, logger, "MODE SAFE", "motion-test_exit")
        comm.close()


def run_single_send(comm, logger, command: str) -> int:
    comm.open()
    try:
        if command_requires_motion_mode(command):
            if not enter_test_mode(comm, logger):
                return 1
        result = send_and_log(comm, logger, command, "send")
        return 0 if result.ok else 1
    finally:
        send_safe_stop(comm, logger, "send_exit")
        if command_requires_motion_mode(command):
            send_and_log(comm, logger, "DISARM", "send_exit")
            send_and_log(comm, logger, "MODE SAFE", "send_exit")
        comm.close()


def main() -> int:
    args = parse_args()
    cfg = build_config(args)
    logger = setup_logger()
    stop_requested = False

    def handle_stop(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, handle_stop)
    signal.signal(signal.SIGTERM, handle_stop)

    logger.info("project root: %s", PROJECT_ROOT)
    logger.info("source=%s input=%s comm=%s", cfg["runtime"]["source"], cfg["runtime"]["input"], cfg["serial"]["comm"])
    recorder = RuntimeRecorder(logger, cfg["runtime"].get("runtime_log"))

    comm = make_comm(cfg)
    if args.serial_test:
        return run_serial_test(comm, logger)
    if args.motion_test:
        return run_motion_test(comm, logger, delay=float(cfg["serial"].get("motion_test_delay", 0.3)))
    if args.send:
        return run_single_send(comm, logger, args.send)

    detector_worker = None
    source = None
    streamer = None
    comm_open = False
    heartbeat = None
    control_repeater = None

    max_frames = int(cfg["runtime"]["max_frames"] or 0)
    frame_count = 0
    try:
        model_cfg = cfg["model"]
        detector_enabled = bool(model_cfg.get("enabled", True))
        detector_worker = AsyncYoloWorker(model_cfg, logger) if detector_enabled else None
        traffic = TrafficLightRecognizer(**cfg["traffic_light"])
        follow_car = FollowCarRecognizer(**cfg["follow_car"])
        obstacle = ObstacleRecognizer(**cfg["obstacle"])
        lane = make_lane_detector(cfg)
        state_estimator = StateEstimator(make_state_estimator_config(cfg))
        control_tick = ControlTick(make_control_tick_config(cfg))
        decision = DecisionEngine(
            safe_speed=float(cfg["control"]["safe_speed"]),
            lane_deadband=float(cfg["control"]["lane_deadband"]),
            tracking_config=make_tracking_config(cfg),
            follow_config=make_follow_control_config(cfg),
            obstacle_config=make_obstacle_control_config(cfg),
        )
        source = FrameSource(
            source=cfg["runtime"]["source"],
            input_path=cfg["runtime"]["input"],
            camera_id=int(cfg["runtime"]["camera_id"]),
        )
        if cfg["runtime"]["source"] == "camera":
            warmup_seconds = max(0.0, float(cfg["runtime"].get("camera_warmup_seconds", 5.0)))
            warmup_deadline = time.monotonic() + warmup_seconds
            warmup_frames = 0
            while time.monotonic() < warmup_deadline:
                warmup_ok, warmup_frame = source.read()
                if not warmup_ok or warmup_frame is None:
                    time.sleep(0.02)
                    continue
                warmup_frames += 1
            lane.reset()
            logger.info("camera warm-up complete: %.1fs, %d frames", warmup_seconds, warmup_frames)
        if bool(cfg["runtime"].get("web_stream", False)):
            streamer = DebugStreamer(
                port=int(cfg["runtime"].get("web_port", 8080)),
                fps_target=float(cfg["runtime"].get("web_fps", 15)),
                quality=int(cfg["runtime"].get("web_quality", 60)),
            )
            streamer.start()
            logger.info("web stream started on port %d", streamer.port)

        comm.open()
        comm_open = True
        if not enter_serial_mode_if_needed(comm, logger, cfg):
            return 1
        heartbeat = start_heartbeat_if_needed(comm, logger, cfg)
        control_repeater = start_control_repeater_if_needed(comm, logger, cfg)

        last_detection_generation = -1
        lane_warmup_count = 0
        lane_warmup_ready = False
        perception_mode = "OFF"
        detection_snapshot = DetectionSnapshot(detections=[])
        traffic_state = "UNKNOWN"
        traffic_raw = "UNKNOWN"
        lead_car_state = follow_car.update(np.zeros((2, 2, 3), dtype=np.uint8), [])
        obstacle_state = obstacle.update(np.zeros((2, 2, 3), dtype=np.uint8), [])

        while not stop_requested:
            if heartbeat is not None and heartbeat.failed:
                logger.warning("heartbeat failure, entering safe stop: %s", heartbeat.error)
                return 1
            if control_repeater is not None and control_repeater.failed:
                logger.warning("control repeat failure, entering safe stop: %s", control_repeater.error)
                return 1
            ok, frame = source.read()
            if not ok or frame is None:
                t0 = time.time()
                state = VisionState(frame_ok=False)
                command = decision.decide(state)
                text = command.to_stm32(max_turn_angle=int(cfg["control"]["angle_limit"]))
                if control_repeater is not None:
                    control_repeater.clear()
                result = send_and_log(comm, logger, text, "frame end/error")
                logger.info("frame end/error -> TX=%s status=%s RX=%s", text, result.status, result.line)
                recorder.record(
                    RuntimeLogRecord(
                        frame_id=frame_count,
                        timestamp_ms=int(time.time() * 1000),
                        source=str(cfg["runtime"]["source"]),
                        behavior_mode=command.mode,
                        motion_command=text,
                        serial_tx=text,
                        serial_status=result.status,
                        serial_rx=result.line,
                        latency_ms=round((time.time() - t0) * 1000.0, 3),
                        event="frame_end",
                        reason=command.reason,
                    )
                )
                break

            t0 = time.time()
            frame_packet = FramePacket.create(
                frame_id=frame_count,
                source=str(cfg["runtime"]["source"]),
                image=frame,
            )
            perception_mode = read_yolo_mode(model_cfg) if detector_worker is not None else "OFF"
            if detector_worker is not None:
                detector_worker.set_mode(perception_mode)
                detector_worker.submit(frame_packet.image)
                yolo_result = detector_worker.latest()
                detection_snapshot = DetectionSnapshot(
                    detections=yolo_result.detections,
                    latency_ms=round(float(yolo_result.latency_ms), 3),
                )
                if yolo_result.generation != last_detection_generation:
                    last_detection_generation = yolo_result.generation
                    traffic_state = traffic.update(frame_packet.image, detection_snapshot.detections)
                    traffic_raw = getattr(traffic, "last_instant", traffic_state)
                    lead_car_state = follow_car.update(frame_packet.image, detection_snapshot.detections)
                    obstacle_state = obstacle.update(frame_packet.image, detection_snapshot.detections)
            else:
                yolo_result = None
                detection_snapshot = DetectionSnapshot(detections=[])
            lane_offset = lane.detect(frame_packet.image)
            lane_confidence = getattr(lane, "confidence", 0.0)
            lane_type = getattr(lane, "line_type", "unknown")
            lane_left = getattr(lane, "left_x", None)
            lane_right = getattr(lane, "right_x", None)
            lane_debug = getattr(lane, "last_debug", None)
            lane_width = getattr(lane_debug, "lane_width", None)
            lane_reason = str(getattr(lane_debug, "reason", "") or "")
            lane_rejected_votes = int(getattr(lane_debug, "rejected_votes", 0) or 0)
            lane_left_curve = getattr(lane_debug, "left_curve", None)
            lane_right_curve = getattr(lane_debug, "right_curve", None)
            lane_center_curve = getattr(lane_debug, "center_curve", None)
            lane_control_x = getattr(lane_debug, "control_x", None)
            lane_control_y = getattr(lane_debug, "control_y", None)
            behavior_active = perception_mode == "ACTIVE"
            state = state_estimator.update(
                frame=frame_packet,
                detection=detection_snapshot,
                traffic_light=traffic_state if behavior_active else "UNKNOWN",
                lane_offset=lane_offset,
                image_width=int(frame_packet.image.shape[1]),
                lane_type=lane_type,
                lane_reason=lane_reason,
                lane_left_x=lane_left,
                lane_right_x=lane_right,
                lane_left_curve=tuple(getattr(lane_left_curve, "points", ()) or ()),
                lane_right_curve=tuple(getattr(lane_right_curve, "points", ()) or ()),
                lane_center_curve=tuple(getattr(lane_center_curve, "points", ()) or ()),
                traffic_confidence=0.0,
                lane_confidence=lane_confidence,
                lead_car_state=lead_car_state if behavior_active else None,
                obstacle_state=obstacle_state if behavior_active else None,
            )
            if not lane_warmup_ready:
                stable_lane = (
                    lane_offset is not None
                    and lane_type != "unreliable"
                    and float(lane_confidence) >= float(cfg["control"].get("lane_warmup_confidence", 0.50))
                )
                lane_warmup_count = lane_warmup_count + 1 if stable_lane else 0
                lane_warmup_ready = lane_warmup_count >= int(
                    cfg["control"].get("lane_warmup_stable_frames", 10)
                )
            yolo_fresh = bool(
                yolo_result is not None
                and yolo_result.ready
                and not yolo_result.error
                and time.monotonic() - yolo_result.timestamp <= 1.2
            )
            if not lane_warmup_ready:
                motion = MotionCommand(mode="ERROR_STOP", command="S", reason="lane_warmup")
            elif behavior_active and not yolo_fresh:
                motion = MotionCommand(mode="ERROR_STOP", command="S", reason="yolo_not_ready")
            else:
                motion = decision.decide(state)
            text = motion.to_stm32(max_turn_angle=int(cfg["control"]["angle_limit"]))
            if control_repeater is not None:
                if can_repeat_motion_command(text, motion):
                    control_repeater.update(text)
                else:
                    control_repeater.clear()

            tick = control_tick.evaluate(text, motion)
            if tick.should_send:
                result = send_and_log(comm, logger, text, "control")
                decision.set_comm_error(is_unsafe_serial_status(result.status))
                if is_unsafe_serial_status(result.status):
                    return 1
                control_tick.mark_sent(text)
                rx_text = result.line
                tx_status = result.status
            else:
                rx_text = ""
                tx_status = tick.tx_status

            elapsed = max(1e-6, time.time() - t0)
            recorder.record(
                RuntimeLogRecord(
                    frame_id=frame_count,
                    timestamp_ms=int(time.time() * 1000),
                    source=str(cfg["runtime"]["source"]),
                    detections_count=detection_snapshot.count,
                    traffic_raw=traffic_raw,
                    traffic_stable=traffic_state,
                    lane_offset=None if lane_offset is None else round(float(lane_offset), 6),
                    lane_type=lane_type,
                    lane_confidence=round(float(lane_confidence), 6),
                    lane_width=None if lane_width is None else round(float(lane_width), 3),
                    lane_reason=lane_reason,
                    lane_rejected_votes=lane_rejected_votes,
                    line_valid=lane_offset is not None,
                    lead_car_present=lead_car_state.present,
                    lead_car_offset=(
                        None
                        if lead_car_state.center_offset is None
                        else round(float(lead_car_state.center_offset), 6)
                    ),
                    lead_car_distance_level=lead_car_state.distance_level,
                    lead_car_confidence=round(float(lead_car_state.confidence), 6),
                    lead_car_label=lead_car_state.label,
                    lead_car_box_height_ratio=round(float(lead_car_state.box_height_ratio), 6),
                    lead_car_box_area_ratio=round(float(lead_car_state.box_area_ratio), 6),
                    lead_car_bottom_ratio=round(float(lead_car_state.bottom_ratio), 6),
                    lead_car_stable_frames=int(lead_car_state.stable_frames),
                    lead_car_lost_frames=int(lead_car_state.lost_frames),
                    obstacle_present=obstacle_state.present,
                    obstacle_label=obstacle_state.label,
                    obstacle_confidence=round(float(obstacle_state.confidence), 6),
                    obstacle_center_offset=(
                        None
                        if obstacle_state.center_offset is None
                        else round(float(obstacle_state.center_offset), 6)
                    ),
                    obstacle_side=obstacle_state.side,
                    obstacle_distance_level=obstacle_state.distance_level,
                    obstacle_threat_level=obstacle_state.threat_level,
                    behavior_mode=motion.mode,
                    motion_error=round(float(motion.error), 6),
                    motion_angle=round(float(motion.angle), 6),
                    motion_wz=None if motion.wz is None else round(float(motion.wz), 6),
                    motion_command=text,
                    serial_tx=text if tx_status != "skipped" else "",
                    serial_status=tx_status,
                    serial_rx=rx_text,
                    latency_ms=round(elapsed * 1000.0, 3),
                    event="frame",
                    reason=motion.reason,
                )
            )
            logger.info(
                "frame=%d det=%d traffic=%s lane=%s mode=%s TX=%s status=%s RX=%s fps=%.1f",
                frame_count,
                detection_snapshot.count,
                traffic_state,
                "None" if lane_offset is None else f"{lane_offset:.2f}",
                motion.mode,
                text,
                tx_status,
                rx_text,
                1.0 / elapsed,
            )

            debug_frame = None
            need_debug = cfg["runtime"]["show"] or cfg["runtime"]["save_debug"] or streamer is not None
            if need_debug:
                debug_frame = frame_packet.image.copy()
                debug_frame = draw_detections(debug_frame, detection_snapshot.detections)
                debug_frame = draw_obstacle_overlay(
                    debug_frame,
                    present=obstacle_state.present,
                    label=obstacle_state.label,
                    confidence=float(obstacle_state.confidence),
                    center_offset=obstacle_state.center_offset,
                    side=obstacle_state.side,
                    distance_level=obstacle_state.distance_level,
                    threat_level=obstacle_state.threat_level,
                )
                debug_frame = draw_follow_overlay(
                    debug_frame,
                    present=lead_car_state.present,
                    label=lead_car_state.label,
                    confidence=float(lead_car_state.confidence),
                    center_offset=lead_car_state.center_offset,
                    distance_level=lead_car_state.distance_level,
                    stable_frames=int(lead_car_state.stable_frames),
                    lost_frames=int(lead_car_state.lost_frames),
                )
                debug_frame = draw_control_overlay(
                    debug_frame,
                    mode=motion.mode or "",
                    vx=float(motion.speed or 0),
                    wz=float(motion.wz or 0),
                    error=float(motion.error or 0),
                    angle=float(motion.angle or 0),
                    reason=motion.reason or "",
                )
                debug_frame = draw_lane_overlay(
                    debug_frame,
                    lane_offset=lane_offset,
                    lane_valid=lane_offset is not None,
                    left_x=lane_left,
                    right_x=lane_right,
                    line_type=lane_type,
                    confidence=float(lane_confidence),
                    lane_width=None if lane_width is None else float(lane_width),
                    reason=lane_reason,
                    rejected_votes=lane_rejected_votes,
                    left_curve=lane_left_curve,
                    right_curve=lane_right_curve,
                    center_curve=lane_center_curve,
                    control_point=(
                        None
                        if lane_control_x is None or lane_control_y is None
                        else (float(lane_control_x), int(lane_control_y))
                    ),
                )
            if cfg["runtime"]["save_debug"]:
                os.makedirs(cfg["runtime"]["save_debug"], exist_ok=True)
                debug_dir = cfg["runtime"]["save_debug"]
                cv2.imwrite(os.path.join(debug_dir, f"raw_{frame_count:06d}.jpg"), frame_packet.image)
                cv2.imwrite(os.path.join(debug_dir, f"frame_{frame_count:06d}.jpg"), debug_frame)
                cv2.imwrite(os.path.join(debug_dir, f"lane_{frame_count:06d}.jpg"), lane.draw_debug(frame_packet.image))
                cv2.imwrite(
                    os.path.join(debug_dir, f"lane_masks_{frame_count:06d}.jpg"),
                    lane.draw_masks_debug(frame_packet.image),
                )
            if cfg["runtime"]["show"]:
                cv2.imshow("intelligent-car", debug_frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            if debug_frame is not None:
                yolo_status = perception_mode
                if yolo_result is not None and yolo_result.error:
                    yolo_status += " ERROR"
                cv2.putText(
                    debug_frame,
                    f"YOLO: {yolo_status}  LANE_READY: {lane_warmup_ready}",
                    (8, max(24, debug_frame.shape[0] - 12)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (0, 255, 255),
                    2,
                )
            if streamer is not None and debug_frame is not None:
                streamer.update(debug_frame)

            frame_count += 1
            if max_frames and frame_count >= max_frames:
                break
            if heartbeat is not None and heartbeat.failed:
                logger.warning("heartbeat failure, entering safe stop: %s", heartbeat.error)
                return 1
            if control_repeater is not None and control_repeater.failed:
                logger.warning("control repeat failure, entering safe stop: %s", control_repeater.error)
                return 1
    except KeyboardInterrupt:
        logger.warning("keyboard interrupt, entering safe stop")
        if comm_open:
            if control_repeater is not None:
                control_repeater.clear()
            send_safe_stop(comm, logger, "keyboard_interrupt")
        return 130
    except Exception:
        logger.exception("runtime exception, entering safe stop")
        if comm_open:
            if control_repeater is not None:
                control_repeater.clear()
            send_safe_stop(comm, logger, "runtime_exception")
        return 1
    finally:
        if comm_open:
            if control_repeater is not None:
                control_repeater.clear()
                control_repeater.stop()
            if heartbeat is not None:
                heartbeat.stop()
            send_safe_stop(comm, logger, "exit")
            leave_serial_mode_if_needed(comm, logger, cfg)
        if streamer is not None:
            streamer.stop()
        if source is not None:
            source.release()
        if detector_worker is not None:
            detector_worker.close()
        recorder.close()
        if comm_open:
            comm.close()
        if cfg["runtime"]["show"]:
            cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
