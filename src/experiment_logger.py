#!/usr/bin/env python3
"""Persistent, paper-oriented logging for MiR follower experiments.

The runtime application is intentionally kept separate from this module.  The
logger writes small, line-oriented files so an interrupted run still leaves
usable data and so the result directory can be copied directly out of Docker.
"""

from __future__ import annotations

import atexit
import csv
import json
import os
import platform
import socket
import sys
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Optional


def _utc_iso(timestamp: Optional[float] = None) -> str:
    value = datetime.fromtimestamp(timestamp or time.time(), tz=timezone.utc)
    return value.isoformat(timespec="milliseconds").replace("+00:00", "Z")


def _clean_name(value: str, fallback: str) -> str:
    value = (value or fallback).strip()
    cleaned = "".join(char if char.isalnum() or char in "-_" else "-" for char in value)
    return cleaned.strip("-") or fallback


def _as_float(value: Any) -> Any:
    if value is None or value == "":
        return ""
    try:
        return float(value)
    except (TypeError, ValueError):
        return value


def _host_memory_total_bytes() -> Optional[int]:
    try:
        return int(os.sysconf("SC_PHYS_PAGES") * os.sysconf("SC_PAGE_SIZE"))
    except (AttributeError, OSError, TypeError, ValueError):
        return None


def _host_cpu_model() -> str:
    try:
        for line in Path("/proc/cpuinfo").read_text(encoding="utf-8").splitlines():
            key, separator, value = line.partition(":")
            if separator and key.strip().lower() in {"model name", "hardware"}:
                return value.strip()
    except OSError:
        pass
    return platform.processor()


def _container_memory_limit_bytes() -> Optional[int]:
    for candidate in (
        Path("/sys/fs/cgroup/memory.max"),
        Path("/sys/fs/cgroup/memory/memory.limit_in_bytes"),
    ):
        try:
            value = candidate.read_text(encoding="ascii").strip()
            if value and value != "max":
                limit = int(value)
                if 0 < limit < (1 << 60):
                    return limit
        except (OSError, ValueError):
            continue
    return None


class ExperimentLogger:
    """Write one self-contained directory for one application run."""

    EVENT_FIELDS = [
        "wall_time_utc", "wall_time_unix", "host_monotonic_ns", "ros_time_s",
        "run_id", "frame_idx", "source_frame_id", "decision_id", "event",
        "message", "data_json",
    ]
    STAGE_TIMING_FIELDS = [
        "wall_time_utc", "wall_time_unix", "ros_time_s", "host_monotonic_ns",
        "run_id", "frame_idx", "source_frame_id", "decision_id", "stage",
        "stage_status", "start_monotonic_ns", "end_monotonic_ns", "duration_ms",
        "queue_wait_ms", "timestamp_domain", "note",
    ]
    GAP_REFERENCE_FIELDS = [
        "wall_time_utc", "wall_time_unix", "host_monotonic_ns", "ros_time_s",
        "run_id", "frame_idx", "source_frame_id", "decision_id", "g_ref_m",
        "datum", "method", "quality", "uncertainty_m", "observer_id", "note",
    ]
    STUDY_MEASUREMENT_FIELDS = [
        "wall_time_utc", "wall_time_unix", "host_monotonic_ns", "ros_time_s",
        "run_id", "frame_idx", "source_frame_id", "decision_id", "study_id",
        "study_phase", "condition_id", "block_id",
        "replicate_id", "measurement_type", "distance_index", "placement_index", "g_ref_m",
        "planned_distance_m",
        "partition", "pitch_deg", "camera_height_m", "front_offset_m", "pixel_x", "pixel_y",
        "camera_y_m", "camera_z_m", "target_height_m", "method", "quality",
        "uncertainty_m", "note",
    ]

    FRAME_FIELDS = [
        "wall_time_utc",
        "wall_time_unix",
        "host_receive_monotonic_ns",
        "sensor_clock_domain",
        "decision_id",
        "ros_time_s",
        "auto_phase_id",
        "frame_idx",
        "realsense_frame_number",
        "frame_timestamp_ms",
        "color_timestamp_ms",
        "depth_timestamp_ms",
        "frame_period_s",
        "measured_fps",
        "rgbd_aligned",
        "image_width",
        "image_height",
        "person_count",
        "all_detections_json",
        "target_id",
        "target_present",
        "target_x1",
        "target_y1",
        "target_x2",
        "target_y2",
        "target_center_x",
        "target_center_y",
        "roi_sample_count",
        "roi_nonzero_count",
        "roi_valid_count",
        "roi_zero_count",
        "roi_out_of_range_count",
        "roi_median_nonzero_m",
        "roi_median_filtered_m",
        "roi_empty",
        "depth_zero_ratio",
        "geometry_valid_count",
        "target_camera_x_m",
        "target_camera_y_m",
        "target_camera_z_m",
        "target_forward_from_camera_m",
        "target_front_gap_m",
        "target_lateral_offset_m",
        "target_height_m",
        "distance_history_len",
        "distance_history_last_m",
        "camera_depth_smoothed_m",
        "front_gap_history_len",
        "front_gap_history_last_m",
        "front_gap_smoothed_m",
        "front_gap_error_m",
        "distance_smoothed_m",
        "distance_error_m",
        "ground_truth_distance_m",
        "distance_error_to_ground_truth_m",
        "gate_state",
        "c1_state",
        "c1_sample_accepted",
        "c1_range_delta_m",
        "c1_allowed_delta_m",
        "gesture_command",
        "is_tracking",
        "is_recognizing",
        "is_idle",
        "is_moving_to_goal",
        "is_rotating",
        "controller_profile_id",
        "distance_sample_valid",
        "controller_input_distance_m",
        "controller_input_state",
        "controller_zero_fallback_used",
        "controller_requested_linear_x_mps",
        "controller_rate_limited_linear_x_mps",
        "controller_angular_z_rps",
        "controller_shadow_active",
        "target_loss_latched",
        "target_reacquisition_stable_frames",
        "command_linear_x_mps",
        "command_angular_z_rps",
        "command_generated",
        "command_published",
        "control_mode",
        "odom_stamp_s",
        "odom_x_m",
        "odom_y_m",
        "odom_yaw_rad",
        "odom_linear_x_mps",
        "odom_linear_y_mps",
        "odom_angular_z_rps",
    ]

    COMMAND_FIELDS = [
        "wall_time_utc",
        "wall_time_unix",
        "host_monotonic_ns",
        "frame_idx",
        "source_frame_id",
        "decision_id",
        "ros_time_s",
        "auto_phase_id",
        "requested_linear_x_mps",
        "requested_angular_z_rps",
        "linear_x_mps",
        "angular_z_rps",
        "published",
        "control_mode",
        "source",
    ]

    ODOM_FIELDS = [
        "wall_time_utc",
        "wall_time_unix",
        "host_receive_monotonic_ns",
        "ros_time_s",
        "odom_stamp_s",
        "x_m",
        "y_m",
        "z_m",
        "yaw_rad",
        "linear_x_mps",
        "linear_y_mps",
        "linear_z_mps",
        "angular_z_rps",
    ]

    GROUND_TRUTH_FIELDS = [
        "wall_time_utc",
        "wall_time_unix",
        "host_monotonic_ns",
        "ros_time_s",
        "frame_idx",
        "robot_person_separation_m",
        "reference_definition",
        "source",
        "quality",
        "note",
    ]

    def __init__(
        self,
        root: Optional[str] = None,
        run_id: Optional[str] = None,
        config_name: Optional[str] = None,
        scenario: Optional[str] = None,
        control_mode: Optional[str] = None,
        metadata: Optional[Dict[str, Any]] = None,
    ) -> None:
        requested_root = root or os.environ.get("EXPERIMENT_LOG_ROOT", "/app/experiments/logs")
        requested_run_id = run_id or ""
        config_name = config_name or "runtime_baseline"
        scenario = scenario or "unspecified"
        control_mode = control_mode or os.environ.get("MIR_CONTROL_MODE", "live")

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        default_id = f"{timestamp}_{_clean_name(config_name, 'config')}_{_clean_name(scenario, 'run')}"
        self.root = Path(requested_root)
        self.run_id = _clean_name(requested_run_id, default_id)
        self.run_dir = self.root / self.run_id
        if self.run_dir.exists() and any(self.run_dir.iterdir()):
            suffix = 1
            while (self.root / f"{self.run_id}_{suffix:02d}").exists():
                suffix += 1
            self.run_id = f"{self.run_id}_{suffix:02d}"
            self.run_dir = self.root / self.run_id
        self.enabled = os.environ.get("EXPERIMENT_LOGGING", "1").lower() not in {
            "0",
            "false",
            "no",
            "off",
        }
        self.control_mode = control_mode
        self.config_name = config_name
        self.scenario = scenario
        self._lock = threading.RLock()
        self._closed = False
        self._last_frame_time: Optional[float] = None
        self._last_frame_receive_monotonic_ns: Optional[int] = None
        self._latest_odom: Dict[str, Any] = {}
        self._frame_count = 0
        self._target_frame_count = 0
        self._valid_roi_frame_count = 0
        self._command_count = 0
        self._max_abs_command_linear_mps = 0.0
        self._max_abs_command_angular_rps = 0.0
        self._published_nonzero_command_count = 0
        self._odom_count = 0
        self._event_count = 0
        self._event_counts: Dict[str, int] = {}
        self._ground_truth_count = 0
        self._stage_timing_count = 0
        self._gap_reference_count = 0
        self._study_measurement_count = 0
        self._latest_frame_context: Dict[str, Any] = {}
        self._last_auto_target_present: Optional[bool] = None
        self._last_auto_target_id: Optional[str] = None
        self._target_loss_started_unix: Optional[float] = None
        self._target_loss_started_in_crossing = False
        self._target_loss_event_count = 0
        self._target_reacquisition_event_count = 0
        self._target_id_change_count = 0
        self._crossing_target_loss_event_count = 0
        self._crossing_target_reacquisition_event_count = 0
        self._crossing_target_id_change_count = 0
        self._max_completed_crossing_target_loss_duration_s = 0.0
        self._max_crossing_target_reacquisition_stable_frames = 0
        self._crossing_reacquisition_stability_active = False
        self._max_completed_target_loss_duration_s = 0.0
        self._max_target_reacquisition_stable_frames = 0
        self._start_unix = time.time()
        self._files = []

        if not self.enabled:
            return

        try:
            self.run_dir.mkdir(parents=True, exist_ok=True)
            self._frame_file, self._frame_writer = self._open_csv("frames.csv", self.FRAME_FIELDS)
            self._command_file, self._command_writer = self._open_csv("commands.csv", self.COMMAND_FIELDS)
            self._odom_file, self._odom_writer = self._open_csv("odometry.csv", self.ODOM_FIELDS)
            self._event_csv_file, self._event_csv_writer = self._open_csv(
                "events.csv", self.EVENT_FIELDS
            )
            self._stage_timing_file, self._stage_timing_writer = self._open_csv(
                "stage_timing.csv", self.STAGE_TIMING_FIELDS
            )
            self._gap_reference_file, self._gap_reference_writer = self._open_csv(
                "gap_reference.csv", self.GAP_REFERENCE_FIELDS
            )
            self._study_measurement_file, self._study_measurement_writer = self._open_csv(
                "study_measurements.csv", self.STUDY_MEASUREMENT_FIELDS
            )
            self._event_file = self.run_dir / "events.jsonl"
            self._event_handle = self._event_file.open("a", encoding="utf-8", buffering=1)
            self._files.append(self._event_handle)
            self._create_run_templates()

            self.metadata: Dict[str, Any] = {
                "schema_version": 5,
                "run_id": self.run_id,
                "config_name": self.config_name,
                "scenario": self.scenario,
                "control_mode": self.control_mode,
                "started_at_utc": _utc_iso(self._start_unix),
                "host": {
                    "hostname": socket.gethostname(),
                    "platform": platform.platform(),
                    "architecture": platform.machine(),
                    "processor": _host_cpu_model(),
                    "cpu_count": os.cpu_count(),
                    "memory_total_bytes": _host_memory_total_bytes(),
                    "container_memory_limit_bytes": _container_memory_limit_bytes(),
                    "python": sys.version.split()[0],
                },
                "environment": {
                    "robot_ip": os.environ.get("ROBOT_IP", ""),
                    "ros_master_uri": os.environ.get("ROS_MASTER_URI", ""),
                    "experiment_log_root": str(self.root),
                },
            }
            if metadata:
                self.metadata.update(metadata)
            self._write_metadata()
            self.log_event("run_started", "Experiment logging started")
        except Exception as exc:  # Logging must never prevent robot startup.
            self.enabled = False
            print(f"[experiment_logger] disabled: {exc}", file=sys.stderr)
            self._close_files()

        atexit.register(self.close)

    def _open_csv(self, filename: str, fields):
        handle = (self.run_dir / filename).open("w", newline="", encoding="utf-8", buffering=1)
        self._files.append(handle)
        writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        return handle, writer

    def _create_run_templates(self) -> None:
        ground_truth_path = self.run_dir / "ground_truth.csv"
        if not ground_truth_path.exists():
            with ground_truth_path.open("w", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=self.GROUND_TRUTH_FIELDS)
                writer.writeheader()
        self._ground_truth_file = ground_truth_path.open(
            "a", newline="", encoding="utf-8", buffering=1
        )
        self._files.append(self._ground_truth_file)
        self._ground_truth_writer = csv.DictWriter(
            self._ground_truth_file, fieldnames=self.GROUND_TRUTH_FIELDS,
            extrasaction="ignore",
        )
        notes_path = self.run_dir / "operator_notes.md"
        if not notes_path.exists():
            notes_path.write_text(
                f"# Operator notes — {self.run_id}\n\n"
                f"- Configuration: `{self.config_name}`\n"
                f"- Scenario: `{self.scenario}`\n"
                f"- Control mode: `{self.control_mode}`\n\n"
                "## Notes\n\n",
                encoding="utf-8",
            )

    def _write_metadata(self) -> None:
        metadata_path = self.run_dir / "run_metadata.json"
        temporary_path = self.run_dir / "run_metadata.json.tmp"
        serialized = json.dumps(self.metadata, ensure_ascii=False, indent=2, default=str) + "\n"
        temporary_path.write_text(serialized, encoding="utf-8")
        temporary_path.replace(metadata_path)
        manifest_path = self.run_dir / "manifest.json"
        manifest_temporary = self.run_dir / "manifest.json.tmp"
        manifest_temporary.write_text(serialized, encoding="utf-8")
        manifest_temporary.replace(manifest_path)

    def update_metadata(self, **values: Any) -> None:
        if not self.enabled:
            return
        with self._lock:
            self.metadata.update(values)
            try:
                self._write_metadata()
            except Exception as exc:
                self._handle_error(exc)

    def _handle_error(self, exc: Exception) -> None:
        print(f"[experiment_logger] write failed: {exc}", file=sys.stderr)
        self.ena