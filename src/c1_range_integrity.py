"""C1 range-integrity gate shared by live control and offline replay.

C1 rejects a sudden depth change that is too large to be explained by the
configured maximum relative motion and a conservative two-sample depth margin.
Rejected samples are never added to the controller's distance history and the
caller must issue a zero command for that frame.

The limits are engineering guard values, not a claim about per-frame sensor
accuracy. They are recorded with every run and must be frozen before the
held-out evaluation collection starts.
"""

from __future__ import annotations

import math
from typing import Any, Dict, Optional


C1_VERSION = "c1-range-integrity-v1"
C1_MAX_RELATIVE_RANGE_RATE_MPS = 0.75
C1_DEPTH_ERROR_FRACTION = 0.04
C1_MIN_JUMP_M = 0.08
C1_MAX_FRAME_GAP_S = 0.50


class C1RangeIntegrityGate:
    """Stateful plausibility gate for per-frame target range samples."""

    def __init__(
        self,
        max_relative_range_rate_mps: float = C1_MAX_RELATIVE_RANGE_RATE_MPS,
        depth_error_fraction: float = C1_DEPTH_ERROR_FRACTION,
        min_jump_m: float = C1_MIN_JUMP_M,
        max_frame_gap_s: float = C1_MAX_FRAME_GAP_S,
    ) -> None:
        self.max_relative_range_rate_mps = float(max_relative_range_rate_mps)
        self.depth_error_fraction = float(depth_error_fraction)
        self.min_jump_m = float(min_jump_m)
        self.max_frame_gap_s = float(max_frame_gap_s)
        self.reset()

    def reset(self) -> None:
        self.previous_range_m: Optional[float] = None
        self.previous_timestamp_s: Optional[float] = None
        self.last_observation_timestamp_s: Optional[float] = None
        self.target_id: Optional[str] = None
        self.jump_latched = False

    def evaluate(
        self,
        distance_m: Any,
        sample_valid: bool,
        target_present: bool,
        target_id: Any,
        timestamp_s: Any,
    ) -> Dict[str, Any]:
        """Return acceptance, state, range delta, and its allowed envelope."""
        current_id = str(target_id or "")
        try:
            current_time = float(timestamp_s)
        except (TypeError, ValueError):
            current_time = None
        try:
            current_range = float(distance_m)
        except (TypeError, ValueError):
            current_range = None

        result: Dict[str, Any] = {
            "accepted": False,
            "state": "invalid_depth",
            "delta_m": None,
            "allowed_delta_m": None,
            "range_rate_mps": None,
            "version": C1_VERSION,
        }

        if not target_present:
            self.reset()
            result["state"] = "target_missing"
            return result

        if current_id and self.target_id and current_id != self.target_id:
            self.target_id = current_id
            self.previous_range_m = None
            self.previous_timestamp_s = None
            self.last_observation_timestamp_s = current_time
            self.jump_latched = False
            result["state"] = "target_id_changed"
            return result
        if current_id:
            self.target_id = current_id

        if (
            not sample_valid
            or current_range is None
            or not math.isfinite(current_range)
            or current_range <= 0.0
            or current_time is None
            or not math.isfinite(current_time)
        ):
            if current_time is not None and math.isfinite(current_time):
                self.last_observation_timestamp_s = current_time
            result["state"] = "invalid_depth"
            return result

        if self.previous_range_m is None or self.previous_timestamp_s is None:
            self.previous_range_m = current_range
            self.previous_timestamp_s = current_time
            self.last_observation_timestamp_s = current_time
            result.update(accepted=True, state="baseline_sample")
            return result

        frame_dt = (
            current_time - self.last_observation_timestamp_s
            if self.last_observation_timestamp_s is not None
            else current_time - self.previous_timestamp_s
        )
        elapsed_since_accepted = current_time - self.previous_timestamp_s
        self.last_observation_timestamp_s = current_time
        if frame_dt <= 0.0 or elapsed_since_accepted <= 0.0:
            result["state"] = "non_monotonic_timestamp"
            return result

        if not self.jump_latched and (
            frame_dt > self.max_frame_gap_s
            or elapsed_since_accepted > self.max_frame_gap_s
        ):
            # Rebaseline without using this frame to drive the controller.
            self.previous_range_m = current_range
            self.previous_timestamp_s = current_time
            self.jump_latched = False
            result["state"] = "frame_gap_rebaseline"
            return result

        delta_range = current_range - self.previous_range_m
        allowed_delta = max(
            self.min_jump_m,
            self.max_relative_range_rate_mps * min(frame_dt, self.max_frame_gap_s)
            + self.depth_error_fraction * max(current_range, self.previous_range_m),
        )
        result.update(
            delta_m=delta_range,
            allowed_delta_m=allowed_delta,
            range_rate_mps=delta_range / frame_dt,
        )

        if abs(delta_range) > allowed_delta:
            result["state"] = (
                "range_jump_latched" if self.jump_latched else "range_jump_rejected"
            )
            self.jump_latched = True
            return result

        self.previous_range_m = current_range
        self.previous_timestamp_s = current_time
        self.jump_latched = False
        result.update(accepted=True, state="accepted")
        return result
