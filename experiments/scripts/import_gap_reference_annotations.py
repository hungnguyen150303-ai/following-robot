#!/usr/bin/env python3
"""Map external-video gap annotations to host monotonic time using sync anchors.

The raw camera/log files are left unchanged. Input annotation CSV must contain
video_time_s,g_ref_m; sync CSV must contain matching video_time_s and
host_monotonic_ns pairs from visible/audible sync markers.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Dict, List, Tuple


OUTPUT_FIELDS = [
    "wall_time_utc", "wall_time_unix", "host_monotonic_ns", "ros_time_s",
    "run_id", "frame_idx", "source_frame_id", "decision_id", "g_ref_m",
    "datum", "method", "quality", "uncertainty_m", "observer_id", "note",
]


def load_rows(path: Path) -> List[Dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def fit_clock_map(rows: List[Dict[str, str]]) -> Tuple[float, float, List[float]]:
    points = [
        (float(row["video_time_s"]), int(row["host_monotonic_ns"]))
        for row in rows
        if row.get("video_time_s") and row.get("host_monotonic_ns")
    ]
    if len(points) < 2:
        raise ValueError("Need at least two sync anchors to estimate offset and drift.")
    x_mean = sum(x for x, _ in points) / len(points)
    y_mean = sum(y for _, y in points) / len(points)
    denominator = sum((x - x_mean) ** 2 for x, _ in points)
    if denominator <= 0:
        raise ValueError("Sync anchors must use distinct video_time_s values.")
    slope = sum((x - x_mean) * (y - y_mean) for x, y in points) / denominator
    intercept = y_mean - slope * x_mean
    residuals = [y - (slope * x + intercept) for x, y in points]
    return slope, intercept, residuals


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--annotations", required=True, type=Path)
    parser.add_argument("--sync-anchors", required=True, type=Path)
    parser.add_argument("--datum", required=True, help="e.g. MiR front edge to target plane")
    parser.add_argument("--method", default="calibrated_external_video")
    parser.add_argument("--observer-id", default="")
    parser.add_argument("--max-sync-error-ms", type=float, default=50.0)
    args = parser.parse_args()

    run_dir = args.run_dir.resolve()
    annotation_rows = load_rows(args.annotations.resolve())
    sync_rows = load_rows(args.sync_anchors.resolve())
    slope, intercept, residuals = fit_clock_map(sync_rows)
    max_residual_ms = max(abs(value) for value in residuals) / 1_000_000.0
    if max_residual_ms > args.max_sync_error_ms:
        raise SystemExit(
            f"Sync residual {max_residual_ms:.2f} ms exceeds limit "
            f"{args.max_sync_error_ms:.2f} ms; do not merge these annotations."
        )

    rows_out = []
    for index, row in enumerate(annotation_rows, start=1):
        video_time_s = float(row["video_time_s"])
        g_ref_m = float(row["g_ref_m"])
        if not math.isfinite(g_ref_m) or g_ref_m <= 0:
            raise SystemExit(f"Invalid g_ref_m on annotation row {index}; keep missing values blank.")
        host_ns = round(slope * video_time_s + intercept)
        rows_out.append({
            "wall_time_utc": "",
            "wall_time_unix": "",
            "host_monotonic_ns": host_ns,
            "ros_time_s": "",
            "run_id": run_dir.name,
            "frame_idx": row.get("frame_idx", ""),
            "source_frame_id": row.get("source_frame_id", ""),
            "decision_id": row.get("decision_id", ""),
            "g_ref_m": g_ref_m,
            "datum": row.get("datum") or args.datum,
            "method": row.get("method") or args.method,
            "quality": row.get("quality") or "video_annotated",
            "uncertainty_m": row.get("uncertainty_m", ""),
            "observer_id": row.get("observer_id") or args.observer_id,
            "note": row.get("note", ""),
        })

    output_path = run_dir / "gap_reference_annotated.csv"
    with output_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=OUTPUT_FIELDS)
        writer.writeheader()
        writer.writerows(rows_out)
    report = {
        "run_id": run_dir.name,
        "annotations_file": str(args.annotations.resolve()),
        "sync_anchors_file": str(args.sync_anchors.resolve()),
        "sample_count": len(rows_out),
        "video_to_host_monotonic_ns_slope": slope,
        "video_to_host_monotonic_ns_intercept": intercept,
        "sync_anchor_count": len(residuals),
        "sync_anchor_residual_rms_ms": math.sqrt(sum(value * value for value in residuals) / len(residuals)) / 1_000_000.0,
        "sync_anchor_residual_max_abs_ms": max_residual_ms,
        "output": str(output_path),
        "raw_files_modified": False,
    }
    report_path = run_dir / "gap_reference_sync_report.json"
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
