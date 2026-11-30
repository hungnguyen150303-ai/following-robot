#!/usr/bin/env python3
"""Extract marked planar points from a D435 bag for the static D study.

Input is study_measurements.csv from one run. Each geometry_point row must link
to a RealSense color frame number and contain pixel_x/pixel_y plus independent
g_ref_m. The script never modifies the bag or source CSV.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from pathlib import Path
from typing import Dict, List, Optional

import pyrealsense2 as rs


OUTPUT_FIELDS = [
    "run_id", "frame_number", "partition", "placement_index", "distance_index", "pixel_x", "pixel_y",
    "valid_depth_samples", "median_depth_m", "camera_x_m", "camera_y_m", "camera_z_m",
    "pitch_deg", "front_offset_m", "g_ref_m", "g_est_m", "signed_error_m",
    "absolute_error_m", "quality", "note",
]


def read_rows(path: Path) -> List[Dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def number(row: Dict[str, str], key: str, default: Optional[float] = None) -> Optional[float]:
    raw = row.get(key, "")
    if raw in (None, ""):
        return default
    value = float(raw)
    return value if math.isfinite(value) else default


def percentile(values: List[float], fraction: float) -> Optional[float]:
    if not values:
        return None
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, max(0, math.ceil(fraction * len(ordered)) - 1))]


def summarize(rows: List[Dict[str, str]]) -> Dict[str, Dict]:
    result = {}
    for partition in ("calibration", "held_out_test", "unspecified"):
        selected = [row for row in rows if row.get("partition") == partition and row.get("absolute_error_m")]
        errors = [float(row["signed_error_m"]) for row in selected]
        absolute = [float(row["absolute_error_m"]) for row in selected]
        if not selected:
            continue
        result[partition] = {
            "n_points": len(selected),
            "bias_m": round(statistics.mean(errors), 6),
            "mae_m": round(statistics.mean(absolute), 6),
            "median_absolute_error_m": round(statistics.median(absolute), 6),
            "p95_absolute_error_m": round(percentile(absolute, 0.95), 6),
        }
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--measurements", required=True, type=Path)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--radius-px", type=int, default=2)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    source_rows = [
        row for row in read_rows(args.measurements.resolve())
        if row.get("measurement_type") == "geometry_point"
    ]
    if not source_rows:
        raise SystemExit("No geometry_point rows found in study_measurements.csv")

    by_frame: Dict[int, List[Dict[str, str]]] = {}
    results: Dict[int, Dict] = {}
    for index, row in enumerate(source_rows):
        frame_raw = row.get("source_frame_id") or row.get("frame_number")
        try:
            frame_number = int(float(frame_raw))
        except (TypeError, ValueError):
            results[index] = {"quality": "missing_frame_number", "note": "No source_frame_id"}
            continue
        by_frame.setdefault(frame_number, []).append(row)

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_device_from_file(str(args.bag.resolve()), repeat_playback=False)
    playback_profile = pipeline.start(config)
    playback_profile.get_device().as_playback().set_real_time(False)
    align = rs.align(rs.stream.color)
    wanted = set(by_frame)
    try:
        while wanted:
            try:
                frames = pipeline.wait_for_frames(timeout_ms=5000)
            except RuntimeError:
                break
            aligned = align.process(frames)
            depth_frame = aligned.get_depth_frame()
            color_frame = aligned.get_color_frame()
            if not depth_frame or not color_frame:
                continue
            frame_number = int(color_frame.get_frame_number())
            if frame_number not in wanted:
                continue
            wanted.remove(frame_number)
            intrinsics = depth_frame.profile.as_video_stream_profile().intrinsics
            for source_index, row in enumerate(source_rows):
                if source_index in results:
                    continue
                try:
                    row_frame_number = int(float(row.get("source_frame_id") or row.get("frame_number")))
                except (TypeError, ValueError):
                    continue
                if row_frame_number != frame_number:
                    continue
                px = int(float(row["pixel_x"]))
                py = int(float(row["pixel_y"]))
                point_samples = []
                depth_samples = []
                for dx in range(-args.radius_px, args.radius_px + 1):
                    for dy in range(-args.radius_px, args.radius_px + 1):
                        sx, sy = px + dx, py + dy
                        if not (0 <= sx < depth_frame.get_width() and 0 <= sy < depth_frame.get_height()):
                            continue
                        depth_m = float(depth_frame.get_distance(sx, sy))
                        if 0.3 < depth_m < 6.0:
                            depth_samples.append(depth_m)
                            point_samples.append(rs.rs2_deproject_pixel_to_point(
                                intrinsics, [float(sx), float(sy)], depth_m
                            ))
                if not point_samples:
                    results[source_index] = {"quality": "no_valid_depth", "note": "All ROI depth samples invalid"}
                    continue
                median = lambda axis: statistics.median(float(point[axis]) for point in point_samples)
                camera_x, camera_y, camera_z = median(0), median(1), median(2)
                pitch_deg = number(row, "pitch_deg", 30.0)
                front_offset_m = number(row, "front_offset_m", 0.89)
                g_ref = number(row, "g_ref_m")
                pitch_rad = math.radians(pitch_deg)
                g_est = camera_z * math.cos(pitch_rad) - camera_y * math.sin(pitch_rad) - front_offset_m
                signed_error = g_est - g_ref if g_ref is not None else None
                results[source_index] = {
                    "frame_number": frame_number,
                    "valid_depth_samples": len(point_samples),
                    "median_depth_m": statistics.median(depth_samples),
                    "camera_x_m": camera_x,
                    "camera_y_m": camera_y,
                    "camera_z_m": camera_z,
                    "pitch_deg": pitch_deg,
                    "front_offset_m": front_offset_m,
                    "g_ref_m": g_ref,
                    "g_est_m": g_est,
                    "signed_error_m": signed_error,
                    "absolute_error_m": abs(signed_error) if signed_error is not None else None,
                    "quality": "valid",
                    "note": "Median deprojected point from marked pixel neighborhood",
                }
    finally:
        pipeline.stop()

    output_rows = []
    for index, row in enumerate(source_rows):
        extracted = results.get(index, {"quality": "frame_not_found", "note": "Frame missing from bag"})
        output_rows.append({
            "run_id": args.run_id,
            "frame_number": extracted.get("frame_number", row.get("source_frame_id", "")),
            "partition": row.get("partition", "unspecified"),
            "placement_index": row.get("placement_index", ""),
            "distance_index": row.get("distance_index", ""),
            "pixel_x": row.get("pixel_x", ""),
            "pixel_y": row.get("pixel_y", ""),
            **{field: extracted.get(field, "") for field in OUTPUT_FIELDS[6:]},
        })

    output_path = args.output.resolve() if args.output else args.measurements.resolve().parent / "static_geometry_processed.csv"
    with output_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=OUTPUT_FIELDS)
        writer.writeheader()
        writer.writerows(output_rows)
    report = {
        "run_id": args.run_id,
        "bag": str(args.bag.resolve()),
        "input_measurements": str(args.measurements.resolve()),
        "points_total": len(output_rows),
        "points_valid": sum(row.get("quality") == "valid" for row in output_rows),
        "metrics_by_partition": summarize(output_rows),
        "output": str(output_path),
        "raw_files_modified": False,
    }
    report_path = output_path.with_suffix(".summary.json")
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
