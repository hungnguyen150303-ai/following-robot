#!/usr/bin/env python3
"""Validate the files and timestamp links for one four-study run."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Dict, List


REQUIRED_FILES = (
    "manifest.json",
    "run_metadata.json",
    "frames.csv",
    "commands.csv",
    "odometry.csv",
    "events.csv",
    "events.jsonl",
    "stage_timing.csv",
    "gap_reference.csv",
    "study_measurements.csv",
    "operator_notes.md",
)


def read_csv(path: Path) -> List[Dict[str, str]]:
    if not path.exists():
        return []
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def validate(run_dir: Path) -> Dict:
    issues = []
    warnings = []
    missing = [name for name in REQUIRED_FILES if not (run_dir / name).is_file()]
    if missing:
        issues.append("Thiếu tệp: " + ", ".join(missing))

    metadata_path = run_dir / "run_metadata.json"
    if not metadata_path.is_file():
        return {"run_dir": str(run_dir), "passed": False, "issues": issues, "warnings": warnings}
    try:
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        return {
            "run_dir": str(run_dir), "passed": False,
            "issues": issues + [f"Không đọc được metadata: {exc}"], "warnings": warnings,
        }

    research_id = metadata.get("research_study_id", "")
    phase = metadata.get("research_phase", "")
    if research_id and not metadata.get("software_snapshot", {}).get("source_sha256"):
        issues.append("Manifest thiếu SHA256 của source code.")
    if research_id and not metadata.get("software_snapshot", {}).get("git_commit_available"):
        warnings.append("Không có git commit; đối chiếu source bằng SHA256 trong manifest.")
    if research_id and phase in {"pilot", "evaluation"} and not metadata.get("sync_preflight_checked"):
        issues.append("Chưa xác nhận kiểm tra sai số đồng bộ trong G0.")
    if phase in {"pilot", "evaluation"} and metadata.get("research_profile_implemented") is False:
        issues.append("Profile trong metadata được đánh dấu chưa triển khai.")
    capture_required = bool(metadata.get("rgbd_capture_required")) and (
        phase != "preflight" or metadata.get("g0_rgbd_test_requested")
    )
    if research_id and capture_required:
        recording = metadata.get("rgbd_recording", {}) or {}
        bag_path = Path(recording.get("path") or metadata.get("rgbd_session_path") or "")
        if not metadata.get("rgbd_capture_active_at_start"):
            issues.append("Lượt yêu cầu RGB-D nhưng recorder không được bật lúc bắt đầu.")
        elif not bag_path.is_file() or bag_path.stat().st_size == 0:
            issues.append("Thiếu bag RGB-D hoặc bag rỗng cho lượt yêu cầu replay.")
        if recording.get("reopened_ok") is not True:
            issues.append("Bag RGB-D chưa mở lại/giải mã thành công sau khi đóng.")
    if research_id and phase in {"pilot", "evaluation"} and not metadata.get("reference_ready"):
        issues.append("Lượt A–D thiếu xác nhận nguồn tham chiếu/video độc lập.")
    if (research_id and phase in {"g1", "pilot"}
            and metadata.get("control_mode") == "live"
            and not metadata.get("safety_checked")):
        issues.append("Lượt chuyển động live thiếu xác nhận checklist an toàn.")
    if (research_id in {"A", "B"} and phase in {"pilot", "evaluation"}
            and not metadata.get("consent_checked")):
        issues.append("Nghiên cứu có người thiếu xác nhận đồng thuận/quyền hình ảnh.")

    frames = read_csv(run_dir / "frames.csv")
    commands = read_csv(run_dir / "commands.csv")
    odometry = read_csv(run_dir / "odometry.csv")
    timings = read_csv(run_dir / "stage_timing.csv")
    events = read_csv(run_dir / "events.csv")
    references = read_csv(run_dir / "gap_reference.csv")
    references.extend(read_csv(run_dir / "gap_reference_annotated.csv"))
    measurements = read_csv(run_dir / "study_measurements.csv")

    if research_id and frames:
        blank_decisions = sum(not row.get("decision_id") for row in frames)
        if blank_decisions:
            issues.append(f"{blank_decisions}/{len(frames)} frame thiếu decision_id.")
        blank_receive = sum(not row.get("host_receive_monotonic_ns") for row in frames)
        if blank_receive:
            issues.append(f"{blank_receive}/{len(frames)} frame thiếu host monotonic receive time.")
    elif research_id and metadata.get("research_phase") != "preflight":
        issues.append("Lượt pilot/đánh giá không có frame camera.")
    if research_id and frames and not timings:
        issues.append("Không có stage_timing rows cho lượt nghiên cứu.")
    if research_id and phase == "preflight":
        sync_markers = sum(row.get("event") == "sync_marker" for row in events)
        if sync_markers < 2:
            issues.append("G0 cần ít nhất hai sync_marker để ước lượng offset/drift với video ngoài.")
        for required_event in (
            "g0_gesture_stop", "g0_gesture_follow", "g0_target_loss", "g0_invalid_depth",
        ):
            if not any(row.get("event") == required_event for row in events):
                issues.append(f"G0 thiếu sự kiện kiểm tra {required_event}.")
        frame_ids = {row.get("frame_idx", "") for row in frames if row.get("frame_idx", "")}
        if not any(
            row.get("frame_idx", "") in frame_ids and row.get("source_frame_id", "")
            for row in commands
        ):
            issues.append("G0 không có liên kết frame–lệnh qua frame_idx/source_frame_id.")
        if not any(row.get("gesture_command") == "stop" for row in frames):
            issues.append("G0 chưa thấy lệnh STOP trong frames.csv.")
        if not any(row.get("gesture_command") == "follow" for row in frames):
            issues.append("G0 chưa thấy lệnh THEO DÕI trong frames.csv.")
        if int((metadata.get("counts", {}) or {}).get("target_loss_events", 0) or 0) <= 0:
            issues.append("G0 chưa ghi nhận mất dấu mục tiêu trong chuỗi frame.")
        if not any("invalid_depth" in row.get("controller_input_state", "") for row in frames):
            issues.append("G0 chưa ghi nhận depth không hợp lệ và fallback lệnh 0.")
    if research_id and commands and not odometry:
        warnings.append("Có lệnh nhưng không có /odom; không thể kết luận chuyển động thực.")

    missing_reference_values = sum(
        not row.get("g_ref_m") for row in references
    )
    if missing_reference_values:
        warnings.append(
            f"{missing_reference_values} dòng tham chiếu thiếu g_ref; giữ trống, không thay bằng 0."
        )
    if research_id in {"C", "D"} and not references:
        warnings.append("Chưa có gap_reference; không báo sai số/khoảng hở tuyệt đối cho lượt này.")
    if research_id == "D" and metadata.get("research_condition_id") == "static_geometry" and not measurements:
        warnings.append("Lượt D tĩnh chưa có điểm hình học trong study_measurements.csv.")
    if research_id in {"A", "B"} and metadata.get("rgbd_recording", {}).get("active"):
        warnings.append("Metadata cho thấy RGB-D vẫn active; kiểm tra trạng thái đóng recorder sau khi kết thúc lượt.")

    stage_names = sorted({row.get("stage", "") for row in timings if row.get("stage")})
    return {
        "run_dir": str(run_dir),
        "run_id": metadata.get("run_id", run_dir.name),
        "study_id": research_id,
        "phase": metadata.get("research_phase", ""),
        "profile_id": metadata.get("research_profile_id", ""),
        "condition_id": metadata.get("research_condition_id", ""),
        "counts": {
            "frames": len(frames), "commands": len(commands), "odometry": len(odometry),
            "events": len(events), "stage_timing": len(timings),
            "gap_reference": len(references), "study_measurements": len(measurements),
        },
        "stage_names": stage_names,
        "passed": not issues,
        "issues": issues,
        "warnings": warnings,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dirs", nargs="+", type=Path)
    parser.add_argument("--write-report", action="store_true")
    args = parser.parse_args()
    results = [validate(path.resolve()) for path in args.run_dirs]
    for result in results:
        print(json.dumps(result, ensure_ascii=False, indent=2))
        if args.write_report:
            out_path = Path(result["run_dir"]) / "capture_validation.json"
            out_path.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return 0 if all(result["passed"] for result in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
