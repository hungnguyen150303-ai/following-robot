"""Persistent, restart-safe trial schedules for the four-study collector.

Only campaigns backed by implemented profiles are schedulable here.  The
operator still starts each recording and explicitly releases the robot motion
gate for live trials.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import random
import tempfile
import time
import uuid
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional


CAMPAIGN_DESCRIPTIONS = {
    "D_STATIC": "D tĩnh — 36 điểm (9 phiên × 4 khoảng cách)",
    "D_BRAKE": "D phanh — 6 lượt (2 tốc độ × tải cố định 0 kg × 3 lần)",
    "B_R0": "B pilot R0 — 9 lượt che khuất + 3 đối chứng không che",
}

BLOCKED_CAMPAIGNS = {
    "A_A0": "Chưa tạo lịch A0 vì S1/S2, replay runner và telemetry hàng đợi chưa được triển khai.",
    "C_LIVE": "Chưa tạo lịch C vì B1–B3, giới hạn phanh đã hiệu chỉnh và tham chiếu gap liên tục chưa sẵn sàng.",
    "B_R1_R2": "Chưa tạo lịch so sánh B vì R1/R2 chưa được triển khai.",
}


class ScheduleError(ValueError):
    """Raised when a campaign matrix is incomplete or unsafe to schedule."""


def _numeric_values(values: Iterable[Any], expected: int, label: str,
                    minimum: float, maximum: float) -> List[float]:
    result = []
    for raw in values:
        try:
            number = float(raw)
        except (TypeError, ValueError):
            raise ScheduleError(f"{label}: '{raw}' không phải số hợp lệ.")
        if not math.isfinite(number) or number < minimum or number > maximum:
            raise ScheduleError(
                f"{label}: mỗi giá trị phải trong [{minimum:g}, {maximum:g}]."
            )
        result.append(number)
    if len(result) != expected:
        raise ScheduleError(f"{label}: cần nhập đúng {expected} giá trị, hiện có {len(result)}.")
    if len(set(result)) != len(result):
        raise ScheduleError(f"{label}: các mức phải khác nhau.")
    return result


def parse_csv_numbers(text: str, expected: int, label: str,
                      minimum: float, maximum: float) -> List[float]:
    parts = [part.strip() for part in str(text).replace(";", ",").split(",") if part.strip()]
    return _numeric_values(parts, expected, label, minimum, maximum)


def build_trials(campaign: str, settings: Dict[str, Any], seed: int) -> List[Dict[str, Any]]:
    """Build an exactly specified, reproducibly randomized pilot schedule."""
    rng = random.Random(int(seed))
    trials: List[Dict[str, Any]] = []

    if campaign == "D_STATIC":
        distances = _numeric_values(settings.get("distances_m", []), 4,
                                    "Bốn khoảng cách D tĩnh (m)", 0.2, 8.0)
        pitches = _numeric_values(settings.get("pitches_deg", []), 3,
                                  "Ba góc pitch (độ, dương là chĩa xuống)", -45.0, 45.0)
        try:
            camera_height = float(settings.get("camera_height_m"))
            front_offset = float(settings.get("front_offset_m"))
        except (TypeError, ValueError):
            raise ScheduleError("Nhập chiều cao tâm camera và offset tới datum mép trước đã đo.")
        if (not math.isfinite(camera_height) or camera_height <= 0
                or not math.isfinite(front_offset) or front_offset <= 0):
            raise ScheduleError("Chiều cao camera và offset đo thực tế phải lớn hơn 0.")
        # One RGB-D bag per independent placement/pitch; four point samples
        # inside that run keep storage use manageable and preserve frame links.
        for placement in (1, 2, 3):
            for pitch_index, pitch in enumerate(pitches, start=1):
                point_order = list(range(1, 5))
                rng.shuffle(point_order)
                trials.append({
                    "study_id": "D", "phase": "pilot", "profile_id": "D_STATIC",
                    "condition_id": "static_geometry", "block_id": pitch_index,
                    "repeat_id": placement, "placement_index": placement,
                    "pitch_index": pitch_index, "pitch_deg": pitch,
                    "partition": "held_out_test" if placement == 3 else "calibration",
                    "planned_distances_m": {str(i): distances[i - 1] for i in range(1, 5)},
                    "point_order": point_order, "point_cursor": 0,
                    "required_measurements": 4,
                    "instructions": (
                        f"Đặt camera độc lập lần {placement}/3, đặt pitch {pitch:g}°. "
                        "Lần 1–2 thuộc calibration; lần 3 giữ riêng làm held-out. "
                        "Tại mỗi vị trí mục tiêu, dùng thước/phép đo ngoài theo cùng datum, "
                        "chọn điểm đánh dấu trên ảnh và ghi đủ 4 khoảng cách theo thứ tự hiện trên giao diện."
                    ),
                })
        rng.shuffle(trials)
        return trials

    if campaign == "D_BRAKE":
        speeds = sorted(_numeric_values(settings.get("speed_caps_mps", []), 2,
                                        "Hai giới hạn tốc độ (m/s)", 0.04, 0.35))
        payloads = _numeric_values(settings.get("payloads_kg", [0.0]), 1,
                                   "Tải thêm cố định (kg)", 0.0, 0.0)
        floor_type = str(settings.get("floor_type", "")).strip()
        if not floor_type:
            raise ScheduleError("Nhập loại sàn trước khi lập lịch D phanh.")
        for repeat in range(1, 4):
            block = []
            for speed_index, speed in enumerate(speeds, start=1):
                payload = payloads[0]
                block.append({
                    "study_id": "D", "phase": "pilot", "profile_id": "D_BRAKE",
                    "condition_id": (
                        f"brake_speed_{'low' if speed_index == 1 else 'high'}_no_load"
                    ),
                    "block_id": repeat, "repeat_id": repeat,
                    "speed_target_mps": speed, "speed_cap_mps": speed,
                    "payload_kg": payload, "floor_type": floor_type,
                    "instructions": (
                        f"D phanh, block {repeat}/3: dùng MiR và sàn lab cố định, "
                        f"không tải bổ sung (0 kg), giới hạn tốc độ {speed:g} m/s. "
                        "Pin được ghi tự động nếu robot cung cấp telemetry; nếu không, "
                        "log sẽ ghi unknown. Bật bám theo chỉ sau khi giám sát sẵn sàng; "
                        "đạt chuyển động ổn định, đánh dấu stop_command, chờ brake_start/robot_rest "
                        "từ odometry, rồi khóa chuyển động và kết thúc lượt."
                    ),
                })
            rng.shuffle(block)
            trials.extend(block)
        return trials

    if campaign == "B_R0":
        # A baseline-only, exploratory schedule. It is deliberately not labelled
        # as the planned R0/R1/R2 comparison because R1 and R2 are not present.
        conditions = ("partial_occlusion", "full_occlusion", "decoy_first", "no_occlusion")
        for block in range(1, 4):
            block_trials = []
            for condition in conditions:
                block_trials.append({
                    "study_id": "B", "phase": "pilot", "profile_id": "R0",
                    "condition_id": condition, "block_id": block, "repeat_id": block,
                    "instructions": (
                        f"B pilot R0, block {block}/3 — {condition}. Đăng ký đúng owner, chờ tracking ổn định, "
                        "đặt camera ngoài ghi được owner/decoy/vật che và hai mốc đồng bộ. "
                        "Đánh dấu sync đầu/cuối, occlusion_start và các mốc nhìn thấy/nhận danh tính/nhả khóa "
                        "khi chúng xảy ra. Với no_occlusion, không che mục tiêu. Giám sát dừng robot; "
                        "đây là pilot R0, chưa phải so sánh R0/R1/R2."
                    ),
                })
            rng.shuffle(block_trials)
            trials.extend(block_trials)
        return trials

    raise ScheduleError(f"Chiến dịch '{campaign}' chưa được cho phép lập lịch.")


class ResearchSession:
    """Atomic JSON persistence for a resumable ordered collection session."""

    SCHEMA_VERSION = 1
    TERMINAL_TASK_STATES = {"completed", "skipped", "retried"}

    def __init__(self, path: Path, data: Dict[str, Any]):
        self.path = Path(path)
        self.data = data

    @classmethod
    def create(cls, root: Path, campaign: str, settings: Dict[str, Any],
               software_snapshot: Dict[str, Any], operator_id: str,
               seed: Optional[int] = None) -> "ResearchSession":
        if campaign not in CAMPAIGN_DESCRIPTIONS:
            raise ScheduleError(BLOCKED_CAMPAIGNS.get(campaign, "Chiến dịch không hợp lệ."))
        if not str(operator_id).strip():
            raise ScheduleError("Nhập mã người vận hành trước khi tạo phiên.")
        seed = int(seed if seed is not None else time.time_ns() % (2**31))
        trials = build_trials(campaign, settings, seed)
        session_id = time.strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:8]
        root = Path(root)
        root.mkdir(parents=True, exist_ok=True)
        path = root / f"{session_id}.json"
        tasks = []
        for index, trial in enumerate(trials, start=1):
            tasks.append({
                **trial,
                "task_id": f"{campaign}-{index:03d}",
                "sequence_index": index,
                "status": "pending",
                "attempt": 1,
                "retry_of": "",
                "run_id": "",
                "run_dir": "",
                "validation": None,
            })
        data = {
            "schema_version": cls.SCHEMA_VERSION,
            "session_id": session_id,
            "campaign": campaign,
            "campaign_title": CAMPAIGN_DESCRIPTIONS[campaign],
            "created_at_unix": time.time(),
            "updated_at_unix": time.time(),
            "operator_id": str(operator_id).strip(),
            "seed": seed,
            "settings": settings,
            "frozen_plan": {
                "campaign": campaign,
                "seed": seed,
                "settings": settings,
                "trials": trials,
            },
            "plan_sha256": "",
            "software_snapshot": software_snapshot,
            "state": "active",
            "tasks": tasks,
        }
        data["plan_sha256"] = cls._digest(data["frozen_plan"])
        session = cls(path, data)
        session.save()
        return session

    @classmethod
    def load(cls, path: Path) -> "ResearchSession":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        if data.get("schema_version") != cls.SCHEMA_VERSION:
            raise ScheduleError("Phiên có phiên bản định dạng không tương thích.")
        if data.get("plan_sha256") != cls._digest(data.get("frozen_plan", {})):
            raise ScheduleError("Ma trận phiên đã bị thay đổi; không thể tiếp tục phiên đã khóa.")
        session = cls(Path(path), data)
        changed = False
        for task in data.get("tasks", []):
            if task.get("status") == "running":
                task["status"] = "interrupted"
                task["interrupted_at_unix"] = time.time()
                changed = True
        if changed:
            session.save()
        return session

    def save(self) -> None:
        self.data["updated_at_unix"] = time.time()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        payload = json.dumps(self.data, ensure_ascii=False, indent=2, sort_keys=True) + "\n"
        fd, temp_name = tempfile.mkstemp(prefix=self.path.name + ".", suffix=".tmp",
                                        dir=str(self.path.parent))
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                handle.write(payload)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(temp_name, self.path)
        finally:
            if os.path.exists(temp_name):
                os.unlink(temp_name)

    @property
    def tasks(self) -> List[Dict[str, Any]]:
        return self.data["tasks"]

    def current_task(self) -> Optional[Dict[str, Any]]:
        for task in self.tasks:
            if task.get("status") in {"running", "incomplete", "interrupted"}:
                return task
        return next((task for task in self.tasks if task.get("status") == "pending"), None)

    def mark_started(self, task_id: str) -> None:
        task = self._task(task_id)
        if task.get("status") != "pending":
            raise ScheduleError("Chỉ lượt đang chờ mới được bắt đầu.")
        task.update(status="running", started_at_unix=time.time(), validation=None)
        self.data["state"] = "active"
        self.save()

    def attach_run(self, task_id: str, run_id: str = "", run_dir: str = "") -> None:
        task = self._task(task_id)
        if run_id:
            task["run_id"] = run_id
        if run_dir:
            task["run_dir"] = run_dir
        self.save()

    def update_point_cursor(self, task_id: str, point_cursor: int) -> None:
        task = self._task(task_id)
        point_cursor = int(point_cursor)
        if not 0 <= point_cursor <= int(task.get("required_measurements", 0)):
            raise ScheduleError("Vị trí điểm đo ngoài phạm vi ma trận.")
        task["point_cursor"] = point_cursor
        self.save()

    def mark_finalized(self, task_id: str, run_dir: str, validation: Dict[str, Any]) -> None:
        task = self._task(task_id)
        task["run_dir"] = str(run_dir)
        task["ended_at_unix"] = time.time()
        task["validation"] = validation
        task["status"] = "completed" if validation.get("passed") else "incomplete"
        self.data["state"] = "active"
        self.save()

    def mark_start_failed(self, task_id: str, message: str) -> None:
        task = self._task(task_id)
        if task.get("status") == "running" and not task.get("run_dir"):
            task.update(status="pending", start_error=str(message), started_at_unix=None)
            self.save()

    def skip(self, task_id: str, reason: str) -> None:
        task = self._task(task_id)
        if task.get("status") not in {"pending", "incomplete", "interrupted"}:
            raise ScheduleError("Không thể bỏ qua lượt đang ghi hoặc đã kết thúc.")
        if not str(reason).strip():
            raise ScheduleError("Ghi lý do bỏ qua để giữ lại trong tiến độ.")
        task.update(status="skipped", skip_reason=str(reason).strip(), ended_at_unix=time.time())
        self.save()

    def retry(self, task_id: str) -> Dict[str, Any]:
        task = self._task(task_id)
        if task.get("status") not in {"incomplete", "interrupted"}:
            raise ScheduleError("Chỉ lượt thiếu dữ liệu hoặc gián đoạn mới được thử lại.")
        retry_number = 1 + sum(1 for item in self.tasks if item.get("retry_of") == task_id)
        duplicate = {key: value for key, value in task.items()
                     if key not in {"validation", "run_id", "run_dir", "started_at_unix",
                                    "ended_at_unix", "interrupted_at_unix", "skip_reason"}}
        duplicate.update({
            "task_id": f"{task_id}-retry{retry_number}",
            "sequence_index": len(self.tasks) + 1,
            "status": "pending", "attempt": retry_number + 1,
            "retry_of": task_id, "run_id": "", "run_dir": "", "validation": None,
            "point_cursor": 0,
        })
        task["status"] = "retried"
        original_index = self.tasks.index(task)
        self.tasks.insert(original_index + 1, duplicate)
        for index, item in enumerate(self.tasks, start=1):
            item["sequence_index"] = index
        self.save()
        return duplicate

    def pause(self) -> None:
        self.data["state"] = "paused"
        self.save()

    def resume(self) -> None:
        self.data["state"] = "active"
        self.save()

    def cancel(self, reason: str) -> None:
        self.data["state"] = "cancelled"
        self.data["cancel_reason"] = str(reason).strip()
        self.data["cancelled_at_unix"] = time.time()
        self.save()

    def finish_if_done(self) -> bool:
        done = all(task.get("status") in self.TERMINAL_TASK_STATES for task in self.tasks)
        if done:
            self.data["state"] = "completed"
            self.save()
        return done

    def summary(self) -> Dict[str, int]:
        states = ("pending", "running", "completed", "incomplete", "interrupted", "skipped", "retried")
        return {state: sum(task.get("status") == state for task in self.tasks) for state in states}

    def _task(self, task_id: str) -> Dict[str, Any]:
        for task in self.tasks:
            if task.get("task_id") == task_id:
                return task
        raise ScheduleError(f"Không tìm thấy lượt {task_id}.")

    @staticmethod
    def _digest(value: Dict[str, Any]) -> str:
        raw = json.dumps(value, sort_keys=True, ensure_ascii=False, separators=(",", ":"))
        return hashlib.sha256(raw.encode("utf-8")).hexdigest()


def snapshot_digest(snapshot: Dict[str, Any]) -> str:
    raw = json.dumps(snapshot, sort_keys=True, ensure_ascii=False, separators=(",", ":"))
    return hashlib.sha256(raw.encode("utf-8")).hexdigest()
