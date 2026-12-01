"""Vietnamese operator guide and manual run capture for studies A–D."""

import csv
import hashlib
import json
import math
import os
import shutil
import time
from pathlib import Path

from PyQt5.QtCore import QTimer, Qt, pyqtSignal
from PyQt5.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

from research_protocol import COMMON_PREFLIGHT, SOURCE_VERSION_PATHS, STUDIES
from research_scheduler import (
    BLOCKED_CAMPAIGNS,
    CAMPAIGN_DESCRIPTIONS,
    ResearchSession,
    ScheduleError,
    parse_csv_numbers,
    snapshot_digest,
)


class ResearchPanel(QWidget):
    """Shows the new four-study protocol and records operator-marked runs."""

    run_start_requested = pyqtSignal(dict)
    run_stop_requested = pyqtSignal(dict)
    event_requested = pyqtSignal(str, dict)
    ground_truth_requested = pyqtSignal(float, dict)
    study_measurement_requested = pyqtSignal(dict)
    motion_inhibit_requested = pyqtSignal(bool)

    CONDITION_OPTIONS = {
        "A": ["one_person", "crossing", "high_detection_load"],
        "B": ["partial_occlusion", "full_occlusion", "decoy_first", "no_occlusion"],
        "C": ["uniform_timing", "jitter", "short_drops", "target_motion_low", "target_motion_high"],
        "D": ["static_geometry", "brake_speed_low_load_low", "brake_speed_low_load_high", "brake_speed_high_load_low", "brake_speed_high_load_high"],
    }
    CONDITION_LABELS = {
        "one_person": "Một người",
        "crossing": "Có người cắt ngang",
        "high_detection_load": "Nhiều detection / tải cao",
        "partial_occlusion": "Che một phần, giữ được dấu",
        "full_occlusion": "Che kín, owner xuất hiện lại",
        "decoy_first": "Decoy xuất hiện trước owner",
        "no_occlusion": "Đối chứng không che",
        "uniform_timing": "Nhịp quan sát đều",
        "jitter": "Jitter thời gian xử lý",
        "short_drops": "Rớt khung ngắn",
        "target_motion_low": "Tốc độ mục tiêu thấp",
        "target_motion_high": "Tốc độ mục tiêu cao",
        "static_geometry": "Đo hình học tĩnh",
        "brake_speed_low_load_low": "Phanh: tốc độ thấp, tải thấp",
        "brake_speed_low_load_high": "Phanh: tốc độ thấp, tải cao",
        "brake_speed_high_load_low": "Phanh: tốc độ cao, tải thấp",
        "brake_speed_high_load_high": "Phanh: tốc độ cao, tải cao",
    }
    ODOM_AUTOMATIC_EVENTS = {"brake_start", "robot_rest", "resume_motion"}

    def __init__(self, control_mode, parent=None, demo_mode=False):
        super().__init__(parent)
        self._closing = False
        self.control_mode = control_mode
        self.demo_mode = bool(demo_mode)
        self._software_snapshot = self._compute_current_software_snapshot()
        self.run_active = False
        self.run_started_at = None
        self.current_phase_id = ""
        self.collection_stage = "four_studies"
        self.auto_state = "manual"
        self.current_task = None
        self.current_run_quality = None
        self.research_session = None
        self.current_schedule_trial = None
        self._loaded_schedule_task_id = ""
        self._schedule_pause_state = False
        self._selected_study = "A"
        self._geometry_pixel_selected = False

        self.mode_label = QLabel(self._mode_text())
        self.mode_label.setWordWrap(True)
        self.mode_label.setStyleSheet(
            "font-weight:bold;color:#a65e00" if self.demo_mode
            else "font-weight:bold;color:#b02a37" if control_mode == "live"
            else "font-weight:bold;color:#198754"
        )

        self.study_combo = QComboBox()
        for study_id, study in STUDIES.items():
            self.study_combo.addItem(study["title"], study_id)
        self.study_combo.currentIndexChanged.connect(self._refresh)

        self.phase_combo = QComboBox()
        self.phase_combo.addItem("G0 — kiểm tra hệ thống", "preflight")
        self.phase_combo.addItem("G1 — kiểm tra MiR tốc độ thấp", "g1")
        self.phase_combo.addItem("G2 — pilot", "pilot")
        self.phase_combo.addItem("G3 — đánh giá chính", "evaluation")
        self.phase_combo.currentIndexChanged.connect(self._refresh)

        self.profile_combo = QComboBox()
        self.profile_combo.currentIndexChanged.connect(self._refresh)
        self.condition_combo = QComboBox()
        self.condition_combo.currentIndexChanged.connect(self._refresh)

        self.block_spin = QSpinBox()
        self.block_spin.setRange(1, 999)
        self.repeat_spin = QSpinBox()
        self.repeat_spin.setRange(1, 999)
        self.participant_edit = QLineEdit()
        self.participant_edit.setPlaceholderText("Mã ẩn danh, ví dụ P01")
        self.operator_edit = QLineEdit()
        self.operator_edit.setPlaceholderText("Mã người vận hành")
        self.notes_edit = QLineEdit()
        self.notes_edit.setPlaceholderText("Bất thường, lệch bố trí, can thiệp…")
        self.speed_target_edit = QLineEdit()
        self.speed_target_edit.setPlaceholderText("m/s — bắt buộc với D phanh")
        self.payload_edit = QLineEdit()
        self.payload_edit.setPlaceholderText("kg — nhập 0 nếu không tải thêm")
        self.floor_edit = QLineEdit()
        self.floor_edit.setPlaceholderText("Loại sàn / tình trạng bề mặt")
        self.battery_edit = QLineEdit()
        self.battery_edit.setPlaceholderText("% theo màn hình MiR")
        self.robot_firmware_edit = QLineEdit()
        self.robot_firmware_edit.setPlaceholderText("Firmware MiR (ghi unknown nếu chưa đọc được)")
        self.payload_position_edit = QLineEdit()
        self.payload_position_edit.setPlaceholderText("Vị trí tải (ghi không tải bổ sung nếu 0 kg)")
        for edit in (
            self.speed_target_edit, self.payload_edit,
            self.floor_edit, self.battery_edit, self.robot_firmware_edit,
            self.payload_position_edit,
        ):
            edit.textChanged.connect(self._refresh)

        self.preflight_checks = []
        preflight_box = QGroupBox("G0/G1 — xác nhận chuẩn bị")
        preflight_layout = QVBoxLayout(preflight_box)
        for label in COMMON_PREFLIGHT:
            checkbox = QCheckBox(label)
            checkbox.toggled.connect(self._refresh)
            self.preflight_checks.append(checkbox)
            preflight_layout.addWidget(checkbox)
        self.g0_rgbd_check = QCheckBox(
            "G0: ghi bag RGB-D ngắn, mở đọc lại và kiểm tra dung lượng (bắt buộc)"
        )
        self.g0_rgbd_check.setChecked(True)
        self.g0_rgbd_check.setEnabled(False)
        self.g0_rgbd_check.toggled.connect(self._refres