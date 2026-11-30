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

    def __init__(self, control_mode, parent=None):
        super().__init__(parent)
        self._closing = False
        self.control_mode = control_mode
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
            "font-weight:bold;color:#b02a37" if control_mode == "live"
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
        self.g0_rgbd_check.toggled.connect(self._refresh)
        preflight_layout.addWidget(self.g0_rgbd_check)
        self.consent_check = QCheckBox(
            "Đã chốt đồng thuận và quyền sử dụng hình ảnh cho lượt có người"
        )
        self.consent_check.toggled.connect(self._refresh)
        preflight_layout.addWidget(self.consent_check)
        self.reference_check = QCheckBox(
            "Đã chuẩn bị video/nguồn tham chiếu độc lập đồng bộ theo nghiên cứu"
        )
        self.reference_check.toggled.connect(self._refresh)
        preflight_layout.addWidget(self.reference_check)
        self.safety_check = QCheckBox(
            "Đã kiểm tra khu vực, vai trò giám sát và dừng vật lý theo quy trình lab"
        )
        self.safety_check.toggled.connect(self._refresh)
        preflight_layout.addWidget(self.safety_check)
        storage_root = os.environ.get("EXPERIMENT_LOG_ROOT", "/app/experiments/logs")
        try:
            free_gib = shutil.disk_usage(storage_root).free / (1024 ** 3)
            storage_text = f"Dung lượng còn trống tại nơi ghi log: {free_gib:.1f} GiB. Đo dung lượng bag ngắn trước khi lên cả block."
        except OSError:
            storage_text = "Chưa đọc được dung lượng thư mục log; kiểm tra ổ đĩa trước khi ghi bag."
        self.storage_label = QLabel(storage_text)
        self.storage_label.setWordWrap(True)
        self.storage_label.setStyleSheet("color:#8a3b12")
        preflight_layout.addWidget(self.storage_label)

        self.instructions = QTextEdit()
        self.instructions.setReadOnly(True)
        self.instructions.setMinimumHeight(210)
        self.metrics_label = QLabel()
        self.metrics_label.setWordWrap(True)
        self.ready_label = QLabel()
        self.ready_label.setWordWrap(True)
        self.ready_label.setStyleSheet("font-weight:bold;color:#8a3b12")

        form = QFormLayout()
        form.addRow("Nghiên cứu:", self.study_combo)
        form.addRow("Giai đoạn:", self.phase_combo)
        form.addRow("Cấu hình:", self.profile_combo)
        form.addRow("Điều kiện:", self.condition_combo)
        form.addRow("Block:", self.block_spin)
        form.addRow("Lượt lặp:", self.repeat_spin)
        form.addRow("Mã người tham gia:", self.participant_edit)
        form.addRow("Mã người vận hành:", self.operator_edit)
        form.addRow("Ghi chú:", self.notes_edit)
        form.addRow("Giới hạn tốc độ D phanh (m/s):", self.speed_target_edit)
        form.addRow("Tải thêm (kg):", self.payload_edit)
        form.addRow("Sàn:", self.floor_edit)
        form.addRow("Pin MiR (%):", self.battery_edit)
        form.addRow("Firmware MiR:", self.robot_firmware_edit)
        form.addRow("Vị trí/phân bố tải:", self.payload_position_edit)

        self.event_combo = QComboBox()
        self.event_button = QPushButton("Đánh dấu sự kiện")
        self.event_button.clicked.connect(self._mark_event)
        self.event_button.setEnabled(False)
        event_layout = QHBoxLayout()
        event_layout.addWidget(self.event_combo, 1)
        event_layout.addWidget(self.event_button)

        self.start_button = QPushButton("Bắt đầu ghi lượt pilot")
        self.start_button.setStyleSheet("background:#198754;color:white;font-weight:bold;padding:7px")
        self.start_button.clicked.connect(self._start_run)
        self.stop_button = QPushButton("Kết thúc lượt và dừng lệnh")
        self.stop_button.setStyleSheet("background:#dc3545;color:white;font-weight:bold;padding:7px")
        self.stop_button.clicked.connect(self._stop_run)
        self.stop_button.setEnabled(False)
        self.motion_button = QPushButton("Mở khóa chuyển động trong lượt")
        self.motion_button.setCheckable(True)
        self.motion_button.toggled.connect(self._toggle_motion)
        self.motion_button.setEnabled(False)
        run_buttons = QHBoxLayout()
        run_buttons.addWidget(self.start_button)
        run_buttons.addWidget(self.stop_button)
        run_buttons.addWidget(self.motion_button)

        self.status_label = QLabel("Chưa bắt đầu lượt nghiên cứu")
        self.status_label.setWordWrap(True)
        self.progress_label = QLabel("Tiến độ nghiên cứu này: chưa có lượt mới.")
        self.progress_label.setWordWrap(True)
        self.elapsed_label = QLabel("Thời gian: 00:00")
        self.run_dir_label = QLabel("Thư mục dữ liệu: --")
        self.run_dir_label.setWordWrap(True)
        self.operator_state_label = QLabel("Trạng thái tracking: --")
        self.controller_state_label = QLabel("Trạng thái điều khiển: --")

        self.gap_spin = QDoubleSpinBox()
        self.gap_spin.setRange(0.0, 20.0)
        self.gap_spin.setDecimals(3)
        self.gap_spin.setSpecialValueText("Nhập g_ref")
        self.reference_method = QComboBox()
        for method, label in (
            ("laser_rangefinder", "Thước laser đã kiểm tra"),
            ("calibrated_video", "Video ngoài đã hiệu chuẩn"),
            ("surveyed_floor_marks", "Mốc sàn đã đo"),
        ):
            self.reference_method.addItem(label, method)
        self.reference_datum = QLineEdit()
        self.reference_datum.setPlaceholderText("Datum, ví dụ mép trước MiR → mặt phẳng mục tiêu")
        self.reference_uncertainty = QDoubleSpinBox()
        self.reference_uncertainty.setRange(0.0, 2.0)
        self.reference_uncertainty.setDecimals(4)
        self.reference_uncertainty.setSuffix(" m")
        self.reference_uncertainty.setSpecialValueText("Nhập độ bất định")
        self.reference_button = QPushButton("Ghi mẫu tham chiếu độc lập")
        self.reference_button.clicked.connect(self._record_reference)
        self.reference_button.setEnabled(False)

        reference_box = QGroupBox("Tham chiếu độc lập — chỉ dùng cho C/D")
        reference_layout = QGridLayout(reference_box)
        reference_layout.addWidget(QLabel("g_ref:"), 0, 0)
        reference_layout.addWidget(self.gap_spin, 0, 1)
        reference_layout.addWidget(QLabel("Phương pháp:"), 0, 2)
        reference_layout.addWidget(self.reference_method, 0, 3)
        reference_layout.addWidget(QLabel("Datum:"), 1, 0)
        reference_layout.addWidget(self.reference_datum, 1, 1, 1, 3)
        reference_layout.addWidget(QLabel("Bất định dụng cụ:"), 2, 0)
        reference_layout.addWidget(self.reference_uncertainty, 2, 1)
        reference_layout.addWidget(self.reference_button, 2, 2, 1, 2)
        reference_layout.addWidget(QLabel(
            "Mỗi lần bấm chỉ ghi một mẫu. Chuỗi gap liên tục phải được annotation/import từ video hoặc thiết bị ngoài đã đồng bộ."
        ), 3, 0, 1, 4)

        self.point_distance_index = QSpinBox()
        self.point_distance_index.setRange(1, 4)
        self.point_placement_index = QSpinBox()
        self.point_placement_index.setRange(1, 3)
        self.point_placement_index.setToolTip(
            "Placement 1–2 dùng hiệu chuẩn; placement 3 được giữ riêng làm kiểm tra."
        )
        self.point_pitch = QDoubleSpinBox()
        self.point_pitch.setRange(-45.0, 45.0)
        self.point_pitch.setDecimals(2)
        self.point_pitch.setSuffix("°")
        self.point_pitch.setValue(30.0)
        self.point_height = QDoubleSpinBox()
        self.point_height.setRange(0.0, 3.0)
        self.point_height.setDecimals(3)
        self.point_height.setSuffix(" m")
        self.point_height.setSpecialValueText("Chưa nhập số đo")
        self.point_height.setValue(0.0)
        self.point_height.setToolTip("Nhập chiều cao tâm quang học đo thực tế trước khi lập phiên D tĩnh.")
        self.point_offset = QDoubleSpinBox()
        self.point_offset.setRange(0.0, 3.0)
        self.point_offset.setDecimals(3)
        self.point_offset.setSuffix(" m")
        self.point_offset.setSpecialValueText("Chưa nhập số đo")
        self.point_offset.setValue(0.0)
        self.point_offset.setToolTip("Nhập khoảng cách từ tâm camera tới datum mép trước MiR đã đo.")
        self.point_g_ref = QDoubleSpinBox()
        self.point_g_ref.setRange(0.0, 20.0)
        self.point_g_ref.setDecimals(3)
        self.point_pixel_x = QSpinBox()
        self.point_pixel_x.setRange(0, 4096)
        self.point_pixel_y = QSpinBox()
        self.point_pixel_y.setRange(0, 4096)
        self.point_note = QLineEdit()
        self.point_note.setPlaceholderText("Mã lần đặt / điều kiện ánh sáng")
        self.point_button = QPushButton("Ghi điểm hình học vào lượt")
        self.point_button.clicked.connect(self._record_geometry_point)
        self.point_button.setEnabled(False)
        point_box = QGroupBox("D tĩnh — ghi một điểm trong ma trận 36 điểm")
        point_layout = QFormLayout(point_box)
        point_layout.addRow("Chỉ số khoảng cách (1–4):", self.point_distance_index)
        po