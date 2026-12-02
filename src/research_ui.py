"""Vietnamese operator guide and manual run capture for studies A–D."""

import csv
import hashlib
import json
import math
import os
import shutil
import time
import traceback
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

from research_protocol import (
    COMMON_PREFLIGHT,
    LAB_SETUP,
    RUN_TIMING_POLICIES,
    SOURCE_VERSION_PATHS,
    STUDIES,
)
from research_scheduler import (
    BLOCKED_CAMPAIGNS,
    CAMPAIGN_DESCRIPTIONS,
    ResearchSession,
    ScheduleError,
    parse_csv_numbers,
    snapshot_digest,
)


# Exact earlier snapshots changed only the post-G1 user workflow. G0/G1
# capture, motion policy, protocol, and model sources are still fingerprinted.
GUIDANCE_ONLY_COMPATIBLE_UI_HASHES = {
    "81079eae4f937b485b7f6d2da288c2b426ae678bf4d01276045e1c99ecf40fbf",
}
GUIDANCE_ONLY_COMPATIBLE_MAIN_HASHES = {
    "cfca47ae18e5b3607ec46a516e21a45120edb84fbb61a48c01648269ca3e1837",
}
COMPATIBLE_INSIGHTFACE_CACHE_COMPOSE_HASHES = {
    "336368106a1da98e1d12436b02fcd42d8cc2f26fc469a5870fff6c01f0cea298",
}


class ResearchPanel(QWidget):
    """Shows the new four-study protocol and records operator-marked runs."""

    run_start_requested = pyqtSignal(dict)
    run_stop_requested = pyqtSignal(dict)
    event_requested = pyqtSignal(str, dict)
    ground_truth_requested = pyqtSignal(float, dict)
    study_measurement_requested = pyqtSignal(dict)
    motion_inhibit_requested = pyqtSignal(bool)
    automatic_odom_event = pyqtSignal(str)
    g1_odometry_sample = pyqtSignal(float, float, float)

    CONDITION_OPTIONS = {
        "A": ["one_person", "crossing", "high_detection_load"],
        "B": ["partial_occlusion", "full_occlusion", "decoy_first", "no_occlusion"],
        "C": ["uniform_timing", "jitter", "short_drops", "target_motion_low", "target_motion_high"],
        "D": ["static_geometry", "brake_speed_low_no_load", "brake_speed_high_no_load"],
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
        "brake_speed_low_no_load": "Phanh: tốc độ thấp, không tải bổ sung",
        "brake_speed_high_no_load": "Phanh: tốc độ cao, không tải bổ sung",
    }
    ODOM_AUTOMATIC_EVENTS = {"brake_start", "robot_rest", "resume_motion"}

    def __init__(self, control_mode, parent=None):
        super().__init__(parent)
        self._closing = False
        self.control_mode = control_mode
        self._software_snapshot = self._compute_current_software_snapshot()
        self.run_active = False
        self.run_started_at = None
        self._research_run_started_monotonic = None
        self.current_phase_id = ""
        self.collection_stage = "four_studies"
        self.auto_state = "manual"
        self.current_task = None
        self.current_run_quality = None
        self.research_session = None
        self.current_schedule_trial = None
        self._loaded_schedule_task_id = ""
        self._schedule_pause_state = False
        self._g2_handoff_running = False
        self._auto_sensor_only = False
        self._auto_brake_only = False
        self._auto_guided_workflow = False
        self._auto_start_queued = False
        self._auto_distance_stable_frames = 0
        self._auto_brake_moving_duration_s = 0.0
        self._auto_brake_last_moving_sample = None
        self._auto_brake_stop_requested = False
        self._auto_brake_pre_stop_speed_mps = None
        self._auto_brake_start_logged = False
        self._auto_pause_after_run = False
        self._auto_stop_gesture_latched = False
        self._selected_study = "A"
        self._geometry_pixel_selected = False
        self._g0_auto_events = set()
        self._g0_target_seen = False
        self._g0_loss_frames = 0
        self._g0_start_monotonic = None
        self._g0_stop_queued = False
        self._g0_run_completed = False
        self._g0_owner_registered = False
        self._g0_last_prompt = ""
        self._g0_last_gesture_command = None
        self._g0_gesture_baseline_set = False
        self._g0_loss_frame_threshold = 15
        self._g0_start_gesture_frames = 0
        self._g0_frame_count = 0
        self._g1_last_gesture_command = None
        self._g1_stop_event_logged = False
        self._g1_start_gesture_frames = 0
        self._g1_start_rearm_required = False
        self._g1_run_started_monotonic = None
        self._g1_last_moving_sample_monotonic = None
        self._g1_moving_duration_s = 0.0
        self._g1_moving_odom_samples = 0
        self._g1_frame_count = 0
        self._g1_auto_stop_queued = False
        self._g1_auto_timeout = False
        self._g1_gate_complete = False
        self._latest_odom_speed_mps = None
        self._latest_odom_angular_speed_rps = None
        self._odom_rest_since_monotonic = None
        self._research_stop_event_seen = False
        self._auto_stop_waiting_for_rest = False
        self._auto_timeout_reason = ""
        self._b_target_loss_seen = False
        self._b_reacquisition_complete_at = None
        self._b_reacquisition_source = ""
        self._b_no_occlusion_start_at = None
        self._b_owner_was_present = False
        self._b_no_occlusion_target_frames = 0
        self.automatic_odom_event.connect(self._handle_automatic_odom_event)
        self.g1_odometry_sample.connect(self._observe_g1_odometry)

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
        self.participant_edit.setText(LAB_SETUP["participant_code"])
        self.participant_edit.setReadOnly(True)
        self.operator_edit = QLineEdit()
        self.operator_edit.setText(os.environ.get("EXPERIMENT_OPERATOR_ID", LAB_SETUP["operator_id"]))
        self.operator_edit.setReadOnly(True)
        self.notes_edit = QLineEdit()
        self.notes_edit.setPlaceholderText("Bất thường, lệch bố trí, can thiệp…")
        self.speed_target_edit = QLineEdit()
        self.speed_target_edit.setText("0.05")
        self.speed_target_edit.setPlaceholderText("m/s — tự đặt theo lượt")
        self.speed_target_edit.setReadOnly(True)
        self.payload_edit = QLineEdit()
        self.payload_edit.setText(str(LAB_SETUP["payload_kg"]))
        self.payload_edit.setReadOnly(True)
        self.floor_edit = QLineEdit()
        self.floor_edit.setText(LAB_SETUP["floor_type"])
        self.floor_edit.setReadOnly(True)
        self.battery_edit = QLineEdit()
        self.battery_edit.setText(LAB_SETUP["battery_soc_pct"])
        self.battery_edit.setReadOnly(True)
        self.robot_firmware_edit = QLineEdit()
        self.robot_firmware_edit.setText(LAB_SETUP["robot_firmware"])
        self.robot_firmware_edit.setReadOnly(True)
        self.payload_position_edit = QLineEdit()
        self.payload_position_edit.setText(LAB_SETUP["payload_position"])
        self.payload_position_edit.setReadOnly(True)
        for edit in (
            self.speed_target_edit, self.payload_edit,
            self.floor_edit, self.battery_edit, self.robot_firmware_edit,
            self.payload_position_edit,
        ):
            edit.textChanged.connect(self._refresh)

        self.preflight_checks = []
        self.preflight_box = QGroupBox("G0/G1 — kiểm tra tự động")
        preflight_layout = QVBoxLayout(self.preflight_box)
        self.preflight_status_label = QLabel(
            "Các mục được đối chiếu tự động từ cấu hình, dung lượng và log G0; không cần bấm xác nhận."
        )
        self.preflight_status_label.setWordWrap(True)
        preflight_layout.addWidget(self.preflight_status_label)
        for label in COMMON_PREFLIGHT:
            checkbox = QCheckBox(label)
            checkbox.setEnabled(False)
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
            "Người tham gia P01 đã đồng ý ghi hình cho nghiên cứu"
        )
        self.consent_check.toggled.connect(self._refresh)
        preflight_layout.addWidget(self.consent_check)
        self.reference_check = QCheckBox(
            "Đã chuẩn bị video/nguồn tham chiếu độc lập đồng bộ theo nghiên cứu"
        )
        self.reference_check.toggled.connect(self._refresh)
        preflight_layout.addWidget(self.reference_check)
        self.safety_check = QCheckBox(
            "An toàn lab đã được xác nhận; giữ nút dừng vật lý trong tầm với"
        )
        self.safety_check.setChecked(True)
        self.safety_check.setEnabled(False)
        self.safety_check.toggled.connect(self._refresh)
        preflight_layout.addWidget(self.safety_check)
        storage_root = os.environ.get("EXPERIMENT_LOG_ROOT", "/app/experiments/logs")
        try:
            free_gib = shutil.disk_usage(storage_root).free / (1024 ** 3)
            storage_text = f"Dung lượng còn trống: {free_gib:.1f} GiB. Ứng dụng tự kiểm tra và chặn ghi nếu còn dưới 2 GiB."
        except OSError:
            storage_text = "Chưa đọc được dung lượng thư mục log; kiểm tra ổ đĩa trước khi ghi bag."
        self.storage_label = QLabel(storage_text)
        self.storage_label.setWordWrap(True)
        self.storage_label.setStyleSheet("color:#8a3b12")
        preflight_layout.addWidget(self.storage_label)

        self.instructions = QTextEdit()
        self.instructions.setReadOnly(True)
        self.instructions.setMinimumHeight(210)
        self.guided_action_label = QLabel()
        self.guided_action_label.setWordWrap(True)
        self.guided_action_label.setStyleSheet(
            "background:#eaf3ff;color:#173b63;border:1px solid #9bbce0;"
            "border-radius:6px;padding:10px;font-size:14px;font-weight:bold"
        )
        self.countdown_label = QLabel()
        self.countdown_label.setWordWrap(True)
        self.countdown_label.setStyleSheet(
            "background:#fff4d6;color:#6b4300;border:1px solid #e5bf65;"
            "border-radius:6px;padding:8px;font-size:14px;font-weight:bold"
        )
        self.metrics_label = QLabel()
        self.metrics_label.setWordWrap(True)
        self.ready_label = QLabel()
        self.ready_label.setWordWrap(True)
        self.ready_label.setStyleSheet("font-weight:bold;color:#8a3b12")

        form = QFormLayout()
        self.session_form = form
        self.fixed_setup_label = QLabel(
            f"Thiết lập tự ghi: {LAB_SETUP['environment_id']} · {LAB_SETUP['robot_instance_id']} · "
            f"{LAB_SETUP['floor_type']} · tải thêm 0 kg"
        )
        self.fixed_setup_label.setWordWrap(True)
        self.fixed_setup_label.setStyleSheet("color:#245b35;font-weight:bold")
        form.addRow("Môi trường/MiR:", self.fixed_setup_label)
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

        self.reference_box = QGroupBox("Tham chiếu độc lập — chỉ dùng cho C/D")
        reference_layout = QGridLayout(self.reference_box)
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
        self.point_box = QGroupBox("D tĩnh — ghi một điểm trong ma trận 36 điểm")
        point_layout = QFormLayout(self.point_box)
        point_layout.addRow("Chỉ số khoảng cách (1–4):", self.point_distance_index)
        point_layout.addRow("Lần đặt độc lập (1–3):", self.point_placement_index)
        point_layout.addRow("Pitch (dương = chĩa xuống):", self.point_pitch)
        point_layout.addRow("Chiều cao camera:", self.point_height)
        point_layout.addRow("Offset tới mép trước L:", self.point_offset)
        point_layout.addRow("Gap ngoài g_ref (m):", self.point_g_ref)
        point_layout.addRow("Pixel x / y:", self._pixel_pair_widget())
        point_layout.addRow("Ghi chú:", self.point_note)
        point_layout.addRow(self.point_button)
        self.point_help = QLabel(
            "Placement 1–2 tự vào tập calibration; placement 3 được giữ riêng làm held-out test. "
            "Không dùng giá trị danh định 1,80 m/0,89 m thay số đo: nhập chiều cao tâm quang học "
            "và offset tới datum mép trước MiR thực tế trước khi lập phiên. "
            "Trong lượt D tĩnh, bấm vào điểm đánh dấu trên ảnh camera để tự điền pixel x/y "
            "theo ảnh gốc; sau đó nhập g_ref từ phép đo ngoài. Sau lượt đo, script đọc frame "
            "tương ứng trong bag để deproject y/z. Không dùng D435 làm chuẩn của chính nó."
        )
        self.point_help.setWordWrap(True)
        point_layout.addRow(self.point_help)

        guide_box = QGroupBox("Hướng dẫn thao tác và dữ liệu cần ghi")
        guide_layout = QVBoxLayout(guide_box)
        guide_layout.addWidget(self.instructions)
        guide_layout.addWidget(self.guided_action_label)
        guide_layout.addWidget(self.countdown_label)
        guide_layout.addWidget(self.metrics_label)
        guide_layout.addWidget(self.ready_label)

        self.session_box = QGroupBox("Ghi một lượt / đánh dấu thời điểm")
        session_layout = QVBoxLayout(self.session_box)
        session_layout.addLayout(form)
        session_layout.addLayout(run_buttons)
        session_layout.addLayout(event_layout)
        session_layout.addWidget(self.status_label)
        session_layout.addWidget(self.elapsed_label)
        session_layout.addWidget(self.run_dir_label)
        session_layout.addWidget(self.operator_state_label)
        session_layout.addWidget(self.controller_state_label)
        session_layout.addWidget(self.progress_label)

        self.schedule_campaign_combo = QComboBox()
        for campaign_id, title in CAMPAIGN_DESCRIPTIONS.items():
            self.schedule_campaign_combo.addItem(title, campaign_id)
        for campaign_id, reason in BLOCKED_CAMPAIGNS.items():
            self.schedule_campaign_combo.addItem(
                f"{campaign_id} — CHƯA SẴN SÀNG", campaign_id
            )
        self.schedule_distances_edit = QLineEdit()
        self.schedule_distances_edit.setText("1.4, 1.8, 2.2, 2.6")
        self.schedule_distances_edit.setPlaceholderText("4 khoảng cách m, ví dụ: 0.8, 1.2, 1.6, 2.0")
        self.schedule_pitches_edit = QLineEdit()
        self.schedule_pitches_edit.setText("25, 30, 35")
        self.schedule_pitches_edit.setPlaceholderText("3 góc độ, ví dụ: 20, 25, 30")
        self.schedule_speeds_edit = QLineEdit()
        self.schedule_speeds_edit.setText("0.05, 0.10")
        self.schedule_speeds_edit.setReadOnly(True)
        self.schedule_payloads_edit = QLineEdit()
        self.schedule_payloads_edit.setText("0")
        self.schedule_payloads_edit.setReadOnly(True)
        for edit in (
            self.schedule_distances_edit, self.schedule_pitches_edit,
            self.schedule_speeds_edit, self.schedule_payloads_edit,
        ):
            edit.textChanged.connect(self._refresh)
        self.schedule_create_button = QPushButton("Lập phiên theo kế hoạch")
        self.schedule_create_button.clicked.connect(self._create_research_session)
        self.schedule_pause_button = QPushButton("Tạm dừng phiên")
        self.schedule_pause_button.clicked.connect(self._toggle_research_session_pause)
        self.schedule_retry_button = QPushButton("Thử lại lượt thiếu")
        self.schedule_retry_button.clicked.connect(self._retry_scheduled_trial)
        self.schedule_skip_button = QPushButton("Bỏ qua lượt có lý do")
        self.schedule_skip_button.clicked.connect(self._skip_scheduled_trial)
        self.schedule_cancel_button = QPushButton("Kết thúc phiên")
        self.schedule_cancel_button.clicked.connect(self._cancel_research_session)
        self.schedule_campaign_combo.currentIndexChanged.connect(self._refresh)
        self.schedule_status_label = QLabel("Chưa lập phiên tự động.")
        self.schedule_status_label.setWordWrap(True)
        self.schedule_trial_label = QLabel("Các lượt hợp lệ sẽ tự chuyển tiếp sau khi log qua kiểm tra.")
        self.schedule_trial_label.setWordWrap(True)
        schedule_form = QFormLayout()
        self.schedule_form = schedule_form
        schedule_form.addRow("Ma trận thu:", self.schedule_campaign_combo)
        schedule_form.addRow("Khoảng cách D tĩnh (m):", self.schedule_distances_edit)
        schedule_form.addRow("Pitch D tĩnh (độ):", self.schedule_pitches_edit)
        schedule_form.addRow("Giới hạn tốc độ D phanh (m/s):", self.schedule_speeds_edit)
        schedule_form.addRow("Tải thêm (cố định):", self.schedule_payloads_edit)
        schedule_controls = QHBoxLayout()
        for button in (
            self.schedule_create_button, self.schedule_pause_button,
            self.schedule_retry_button, self.schedule_skip_button,
            self.schedule_cancel_button,
        ):
            schedule_controls.addWidget(button)
        self.schedule_box = QGroupBox("Ma trận thực nghiệm — tự chuyển lượt và hướng dẫn bước kế tiếp")
        schedule_layout = QVBoxLayout(self.schedule_box)
        schedule_layout.addLayout(schedule_form)
        schedule_layout.addWidget(QLabel(
            "Sau khi lập ma trận, giao diện tự chuyển sang lượt kế tiếp khi log lượt hiện tại đạt. "
            "Mỗi lượt vẫn chờ người vận hành thực hiện bước được hướng dẫn; robot chỉ chạy khi quy trình của lượt cho phép. "
            "A0, C và so sánh B R0/R1/R2 vẫn khóa tới khi đủ thuật toán theo kế hoạch."
        ))
        schedule_layout.addLayout(schedule_controls)
        schedule_layout.addWidget(self.schedule_status_label)
        schedule_layout.addWidget(self.schedule_trial_label)

        root = QVBoxLayout(self)
        root.addWidget(self.mode_label)
        root.addWidget(guide_box)
        root.addWidget(self.schedule_box)
        root.addWidget(self.preflight_box)
        root.addWidget(self.session_box)
        root.addWidget(self.reference_box)
        root.addWidget(self.point_box)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._update_elapsed)
        self._load_resumable_research_session()
        self._refresh()
        self._handoff_to_g2_if_gates_passed()
        self.motion_inhibit_requested.emit(True)

    def _session_root(self):
        return Path(os.environ.get("EXPERIMENT_LOG_ROOT", "/app/experiments/logs")) / "four_studies" / "_sessions"

    def _load_resumable_research_session(self):
        root = self._session_root()
        if not root.is_dir():
            return
        candidates = []
        for path in root.glob("*.json"):
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                continue
            if data.get("state") in {"active", "paused"}:
                candidates.append((float(data.get("updated_at_unix", 0)), path))
        if not candidates:
            return
        _, path = max(candidates)
        try:
            session = ResearchSession.load(path)
        except (OSError, ScheduleError, json.JSONDecodeError) as exc:
            self.schedule_status_label.setText(f"Không khôi phục được phiên cũ: {exc}")
            return
        if session.data.get("software_snapshot") != self._software_snapshot:
            self.schedule_status_label.setText(
                f"Có phiên chưa hoàn tất {session.data.get('session_id', '')}, nhưng mã/model đã thay đổi. "
                "Phiên cũ được giữ nguyên; cần tạo phiên mới sau khi chạy lại G0/G1."
            )
            return
        self.research_session = session
        self._schedule_pause_state = session.data.get("state") == "paused"
        self._prepare_next_schedule_task()

    @staticmethod
    def _set_combo_data(combo, value):
        index = combo.findData(value)
        if index >= 0:
            combo.blockSignals(True)
            combo.setCurrentIndex(index)
            combo.blockSignals(False)

    def _campaign_settings(self, campaign):
        if campaign == "D_STATIC":
            return {
                "distances_m": parse_csv_numbers(
                    self.schedule_distances_edit.text(), 4, "Khoảng cách D tĩnh", 0.2, 8.0
                ),
                "pitches_deg": parse_csv_numbers(
                    self.schedule_pitches_edit.text(), 3, "Pitch D tĩnh", -45.0, 45.0
                ),
                "camera_height_m": self.point_height.value(),
                "front_offset_m": self.point_offset.value(),
                "robot_firmware": self.robot_firmware_edit.text().strip(),
                "payload_kg": self.payload_edit.text().strip(),
                "payload_position": self.payload_position_edit.text().strip(),
                "environment_id": LAB_SETUP["environment_id"],
                "robot_instance_id": LAB_SETUP["robot_instance_id"],
            }
        if campaign == "D_BRAKE":
            return {
                "speed_caps_mps": parse_csv_numbers(
                    self.schedule_speeds_edit.text(), 2, "Giới hạn tốc độ D phanh", 0.04, 0.35
                ),
                "payloads_kg": parse_csv_numbers(
                    self.schedule_payloads_edit.text(), 1, "Tải thêm D phanh", 0.0, 0.0
                ),
                "floor_type": self.floor_edit.text().strip(),
                "robot_firmware": self.robot_firmware_edit.text().strip(),
                "payload_kg": LAB_SETUP["payload_kg"],
                "payload_position": self.payload_position_edit.text().strip(),
                "environment_id": LAB_SETUP["environment_id"],
                "robot_instance_id": LAB_SETUP["robot_instance_id"],
            }
        return {
            "robot_firmware": self.robot_firmware_edit.text().strip(),
            "payload_kg": self.payload_edit.text().strip(),
            "payload_position": self.payload_position_edit.text().strip(),
            "floor_type": self.floor_edit.text().strip(),
            "environment_id": LAB_SETUP["environment_id"],
            "robot_instance_id": LAB_SETUP["robot_instance_id"],
        }

    def _create_research_session(self):
        campaign = self.schedule_campaign_combo.currentData()
        if campaign in BLOCKED_CAMPAIGNS:
            QMessageBox.information(self, "Chưa sẵn sàng", BLOCKED_CAMPAIGNS[campaign])
            return
        if self.research_session and self.research_session.data.get("state") in {"active", "paused"}:
            QMessageBox.warning(self, "Phiên đang tồn tại", "Hoàn tất hoặc kết thúc phiên hiện tại trước khi lập phiên mới.")
            return
        if not self.operator_edit.text().strip():
            self.operator_edit.setText(LAB_SETUP["operator_id"])
        if not self.robot_firmware_edit.text().strip() or not self.payload_position_edit.text().strip():
            self.robot_firmware_edit.setText(LAB_SETUP["robot_firmware"])
            self.payload_position_edit.setText(LAB_SETUP["payload_position"])
        if not self._software_snapshot.get("source_snapshot_complete") or not self._software_snapshot.get("yolo_weights_sha256"):
            QMessageBox.warning(self, "Thiếu snapshot", "Chưa tạo đủ checksum code/model; không lập phiên đo.")
            return
        if not all(item.isChecked() for item in self.preflight_checks):
            QMessageBox.warning(self, "Đang kiểm tra G0/G1", "Hoàn tất G0 và giải phóng đủ dung lượng; checklist sẽ tự cập nhật.")
            return
        if not (self._has_verified_phase_run("preflight") and self._has_verified_phase_run("g1")):
            QMessageBox.warning(self, "Thiếu G0/G1", "Cần log G0 và G1 đạt cổng kiểm tra, cùng phiên bản code/model, trước khi lập lịch pilot.")
            return
        if os.environ.get("EXPERIMENT_RECORD_RGBD", "0").strip().lower() not in {"1", "true", "yes", "on"}:
            QMessageBox.warning(self, "Chưa bật RGB-D", "Bật EXPERIMENT_RECORD_RGBD=1 trước khi mở ứng dụng để mỗi lượt có bag riêng.")
            return
        if campaign == "B_R0":
            if self.control_mode != "live":
                QMessageBox.warning(self, "Sai chế độ", "Pilot B R0 cần phiên robot live; ứng dụng hiện không ở chế độ live.")
                return
            if not (self.safety_check.isChecked() and self.consent_check.isChecked() and self.reference_check.isChecked()):
                QMessageBox.warning(self, "Thiếu điều kiện B", "Xác nhận an toàn, đồng thuận hình ảnh và video tham chiếu ngoài trước khi lập lịch B.")
                return
            if not self.participant_edit.text().strip():
                QMessageBox.warning(self, "Thiếu mã người tham gia", "Nhập mã ẩn danh cho owner trước khi lập lịch B.")
                return
        if campaign == "D_BRAKE":
            if self.control_mode != "live" or not self.safety_check.isChecked() or not self.reference_check.isChecked():
                QMessageBox.warning(self, "Thiếu điều kiện D phanh", "D phanh cần chế độ live, xác nhận an toàn và video ngoài đồng bộ.")
                return
        if campaign == "D_STATIC" and not self.reference_check.isChecked():
            QMessageBox.warning(self, "Thiếu nguồn tham chiếu", "D tĩnh cần xác nhận đã chuẩn bị phép đo ngoài độc lập và datum.")
            return
        try:
            settings = self._campaign_settings(campaign)
            if campaign == "D_STATIC" and (
                self.point_height.value() <= 0 or self.point_offset.value() <= 0
            ):
                raise ScheduleError(
                    "Nhập chiều cao tâm camera và offset tới datum mép trước MiR đã đo thực tế; "
                    "không để nguyên giá trị danh định."
                )
            if campaign == "B_R0":
                settings["participant_code"] = self.participant_edit.text().strip()
                settings["payload_kg"] = self.payload_edit.text().strip()
            self.research_session = ResearchSession.create(
                self._session_root(), campaign, settings, self._software_snapshot,
                self.operator_edit.text().strip(),
            )
        except (ScheduleError, OSError) as exc:
            QMessageBox.warning(self, "Không lập được phiên", str(exc))
            return
        self._schedule_pause_state = False
        self._loaded_schedule_task_id = ""
        self._prepare_next_schedule_task()

    def _ensure_auto_d_static_session(self):
        """Create the first post-G1 matrix and wait for the first stable range."""
        if self.run_active or self._auto_start_queued or not self._g1_gate_complete:
            return
        if self.phase_combo.currentData() != "pilot" or self.study_combo.currentData() != "D":
            return
        if self.schedule_campaign_combo.currentData() != "D_STATIC":
            return
        if self.control_mode != "live":
            self.schedule_trial_label.setText(
                "G1 đạt, nhưng D tĩnh cần camera LIVE. Mở ứng dụng ở chế độ LIVE để tự bắt đầu."
            )
            return
        session = self.research_session
        if session and session.data.get("state") in {"active", "paused"}:
            was_guided = self._auto_guided_workflow
            self._auto_sensor_only = (
                session.data.get("campaign") == "D_STATIC"
                and session.data.get("settings", {}).get("distance_capture_mode")
                == "sensor_bin_only_no_ground_truth"
            )
            self._auto_guided_workflow = self._auto_sensor_only
            task = session.current_task()
            if task and task.get("task_id") != self._loaded_schedule_task_id:
                self._prepare_next_schedule_task()
            elif self._auto_guided_workflow and not was_guided:
                self._refresh()
            return
        if session and session.data.get("state") == "completed":
            return
        if not (self._has_verified_phase_run("preflight") and self._has_verified_phase_run("g1")):
            return
        if not self._software_snapshot.get("source_snapshot_complete") or not self._software_snapshot.get("yolo_weights_sha256"):
            self.schedule_trial_label.setText("Đang chờ checksum code/model đầy đủ; chưa mở phiên đo.")
            return
        if os.environ.get("EXPERIMENT_RECORD_RGBD", "0").strip().lower() not in {"1", "true", "yes", "on"}:
            self.schedule_trial_label.setText("RGB-D chưa bật; không tự mở phiên vì mỗi lượt cần bag riêng.")
            return
        try:
            camera_height = float(os.environ.get("CAMERA_HEIGHT_M", "1.80"))
            front_offset = float(os.environ.get("ROBOT_LENGTH_M", "0.89"))
            if camera_height <= 0 or front_offset <= 0:
                raise ValueError("camera geometry is not positive")
            self.point_height.setValue(camera_height)
            self.point_offset.setValue(front_offset)
            settings = self._campaign_settings("D_STATIC")
            settings.update({
                "distance_capture_mode": "sensor_bin_only_no_ground_truth",
                "geometry_values_source": "configured_nominal_camera_height_and_robot_length",
                "independent_reference_available": False,
                "sensor_stability_frames": 10,
                "sensor_bin_tolerance_m": 0.10,
            })
            self.research_session = ResearchSession.create(
                self._session_root(), "D_STATIC", settings,
                self._software_snapshot, self.operator_edit.text().strip() or LAB_SETUP["operator_id"],
            )
        except (ScheduleError, OSError, TypeError, ValueError) as exc:
            self.schedule_trial_label.setText(f"Chưa thể tự lập ma trận D tĩnh: {exc}")
            return
        self._auto_sensor_only = True
        self._auto_guided_workflow = True
        self._schedule_pause_state = False
        self._loaded_schedule_task_id = ""
        self._set_combo_data(self.schedule_campaign_combo, "D_STATIC")
        self._prepare_next_schedule_task()
        self.schedule_trial_label.setText(
            "Đã tự lập ma trận D tĩnh. Đang chờ bạn đứng đúng khoảng cách được hướng dẫn; "
            "đủ 10 frame ổn định thì lượt và rosbag tự bắt đầu."
        )

    def on_owner_registered(self):
        """Start the next eligible post-G1 campaign as soon as face registration finishes."""
        self._g0_owner_registered = True
        self._refresh()

        # _refresh() transfers a verified G1 run into G2. Do not make the
        # operator gesture a second time merely to wake the automatic campaign.
        if (
            not self.run_active
            and self.phase_combo.currentData() == "pilot"
            and self.study_combo.currentData() == "D"
            and self._g1_gate_complete
        ):
            campaign = self.schedule_campaign_combo.currentData()
            if campaign == "D_BRAKE":
                self._ensure_auto_d_brake_session()
            else:
                self._ensure_auto_d_static_session()

        session = self.research_session
        if not session or session.data.get("state") not in {"active", "paused"}:
            if not self._g1_gate_complete:
                self.schedule_trial_label.setText(
                    "Khuôn mặt đã đăng ký. Đang chờ ứng dụng xác minh tự động G0/G1 để mở ma trận kế tiếp; "
                    "không cần bấm nút bắt đầu."
                )
            elif os.environ.get("EXPERIMENT_RECORD_RGBD", "0").strip().lower() not in {"1", "true", "yes", "on"}:
                self.schedule_trial_label.setText(
                    "G0/G1 đã đạt nhưng ghi RGB-D chưa bật. Cần khởi chạy lại với EXPERIMENT_RECORD_RGBD=1; "
                    "phiên chưa bắt đầu và robot vẫn bị khóa."
                )
        self._refresh_schedule_controls()

    def _ensure_auto_d_brake_session(self):
        """Create the odometry-only D brake pilot after D static is complete."""
        if (
            self.run_active or self._auto_start_queued or not self._auto_guided_workflow
            or not self._g1_gate_complete or self.control_mode != "live"
            or self.schedule_campaign_combo.currentData() != "D_BRAKE"
        ):
            return
        session = self.research_session
        if session and session.data.get("state") in {"active", "paused"}:
            was_guided = self._auto_guided_workflow
            self._auto_brake_only = (
                session.data.get("campaign") == "D_BRAKE"
                and session.data.get("settings", {}).get("distance_capture_mode")
                == "odom_only_no_external_video"
            )
            self._auto_guided_workflow = self._auto_brake_only
            task = session.current_task()
            if task and task.get("task_id") != self._loaded_schedule_task_id:
                self._prepare_next_schedule_task()
            elif self._auto_guided_workflow and not was_guided:
                self._refresh()
            return
        if session:
            if session.data.get("state") != "completed":
                return
            if session.data.get("campaign") != "D_STATIC":
                return
        elif not self._auto_guided_workflow:
            return
        if not (self._has_verified_phase_run("preflight") and self._has_verified_phase_run("g1")):
            return
        if os.environ.get("EXPERIMENT_RECORD_RGBD", "0").strip().lower() not in {"1", "true", "yes", "on"}:
            self.schedule_trial_label.setText("RGB-D chưa bật; D phanh chưa thể tự mở lượt.")
            return
        try:
            self.floor_edit.setText(self.floor_edit.text().strip() or LAB_SETUP["floor_type"])
            self.robot_firmware_edit.setText(
                self.robot_firmware_edit.text().strip() or LAB_SETUP["robot_firmware"]
            )
            self.payload_position_edit.setText(LAB_SETUP["payload_position"])
            settings = self._campaign_settings("D_BRAKE")
            settings.update({
                "distance_capture_mode": "odom_only_no_external_video",
                "independent_reference_available": False,
                "automatic_motion_start": True,
                "automatic_stop_after_moving_s": 4.0,
                "start_distance_m": 2.20,
                "start_distance_stability_frames": 10,
            })
            self.research_session = ResearchSession.create(
                self._session_root(), "D_BRAKE", settings,
                self._software_snapshot, self.operator_edit.text().strip() or LAB_SETUP["operator_id"],
            )
        except (ScheduleError, OSError, TypeError, ValueError) as exc:
            self.schedule_trial_label.setText(f"Chưa thể tự lập ma trận D phanh: {exc}")
            return
        self._auto_sensor_only = False
        self._auto_brake_only = True
        self._schedule_pause_state = False
        self._loaded_schedule_task_id = ""
        self._prepare_next_schedule_task()
        self.schedule_trial_label.setText(
            "Đã hoàn tất D tĩnh; tự chuyển sang D phanh. Đứng cách camera 2,20 m ổn định 10 frame để tự bắt đầu. "
            "MiR sẽ bám ở tốc độ giới hạn của lượt và tự dừng sau 4 giây chuyển động; giơ 3 ngón hoặc nhấn Tạm dừng đo để dừng."
        )

    def _expected_auto_distance(self):
        session = self.research_session
        task = session.current_task() if session else None
        if not task or session.data.get("campaign") != "D_STATIC":
            return None
        cursor = int(task.get("point_cursor", 0))
        order = task.get("point_order", [])
        if cursor >= len(order):
            return None
        distance_index = int(order[cursor])
        planned = float(task["planned_distances_m"][str(distance_index)])
        return distance_index, planned, cursor

    def _auto_start_scheduled_run(self):
        self._auto_start_queued = False
        if (
            not (self._auto_sensor_only or self._auto_brake_only)
            or self.run_active or not self.research_session
            or self.research_session.data.get("state") != "active"
        ):
            return
        task = self.research_session.current_task()
        if not task or task.get("status") != "pending":
            return
        try:
            self._refresh()
            if not self.start_button.isEnabled():
                self.schedule_trial_label.setText(
                    "Đang chờ điều kiện thu hợp lệ. Xem mục trạng thái; robot vẫn bị khóa trong D tĩnh."
                )
                return
            self._start_run()
        except Exception as exc:
            traceback.print_exc()
            self.motion_inhibit_requested.emit(True)
            self.status_label.setText(
                f"Lỗi khi tự mở lượt đo: {type(exc).__name__}: {exc}. Robot đã bị khóa."
            )
            self.schedule_trial_label.setText(
                "Lượt chưa bắt đầu; dữ liệu chưa bị ghi đè. Phiên được giữ lại để xử lý sau khi sửa lỗi."
            )
            if self.run_active:
                QTimer.singleShot(0, self._stop_run)

    def _observe_auto_brake_start(self, target_selected, distance_m):
        if not self._auto_brake_only or not self.research_session:
            return
        if (
            self.run_active
            or self.research_session.data.get("state") != "active"
            or self.research_session.data.get("campaign") != "D_BRAKE"
        ):
            self._auto_distance_stable_frames = 0
            return
        task = self.research_session.current_task()
        if not task or task.get("status") != "pending":
            self._auto_distance_stable_frames = 0
            return
        start_distance = float(
            self.research_session.data.get("settings", {}).get("start_distance_m", 2.20)
        )
        stable_required = int(
            self.research_session.data.get("settings", {}).get("start_distance_stability_frames", 10)
        )
        try:
            observed = float(distance_m)
            in_gate = (
                target_selected and math.isfinite(observed)
                and abs(observed - start_distance) <= 0.05
            )
        except (TypeError, ValueError):
            in_gate = False
        self._auto_distance_stable_frames = self._auto_distance_stable_frames + 1 if in_gate else 0
        self.schedule_trial_label.setText(
            f"D PHANH — block {task.get('block_id', '?')}/3, tốc độ giới hạn {float(task.get('speed_cap_mps', 0.0)):.2f} m/s, "
            "không tải bổ sung. Sau khi lượt tự mở, đi thẳng ra xa; MiR tự bám và tự dừng sau 4 giây chuyển động.\n"
            f"Đứng cách camera {start_distance:.2f} ± 0.05 m: ổn định "
            f"{self._auto_distance_stable_frames}/{stable_required} frame thì tự mở lượt."
        )
        if self._auto_distance_stable_frames >= stable_required and not self._auto_start_queued:
            self._auto_distance_stable_frames = 0
            self._auto_start_queued = True
            QTimer.singleShot(0, self._auto_start_scheduled_run)

    def _observe_auto_distance(self, target_selected, distance_m):
        if not self._auto_sensor_only or not self.research_session:
            self._auto_distance_stable_frames = 0
            return
        if self.research_session.data.get("state") != "active":
            self._auto_distance_stable_frames = 0
            return
        expected = self._expected_auto_distance()
        if expected is None:
            self._auto_distance_stable_frames = 0
            return
        distance_index, planned_distance, cursor = expected
        tolerance = float(
            self.research_session.data.get("settings", {}).get("sensor_bin_tolerance_m", 0.10)
        )
        stable_required = int(
            self.research_session.data.get("settings", {}).get("sensor_stability_frames", 10)
        )
        try:
            observed = float(distance_m)
            in_band = target_selected and math.isfinite(observed) and abs(observed - planned_distance) <= tolerance
        except (TypeError, ValueError):
            observed = math.nan
            in_band = False
        self._auto_distance_stable_frames = self._auto_distance_stable_frames + 1 if in_band else 0
        if not self.run_active:
            task = self.current_schedule_trial or {}
            setup_instruction = (
                f"Ma trận D tĩnh — pitch {float(task.get('pitch_deg', 30.0)):g}°; "
                f"lần đặt camera {int(task.get('placement_index', 1))}/3. "
                "Ứng dụng không có cảm biến xác nhận góc gá; đặt camera theo mốc đang hướng dẫn."
            )
            self.schedule_trial_label.setText(
                f"{setup_instruction}\n"
                f"BƯỚC {cursor + 1}/4: đứng ở khoảng cách camera hiển thị {planned_distance:.2f} ± {tolerance:.2f} m. "
                f"Ổn định {self._auto_distance_stable_frames}/{stable_required} frame; đủ là tự ghi lượt và rosbag."
            )
            if self._auto_distance_stable_frames >= stable_required and not self._auto_start_queued:
                self._auto_distance_stable_frames = 0
                self._auto_start_queued = True
                QTimer.singleShot(0, self._auto_start_scheduled_run)
            return
        if self._auto_distance_stable_frames < stable_required:
            return
        task = self.current_schedule_trial
        session = self.research_session
        if not task or not session or session.data.get("campaign") != "D_STATIC":
            self._auto_distance_stable_frames = 0
            return
        info = dict(self.current_task or self._collect_info())
        info.update({
            "auto_event": True,
            "event_capture_source": "filtered_camera_distance_stability",
            "distance_index": distance_index,
            "distance_bin_center_m": planned_distance,
            "camera_distance_estimate_m": observed,
            "distance_bin_tolerance_m": tolerance,
            "stable_frames": stable_required,
            "placement_index": task.get("placement_index", ""),
            "scheduled_pitch_deg": task.get("pitch_deg", ""),
            "pose_readback_available": False,
            "reference_mode": "sensor_only_no_ground_truth",
        })
        self.event_requested.emit("distance_band_capture", info)
        session.update_point_cursor(task["task_id"], cursor + 1)
        self.current_schedule_trial = session.current_task()
        self._auto_distance_stable_frames = 0
        self._update_scheduled_point_prompt()
        if cursor + 1 >= int(task.get("required_measurements", 4)):
            self._auto_stop_waiting_for_rest = False
            self._research_stop_event_seen = True
            QTimer.singleShot(0, self._stop_run)

    def _prepare_next_schedule_task(self):
        session = self.research_session
        if not session:
            self._refresh_schedule_controls()
            return
        task = session.current_task()
        if task is None:
            if session.finish_if_done():
                finished_campaign = session.data.get("campaign", "")
                next_campaign = {
                    "D_STATIC": "D_BRAKE",
                    "D_BRAKE": "B_R0",
                }.get(finished_campaign, "A_A0")
                self._set_combo_data(self.schedule_campaign_combo, next_campaign)
                self.current_schedule_trial = None
                self.schedule_trial_label.setText(
                    f"Đã hoàn tất ma trận {finished_campaign}. "
                    "Giao diện đã chọn ma trận kế tiếp; xem hướng dẫn bên dưới rồi lập phiên khi sẵn sàng."
                )
            else:
                self.current_schedule_trial = None
                counts = session.summary()
                blocked = [f"{key}: {value}" for key, value in counts.items() if value]
                self.schedule_trial_label.setText(
                    "Phiên đang chờ xử lý lượt chưa đạt/gián đoạn: " + ", ".join(blocked)
                    + ". Hãy thử lại hoặc bỏ qua có lý do."
                )
            self._refresh_schedule_controls()
            return
        self.current_schedule_trial = task
        task_id = task["task_id"]
        if task_id != self._loaded_schedule_task_id:
            self._loaded_schedule_task_id = task_id
            self._set_combo_data(self.study_combo, task["study_id"])
            self._set_combo_data(self.phase_combo, task["phase"])
            self._refresh()
            self._set_combo_data(self.profile_combo, task["profile_id"])
            self._set_combo_data(self.condition_combo, task["condition_id"])
            self.block_spin.setValue(int(task.get("block_id", 1)))
            self.repeat_spin.setValue(int(task.get("repeat_id", 1)))
            self.operator_edit.setText(session.data.get("operator_id", ""))
            self.robot_firmware_edit.setText(
                session.data.get("settings", {}).get("robot_firmware", "unknown")
            )
            self.payload_position_edit.setText(
                session.data.get("settings", {}).get("payload_position", "không tải bổ sung")
            )
            self.payload_edit.setText(str(session.data.get("settings", {}).get("payload_kg", "0")))
            if session.data["campaign"] == "B_R0":
                self.participant_edit.setText(session.data.get("settings", {}).get("participant_code", ""))
            self.notes_edit.setText("")
            campaign = session.data["campaign"]
            if campaign == "D_BRAKE":
                self.speed_target_edit.setText(f"{float(task['speed_target_mps']):.4f}")
                self.payload_edit.setText(f"{float(task['payload_kg']):.3f}")
                self.floor_edit.setText(str(task["floor_type"]))
                self.battery_edit.setText(LAB_SETUP["battery_soc_pct"])
                self.payload_position_edit.setText(LAB_SETUP["payload_position"])
            elif campaign == "D_STATIC":
                self.point_placement_index.setValue(int(task["placement_index"]))
                self.point_pitch.setValue(float(task["pitch_deg"]))
                self.point_height.setValue(float(session.data["settings"].get("camera_height_m", 0.0)))
                self.point_offset.setValue(float(session.data["settings"].get("front_offset_m", 0.0)))
                self.point_note.setText(
                    f"session={session.data['session_id']}; placement={task['placement_index']}; "
                    f"pitch_index={task['pitch_index']}"
                )
            self._refresh()
        self._update_scheduled_point_prompt()
        self._refresh_schedule_controls()

    def _update_scheduled_point_prompt(self):
        session = self.research_session
        task = self.current_schedule_trial
        if not session or not task:
            return
        campaign = session.data["campaign"]
        counts = session.summary()
        total = len(session.tasks)
        done = counts.get("completed", 0) + counts.get("skipped", 0) + counts.get("retried", 0)
        prefix = f"Phiên {session.data['session_id']} — lượt {task['sequence_index']}/{total} — {task['task_id']} ({task['status']}).\n"
        if campaign == "D_STATIC":
            cursor = int(task.get("point_cursor", 0))
            order = task["point_order"]
            if cursor < len(order):
                distance_index = int(order[cursor])
                planned = float(task["planned_distances_m"][str(distance_index)])
                self.point_distance_index.setValue(distance_index)
                self.point_g_ref.setValue(0.0)
                self._geometry_pixel_selected = False
                if self._auto_sensor_only:
                    self.schedule_trial_label.setText(
                        prefix + f"Thiết lập theo lịch: pitch {float(task['pitch_deg']):g}°; lần đặt {int(task['placement_index'])}/3. "
                        "Ứng dụng không đọc lại góc gá; đặt camera theo hướng dẫn trước khi đứng vào mốc khoảng cách.\n\n"
                        f"BƯỚC {cursor + 1}/4 — Đứng sao cho số khoảng cách camera hiển thị gần {planned:.2f} m "
                        "và giữ yên. Khi khoảng cách nằm trong ±0,10 m đủ 10 frame liên tiếp, ứng dụng tự bắt đầu/ghi điểm. "
                        "Không cần bấm nút hay nhập g_ref. Đây là độ ổn định của số đo camera, không phải phép đo độ chính xác. "
                        f"Đã hoàn tất {done} lượt trong phiên."
                    )
                else:
                    self.schedule_trial_label.setText(
                        prefix + f"{task['instructions']}\n\nPunto {cursor + 1}/4: khoảng cách danh định {planned:.3f} m. "
                        "Đo g_ref thực tế bằng dụng cụ ngoài; chọn pixel mục tiêu trên preview; nhập g_ref và độ bất định rồi ghi điểm. "
                        f"Đã hoàn tất {done} lượt trong phiên."
                    )
            else:
                self.schedule_trial_label.setText(
                    prefix + "Đã ghi đủ 4 điểm trong lượt này. Kết thúc lượt để kiểm tra dữ liệu và chuyển sang placement/pitch tiếp theo."
                )
        else:
            self.schedule_trial_label.setText(
                prefix + task.get("instructions", "") + f"\n\nĐã hoàn tất {done} lượt trong phiên."
            )

    def _toggle_research_session_pause(self):
        if not self.research_session:
            return
        if self.research_session.data.get("state") == "paused":
            task = self.research_session.current_task()
            if task and task.get("status") in {"incomplete", "interrupted"}:
                self.research_session.retry(task["task_id"])
            self.research_session.resume()
            self._schedule_pause_state = False
            self._loaded_schedule_task_id = ""
            self._prepare_next_schedule_task()
        elif self.run_active:
            self._auto_pause_after_run = True
            self._auto_distance_stable_frames = 0
            self.status_label.setText("Đang tạm dừng phép đo; lượt dở được lưu riêng, không bị ghi đè.")
            self._stop_run()
        else:
            self.research_session.pause()
            self._schedule_pause_state = True
            self.schedule_trial_label.setText("Đã tạm dừng và lưu tiến độ. Nhấn cùng nút để tiếp tục.")
            self._refresh_schedule_controls()

    def observe_operator_stop_gesture(self):
        """Three-finger stop ends the current capture and pauses the auto schedule."""
        if not self._auto_guided_workflow or not self.research_session:
            return
        if self.run_active:
            if self._auto_brake_only:
                self._queue_research_stop(
                    "DỪNG D phanh bằng cử chỉ 3 ngón",
                    event_source="confirmed_three_finger_gesture",
                )
                return
            info = dict(self.current_task or self._collect_info())
            info.update({"auto_event": True, "event_capture_source": "confirmed_three_finger_gesture"})
            self.event_requested.emit("operator_stop_gesture", info)
            self._auto_pause_after_run = True
            self._auto_distance_stable_frames = 0
            QTimer.singleShot(0, self._stop_run)
        elif self.research_session.data.get("state") == "active":
            self.research_session.pause()
            self._schedule_pause_state = True
            self._auto_distance_stable_frames = 0
            self.schedule_trial_label.setText("Đã dừng bằng cử chỉ 3 ngón; tiến độ được lưu và phiên đã tạm dừng.")
            self._refresh_schedule_controls()

    def _skip_scheduled_trial(self):
        session = self.research_session
        task = session.current_task() if session else None
        if not task or self.run_active:
            return
        reason, accepted = QInputDialog.getText(self, "Bỏ qua lượt", "Lý do bỏ qua (được lưu vào lịch):")
        if not accepted:
            return
        try:
            session.skip(task["task_id"], reason)
        except ScheduleError as exc:
            QMessageBox.warning(self, "Không bỏ qua được", str(exc))
            return
        self._loaded_schedule_task_id = ""
        self._prepare_next_schedule_task()

    def _retry_scheduled_trial(self):
        session = self.research_session
        task = session.current_task() if session else None
        if not task or self.run_active:
            return
        try:
            session.retry(task["task_id"])
        except ScheduleError as exc:
            QMessageBox.warning(self, "Không tạo được lượt thử lại", str(exc))
            return
        self._loaded_schedule_task_id = ""
        self._prepare_next_schedule_task()

    def _cancel_research_session(self):
        if not self.research_session or self.run_active:
            return
        reason, accepted = QInputDialog.getText(
            self, "Kết thúc phiên", "Lý do kết thúc sớm (các lượt còn lại giữ trạng thái chờ):"
        )
        if not accepted:
            return
        self.research_session.cancel(reason)
        self.current_schedule_trial = None
        self.schedule_trial_label.setText("Phiên đã kết thúc; tiến độ và các lượt chưa làm vẫn được lưu trong file lịch.")
        self._refresh_schedule_controls()

    @staticmethod
    def _read_csv_rows(path):
        try:
            with Path(path).open(newline="", encoding="utf-8") as handle:
                return list(csv.DictReader(handle))
        except (OSError, csv.Error):
            return []

    def _validate_scheduled_run(self, task, run_dir):
        run_dir = Path(run_dir)
        issues = []
        required = (
            "run_metadata.json", "manifest.json", "frames.csv", "commands.csv",
            "odometry.csv", "events.csv", "stage_timing.csv", "study_measurements.csv",
        )
        missing = [name for name in required if not (run_dir / name).is_file()]
        if missing:
            issues.append("Thiếu tệp: " + ", ".join(missing))
        try:
            metadata = json.loads((run_dir / "run_metadata.json").read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            return {"passed": False, "issues": issues + [f"Không đọc được metadata: {exc}"]}
        if metadata.get("status") != "scenario_completed":
            issues.append(f"Trạng thái logger là {metadata.get('status', 'không rõ')}.")
        snapshot = metadata.get("software_snapshot", {}) or {}
        if snapshot.get("source_sha256") != self.research_session.data.get("software_snapshot", {}).get("source_sha256"):
            issues.append("Hash source trong lượt không khớp snapshot đã khóa cho phiên.")
        counts = metadata.get("counts", {}) or {}
        for key in ("frames", "commands", "odometry", "stage_timing_rows"):
            if int(counts.get(key, 0) or 0) <= 0:
                issues.append(f"Không có mẫu {key}.")
        if metadata.get("rgbd_capture_required"):
            recording = metadata.get("rgbd_recording", {}) or {}
            bag_path = Path(recording.get("path") or metadata.get("rgbd_session_path") or "")
            if not metadata.get("rgbd_capture_active_at_start") or not bag_path.is_file() or bag_path.stat().st_size <= 0:
                issues.append("Bag RGB-D của lượt bị thiếu hoặc rỗng.")
            if recording.get("reopened_ok") is not True:
                issues.append("Bag RGB-D chưa mở lại/giải mã thành công sau khi đóng.")
        events = self._read_csv_rows(run_dir / "events.csv")
        event_names = [row.get("event", "") for row in events]
        sensor_only = (
            self.research_session.data["campaign"] == "D_STATIC"
            and self.research_session.data.get("settings", {}).get("distance_capture_mode")
            == "sensor_bin_only_no_ground_truth"
        )
        if sensor_only:
            capture_rows = [row for row in events if row.get("event") == "distance_band_capture"]
            expected_indices = [str(value) for value in task.get("point_order", [])]
            capture_indices = []
            for row in capture_rows:
                try:
                    details = json.loads(row.get("data_json") or "{}")
                    capture_indices.append(str(details.get("distance_index", "")))
                    if (
                        details.get("reference_mode") != "sensor_only_no_ground_truth"
                        or int(details.get("stable_frames", 0) or 0) < 10
                    ):
                        issues.append("Mẫu khoảng cách thiếu nhãn sensor-only hoặc 10 frame ổn định.")
                        break
                except (TypeError, ValueError, json.JSONDecodeError):
                    issues.append("Không đọc được chi tiết mẫu khoảng cách tự động.")
                    break
            if len(capture_rows) != int(task.get("required_measurements", 4)):
                issues.append("Thiếu mẫu khoảng cách ổn định tự động; lượt chưa đủ 4 điểm.")
            if sorted(capture_indices) != sorted(expected_indices):
                issues.append("Các khoảng cách được chụp không khớp thứ tự điểm đã lập.")
            if metadata.get("reference_ready"):
                issues.append("Không nhất quán: lượt sensor-only bị đánh dấu có tham chiếu độc lập.")
        if self.research_session.data["campaign"] == "D_STATIC" and not sensor_only:
            measurements = self._read_csv_rows(run_dir / "study_measurements.csv")
            expected_indices = [str(value) for value in task["point_order"]]
            actual_indices = [row.get("distance_index", "") for row in measurements]
            if len(measurements) != int(task["required_measurements"]):
                issues.append(f"Cần đủ 4 điểm hình học; lượt có {len(measurements)}.")
            if sorted(actual_indices) != sorted(expected_indices):
                issues.append("Bốn chỉ số khoảng cách trong CSV chưa khớp ma trận của lượt.")
            for row in measurements:
                if row.get("placement_index") != str(task["placement_index"]):
                    issues.append("Placement trong điểm đo không khớp lượt.")
                    break
                try:
                    if abs(float(row.get("pitch_deg", "nan")) - float(task["pitch_deg"])) > 1e-6:
                        issues.append("Pitch trong điểm đo không khớp lượt.")
                        break
                except (TypeError, ValueError):
                    issues.append("Điểm đo thiếu pitch hợp lệ.")
                    break
                if any(row.get(key, "") == "" for key in (
                    "g_ref_m", "pixel_x", "pixel_y", "camera_height_m", "front_offset_m"
                )):
                    issues.append("Có điểm hình học thiếu g_ref hoặc pixel.")
                    break
                try:
                    if (
                        float(row["g_ref_m"]) <= 0
                        or float(row["camera_height_m"]) <= 0
                        or float(row["front_offset_m"]) <= 0
                    ):
                        issues.append("Điểm hình học có số đo tham chiếu/pose không dương.")
                        break
                    distance_index = str(row.get("distance_index", ""))
                    expected_distance = float(task["planned_distances_m"][distance_index])
                    if abs(float(row.get("planned_distance_m", "nan")) - expected_distance) > 1e-6:
                        issues.append("Khoảng cách danh định của điểm không khớp ma trận phiên.")
                        break
                except (KeyError, TypeError, ValueError):
                    issues.append("Điểm đo thiếu khoảng cách danh định hợp lệ.")
                    break
        elif self.research_session.data["campaign"] == "D_BRAKE":
            odom_only = (
                self.research_session.data.get("settings", {}).get("distance_capture_mode")
                == "odom_only_no_external_video"
            )
            if metadata.get("control_mode") != "live" or not metadata.get("safety_checked"):
                issues.append("Lượt phanh không được ghi ở chế độ live hoặc thiếu xác nhận an toàn.")
            for event in ("sync_marker", "stop_command", "brake_start", "robot_rest"):
                if event not in event_names and not (odom_only and event == "sync_marker"):
                    issues.append(f"Thiếu mốc sự kiện {event}.")
            if not odom_only and event_names.count("sync_marker") < 2:
                issues.append("Cần hai mốc đồng bộ video ngoài.")
            try:
                cap = float(metadata.get("speed_cap_applied_mps"))
                planned_cap = float(task["speed_cap_mps"])
                if not math.isfinite(cap) or abs(cap - planned_cap) > 1e-6:
                    issues.append("Trần tốc độ áp dụng không khớp ma trận lượt.")
                if not self._commands_within_speed_cap(run_dir, planned_cap):
                    issues.append(f"Commands có lệnh vượt hoặc thiếu kiểm tra trần {planned_cap:.3f} m/s.")
                if not self._has_published_linear_motion(run_dir):
                    issues.append("Không có lệnh tuyến tính khác 0 được publish trong lượt phanh.")
            except (TypeError, ValueError):
                issues.append("Không kiểm tra được giới hạn tốc độ trong commands.csv.")
            try:
                payload = float(metadata.get("payload_kg"))
                if not math.isfinite(payload) or abs(payload - float(task["payload_kg"])) > 1e-6:
                    issues.append("Tải ghi trong lượt không khớp ma trận đã lập.")
            except (TypeError, ValueError, KeyError):
                issues.append("Metadata tải thêm không hợp lệ.")
            if not metadata.get("floor_type") or not metadata.get("payload_position"):
                issues.append("Metadata thiếu loại sàn hoặc vị trí/phân bố tải.")
            if not self._has_measured_translation(run_dir):
                issues.append("/odom không ghi nhận chuyển động đủ để tính đáp ứng phanh.")
        elif self.research_session.data["campaign"] == "B_R0":
            if (
                metadata.get("control_mode") != "live"
                or not metadata.get("safety_checked")
                or not metadata.get("consent_checked")
                or not metadata.get("reference_ready")
                or not metadata.get("participant_code")
            ):
                issues.append("Metadata thiếu chế độ live, an toàn, consent, video ngoài hoặc mã owner.")
            if event_names.count("sync_marker") < 2:
                issues.append("Cần hai mốc đồng bộ video ngoài.")
            if task["condition_id"] != "no_occlusion" and "occlusion_start" not in event_names:
                issues.append("Thiếu mốc occlusion_start; lượt không thể ghép với video ngoài.")
            if task["condition_id"] == "partial_occlusion" and "occlusion_end" not in event_names:
                issues.append("Thiếu mốc occlusion_end sau khi người hỗ trợ đi khỏi khung.")
            if task["condition_id"] == "decoy_first" and "decoy_visible" not in event_names:
                issues.append("Thiếu mốc decoy_visible cho điều kiện decoy xuất hiện trước.")
        report = {
            "passed": not issues,
            "task_id": task["task_id"],
            "run_dir": str(run_dir),
            "analysis_scope": (
                "sensor_output_stability_only_no_accuracy_claim"
                if self.research_session.data.get("campaign") == "D_STATIC"
                and self.research_session.data.get("settings", {}).get("distance_capture_mode")
                == "sensor_bin_only_no_ground_truth"
                else "planned_research_measurement"
            ),
            "issues": issues,
            "counts": counts,
            "event_names": event_names,
        }
        try:
            (run_dir / "capture_validation.json").write_text(
                json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
            )
        except OSError:
            report["passed"] = False
            report["issues"].append("Không ghi được capture_validation.json.")
        return report

    def finalize_research_session_run(self, run_info, run_dir, final_status):
        session = self.research_session
        task_id = run_info.get("auto_task_id", "")
        if not session or not task_id or not run_dir:
            return
        task = session.current_task()
        if not task or task.get("task_id") != task_id:
            return
        validation = self._validate_scheduled_run(task, run_dir)
        if final_status != "scenario_completed":
            validation["passed"] = False
            validation.setdefault("issues", []).append(f"Logger terminó con estado {final_status}.")
        session.mark_finalized(task_id, run_dir, validation)
        self.current_task = None
        self.current_schedule_trial = None
        self._loaded_schedule_task_id = ""
        if self._auto_pause_after_run:
            self._auto_pause_after_run = False
            session.pause()
            self._schedule_pause_state = True
            self._prepare_next_schedule_task()
            self.schedule_trial_label.setText(
                "Đã tạm dừng. Lượt đang làm được giữ riêng và sẽ được tạo lượt thử lại khi bạn tiếp tục."
            )
            self._refresh()
            return
        if validation.get("passed"):
            self.status_label.setText(
                f"Lượt {task_id} đã qua kiểm tra log. Đang nạp hướng dẫn cho lượt tiếp theo; robot vẫn khóa."
            )
        elif self._auto_guided_workflow and int(task.get("attempt", 1)) < 3:
            try:
                retried = session.retry(task_id)
            except ScheduleError:
                retried = None
            if retried:
                self.current_schedule_trial = None
                self._loaded_schedule_task_id = ""
                self._auto_distance_stable_frames = 0
                self._prepare_next_schedule_task()
                self.schedule_trial_label.setText(
                    f"Lượt thiếu dữ liệu đã được giữ riêng; tự tạo lượt thử lại {retried['attempt']}/3. "
                    "Đứng tại khoảng cách đang hướng dẫn, không cần bấm nút."
                )
                self._refresh()
                return
        elif self._auto_guided_workflow:
            session.pause()
            self._schedule_pause_state = True
            self.schedule_trial_label.setText(
                "Đã giữ đủ 3 lần thử nhưng vẫn chưa đủ mẫu ổn định. Phiên tự tạm dừng; kiểm tra vị trí/camera rồi nhấn Tiếp tục đo."
            )
        else:
            self.schedule_trial_label.setText(
                f"Lượt {task_id} được giữ nhưng chưa đạt kiểm tra tự động:\n• "
                + "\n• ".join(validation.get("issues", []))
                + "\nChọn Thử lại lượt thiếu hoặc Bỏ qua lượt có lý do."
            )
        self._prepare_next_schedule_task()
        self._refresh()
        if validation.get("passed") and self._auto_sensor_only:
            self._auto_distance_stable_frames = 0
            self.schedule_trial_label.setText(
                "Lượt hợp lệ đã lưu. Ma trận tự chuyển sang bước kế tiếp; đứng tại khoảng cách tiếp theo "
                "được hướng dẫn, đủ 10 frame là tự bắt đầu."
            )

    def _mode_text(self):
        names = {
            "live": "LIVE — G0 không publish /cmd_vel; G1 chỉ mở bám sau cử chỉ bắt đầu.",
            "dry_run": "DRY RUN — ghi dữ liệu, không phát lệnh chuyển động.",
            "pilot": "PILOT/DRY RUN — ghi dữ liệu, không phát lệnh chuyển động.",
            "log_only": "LOG ONLY — ghi dữ liệu, không phát lệnh chuyển động.",
        }
        return f"Chế độ ứng dụng: {names.get(self.control_mode, 'không xác định; chưa thu lượt live')}"

    def _study(self):
        return STUDIES[self.study_combo.currentData() or "A"]

    def _set_g0_layout(self, enabled):
        """Reduce G0 to the registration state, guided actions, and run controls."""
        phase = self.phase_combo.currentData()
        gesture_started_phase = enabled or phase == "g1"
        self.start_button.setVisible(not gesture_started_phase)
        self.motion_button.setVisible(not enabled and phase != "g1")
        self.schedule_box.setVisible(not enabled)
        self.reference_box.setVisible(
            not enabled and self.phase_combo.currentData() == "pilot"
            and STUDIES[self.study_combo.currentData() or "A"].get("gap_reference_required", False)
        )
        self.point_box.setVisible(
            not enabled and self.phase_combo.currentData() == "pilot"
            and self.study_combo.currentData() == "D"
            and self.condition_combo.currentData() == "static_geometry"
        )
        self.preflight_box.setTitle(
            "G0 — tự ghi nhận" if enabled else "G0/G1 — xác nhận chuẩn bị"
        )
        self.session_box.setTitle(
            "G0 — làm theo hướng dẫn trên màn hình" if enabled
            else "Ghi một lượt / đánh dấu thời điểm"
        )

        form_widgets = (
            self.study_combo, self.profile_combo, self.condition_combo,
            self.block_spin, self.repeat_spin, self.participant_edit,
            self.operator_edit, self.notes_edit, self.speed_target_edit,
            self.payload_edit, self.floor_edit, self.battery_edit,
            self.robot_firmware_edit, self.payload_position_edit,
        )
        for widget in form_widgets:
            widget.setVisible(not enabled)
            label = self.session_form.labelForField(widget)
            if label is not None:
                label.setVisible(not enabled)
        self.phase_combo.setVisible(True)
        phase_label = self.session_form.labelForField(self.phase_combo)
        if phase_label is not None:
            phase_label.setVisible(True)

        manual_event_controls = not enabled and self.phase_combo.currentData() != "g1"
        self.event_combo.setVisible(manual_event_controls)
        self.event_button.setVisible(manual_event_controls)
        self.motion_button.setVisible(not enabled and phase != "g1")
        self.g0_rgbd_check.setVisible(enabled)
        self.storage_label.setVisible(enabled or self.phase_combo.currentData() in {"g1", "pilot", "evaluation"})
        self.preflight_status_label.setVisible(True)
        for checkbox in self.preflight_checks:
            checkbox.setVisible(not enabled)
        phase = self.phase_combo.currentData()
        study = STUDIES[self.study_combo.currentData() or "A"]
        self.consent_check.setVisible(
            not enabled and phase in {"pilot", "evaluation"}
            and self.study_combo.currentData() in {"A", "B"}
        )
        self.reference_check.setVisible(
            not enabled and phase in {"pilot", "evaluation"}
            and study.get("reference_required", False)
        )
        self.safety_check.setVisible(not enabled and phase in {"g1", "pilot", "evaluation"})
        self.guided_action_label.setVisible(
            phase in {"preflight", "g1", "pilot", "evaluation"}
        )
        self.countdown_label.setVisible(
            phase in {"preflight", "g1", "pilot", "evaluation"}
        )
        self._update_guided_prompt()

    def _update_g0_prompt(self):
        if self.phase_combo.currentData() != "preflight":
            return
        if self._g0_run_completed and not self.run_active:
            prompt = "G0 đã hoàn tất. Dữ liệu và rosbag đã được lưu; xem thư mục lượt ở bên dưới."
        elif not self.run_active:
            prompt = (
                "Đăng ký owner trước. Khi giao diện báo có owner, giơ 2 ngón THEO DÕI liên tục 10 frame "
                "(khoảng 0,3–0,5 giây) để tự bắt đầu G0; rồi hạ tay và làm theo các bước hiện tiếp theo."
            )
        elif self._g0_stop_queued:
            prompt = "Đã đủ thao tác và thời lượng tối thiểu; ứng dụng đang tự dừng và kiểm tra dữ liệu."
        elif "g0_gesture_follow" not in self._g0_auto_events:
            prompt = "BƯỚC 1/4 — Giơ 2 ngón THEO DÕI liên tục 10 frame (khoảng 0,3–0,5 giây); sau đó hạ tay. "
            prompt += self._g0_time_limit_text()
        elif "g0_gesture_stop" not in self._g0_auto_events:
            prompt = "BƯỚC 2/4 — Giơ 3 ngón DỪNG liên tục 10 frame (khoảng 0,3–0,5 giây); sau đó hạ tay. "
            prompt += self._g0_time_limit_text()
        elif "g0_target_loss" not in self._g0_auto_events:
            if self._g0_loss_frames:
                remaining = max(0, self._g0_loss_frame_threshold - self._g0_loss_frames)
                prompt = (
                    f"BƯỚC 3/4 — Đang xác nhận mất dấu ({self._g0_loss_frames}/"
                    f"{self._g0_loss_frame_threshold} khung hình liên tiếp; còn {remaining}). "
                    "Tiếp tục đứng ngoài khung camera. " + self._g0_time_limit_text()
                )
            else:
                prompt = "BƯỚC 3/4 — Bước ra khỏi khung camera; chờ đủ 15 frame mất dấu. " + self._g0_time_limit_text()
        elif "g0_target_reacquired" not in self._g0_auto_events:
            prompt = "BƯỚC 4/4 — Quay lại trước camera, đứng yên đến khi hệ thống nhận đúng owner. " + self._g0_time_limit_text()
        else:
            elapsed = max(0.0, time.monotonic() - (self._g0_start_monotonic or time.monotonic()))
            minimum_s = float(RUN_TIMING_POLICIES["preflight"]["minimum_duration_s"])
            remaining_s = max(0, math.ceil(minimum_s - elapsed))
            prompt = (
                "Đã ghi đủ các thao tác. Đứng yên trước camera trong lúc lưu tiếp dữ liệu; "
                f"tự kết thúc sau khi đủ tối thiểu {minimum_s:g} giây (còn khoảng {remaining_s} giây). "
                + self._g0_time_limit_text()
            )
        if prompt != self._g0_last_prompt:
            self.guided_action_label.setText(prompt)
            self._g0_last_prompt = prompt

    def _g0_time_limit_text(self):
        if not self.run_active or self._g0_start_monotonic is None:
            return ""
        maximum = float(RUN_TIMING_POLICIES["preflight"]["maximum_duration_s"])
        remaining = max(0, math.ceil(maximum - (time.monotonic() - self._g0_start_monotonic)))
        return f"Giới hạn G0 còn {remaining} giây; hết giờ sẽ lưu là CHƯA ĐẠT."

    def _update_guided_prompt(self):
        """Show the exact operator action, completion counters, and time left."""
        phase = self.phase_combo.currentData()
        self._update_countdown_display(phase)
        if phase == "preflight":
            self._update_g0_prompt()
            return

        if phase == "g1":
            policy = RUN_TIMING_POLICIES["g1"]
            if not self.run_active:
                if self._g1_gate_complete:
                    prompt = (
                        "G1 ĐÃ ĐẠT — không đo G1 thêm. Giao diện sẽ chuyển sang G2 và chọn ma trận D tĩnh đầu tiên. "
                        "Đọc ô Ma trận thực nghiệm bên dưới; nó sẽ nêu dữ liệu cần chuẩn bị và nút để lập phiên."
                    )
                elif self._g1_start_rearm_required:
                    prompt = (
                        "G1 vừa kết thúc. Hạ tay và để cử chỉ về trạng thái nghỉ; "
                        "ứng dụng chỉ nhận lượt mới sau khi đã thấy trạng thái nghỉ."
                    )
                elif not self._g0_owner_registered:
                    prompt = "BƯỚC 1/2 — Đăng ký owner trên camera; đứng ở vị trí bám thường dùng (xấp xỉ 1,4 m từ tâm camera)."
                elif not (
                    self._odom_rest_since_monotonic is not None
                    and time.monotonic() - self._odom_rest_since_monotonic >= 0.5
                ):
                    prompt = "BƯỚC 2/2 — Giữ MiR đứng yên; chờ /odom xác nhận đứng yên liên tục 0,5 giây."
                elif not self.start_button.isEnabled():
                    prompt = "Chưa sẵn sàng G1. Xem dòng trạng thái điều kiện ở dưới; không giơ cử chỉ bắt đầu khi chưa báo SẴN SÀNG."
                else:
                    required = int(policy["auto_start_gesture_frames"])
                    prompt = (
                        f"SẴN SÀNG G1 — Giơ 2 ngón THEO DÕI liên tục {required} frame "
                        "(khoảng 0,3–0,5 giây) để ghi đúng 1 lượt. Sau khi giao diện báo ĐANG G1, hạ tay."
                    )
            elif self._auto_stop_waiting_for_rest:
                prompt = (
                    "ĐANG DỪNG G1 — Lệnh vận tốc 0 đã gửi. Đứng yên, không giơ lại cử chỉ; "
                    "ứng dụng chờ /odom dưới 0,02 m/s trong 0,5 giây rồi tự đóng lượt."
                )
            else:
                elapsed = max(0.0, time.monotonic() - (self._g1_run_started_monotonic or time.monotonic()))
                maximum = float(policy["maximum_duration_s"])
                left = max(0, math.ceil(maximum - elapsed))
                movement = min(float(policy["moving_duration_s"]), self._g1_moving_duration_s)
                frames = min(int(policy["minimum_frames"]), self._g1_frame_count)
                odom = min(int(policy["minimum_moving_odom_samples"]), self._g1_moving_odom_samples)
                prompt = (
                    "ĐANG GHI G1 — Bước chậm ra xa camera 1–2 bước theo đường thẳng để MiR bám tới; "
                    "dừng bước khi giao diện báo đang dừng. Không đi ngang qua đầu robot.\n"
                    f"Tiến độ tự dừng: chuyển động {movement:.1f}/{policy['moving_duration_s']:.1f} giây; "
                    f"camera {frames}/{policy['minimum_frames']} frame; /odom {odom}/{policy['minimum_moving_odom_samples']} mẫu.\n"
                    f"Còn tối đa {left} giây. Đủ cả 3 điều kiện thì dừng sớm; hết 20 giây khi thiếu mẫu sẽ lưu CHƯA ĐẠT."
                )
            self.guided_action_label.setText(prompt)
            return

        if phase == "pilot":
            study = self.study_combo.currentData() or "A"
            profile = self.profile_combo.currentData() or ""
            condition = self.condition_combo.currentData() or ""
            policy = RUN_TIMING_POLICIES["pilot"]
            campaign = (
                "D_STATIC" if study == "D" and condition == "static_geometry"
                else "D_BRAKE" if study == "D" and profile == "D_BRAKE"
                else "B_R0" if study == "B" and profile == "R0"
                else ""
            )
            maximum = float(policy.get("study_maximum_duration_s", {}).get(campaign, policy["maximum_duration_s"]))
            run_started = self._research_run_started_monotonic
            remaining = max(0, math.ceil(maximum - (time.monotonic() - run_started))) if self.run_active and run_started else int(maximum)
            if study == "B" and profile == "R0" and condition == "no_occlusion":
                target_frames = self._b_no_occlusion_target_frames
                seconds = float(policy["no_occlusion_duration_s"])
                if self.run_active and self._b_no_occlusion_start_at is not None:
                    seconds_left = max(0, math.ceil(seconds - (time.monotonic() - self._b_no_occlusion_start_at)))
                else:
                    seconds_left = int(seconds)
                prompt = (
                    ("BƯỚC 1 — Khi giao diện báo SẴN SÀNG, nhấn Bắt đầu lượt. " if not self.run_active else "")
                    + "B-R0 ĐỐI CHỨNG KHÔNG CHE — Đứng yên trong khung hình, không có người/vật cắt ngang. "
                    f"Giữ điều kiện ít nhất {seconds:g} giây và {policy['minimum_no_occlusion_target_frames']} frame mục tiêu. "
                    f"Tiến độ frame: {target_frames}/{policy['minimum_no_occlusion_target_frames']}; "
                    f"còn {seconds_left} giây tối thiểu. Giới hạn lượt {remaining} giây; đủ điều kiện sẽ tự dừng."
                )
            elif study == "B" and profile == "R0":
                reacq_left = None
                if self._b_reacquisition_complete_at is not None:
                    reacq_left = max(0, math.ceil(float(policy["post_reacquisition_s"]) - (time.monotonic() - self._b_reacquisition_complete_at)))
                condition_action = {
                    "partial_occlusion": (
                        "Owner đứng yên; người hỗ trợ đi ngang qua trục camera một lần, chỉ che một phần, "
                        "rồi đi hẳn ra. Không giữ tư thế che theo số giây cố định; khi người hỗ trợ đã đi khỏi khung, "
                        "chọn mốc Kết thúc che/cắt ngang. Ứng dụng đếm 3 giây rồi tự đóng; owner đứng yên để ghi nhận giữ dấu hay mất dấu tạm thời."
                    ),
                    "full_occlusion": (
                        "Owner đứng yên; người hỗ trợ che kín owner tới khi giao diện báo mất dấu, "
                        "sau đó đi ra để owner hiện lại. Owner đứng yên cho tới khi nhận lại ổn định."
                    ),
                    "decoy_first": (
                        "Owner đứng yên phía sau vùng che; người hỗ trợ/decoy xuất hiện trước, "
                        "rồi rời đường nhìn để owner xuất hiện lại. Không để MiR chạy theo decoy; "
                        "giám sát dừng nếu robot hướng theo sai người."
                    ),
                }.get(
                    condition,
                    "Owner đứng yên; người hỗ trợ thực hiện tình huống theo lịch rồi rời vùng nhìn.",
                )
                prompt = (
                    ("BƯỚC 1 — Khi giao diện báo SẴN SÀNG, nhấn Bắt đầu lượt. " if not self.run_active else "")
                    + f"B-R0 — {condition_action} "
                    + (
                        f"Đã đánh dấu kết thúc lượt đi ngang; ứng dụng đếm {policy['post_reacquisition_s']:g} giây rồi tự dừng. "
                        if condition == "partial_occlusion" and self._b_reacquisition_source == "operator_occlusion_end"
                        else f"Khi owner được nhận lại ổn định 10 frame, ứng dụng đếm {policy['post_reacquisition_s']:g} giây rồi tự dừng. "
                    )
                    + (f"Còn {reacq_left} giây trước khi đóng. " if reacq_left is not None else "")
                    + f"Giới hạn lượt {remaining} giây; hết hạn sẽ lưu CHƯA ĐẠT."
                )
            elif study == "D" and condition == "static_geometry":
                task = self.current_schedule_trial or (self.research_session.current_task() if self.research_session else None) or {}
                done = int(task.get("point_cursor", 0))
                required = int(task.get("required_measurements", policy["d_static_required_points_per_trial"]))
                if self._auto_sensor_only:
                    expected = self._expected_auto_distance()
                    next_distance = expected[1] if expected else 0.0
                    prompt = (
                        f"D TĨNH — {task.get('instructions', '')}\n"
                        f"Đứng để số camera hiển thị gần {next_distance:.2f} m, giữ yên 10 frame; "
                        "ứng dụng tự mở lượt, ghi rosbag và chụp mẫu. Sau mỗi mẫu, bước tới khoảng cách kế tiếp hiện trong bảng. "
                        f"Tiến độ {done}/{required}. Có thể tạm dừng bằng nút Tạm dừng đo hoặc giơ 3 ngón. "
                        "Đây là thống kê độ ổn định của số đo camera; không phải sai số độ chính xác vì không có g_ref độc lập."
                    )
                else:
                    prompt = (
                        ("BƯỚC 1 — Bắt đầu lượt trong lịch D tĩnh. " if not self.run_active else "")
                        + "D TĨNH — Không cần giữ một cử chỉ. Với từng điểm: đặt mục tiêu đúng vị trí, "
                        "nhập g_ref độc lập, bấm vào điểm đánh dấu trên ảnh để chọn pixel, rồi bấm Ghi điểm. "
                        f"Tiến độ lượt {done}/{required} điểm; đủ điểm sẽ tự chuyển ma trận. Còn tối đa {remaining} giây."
                    )
            elif study == "D" and profile == "D_BRAKE":
                if self._auto_brake_only:
                    task = self.current_schedule_trial or {}
                    speed_s = min(
                        float(RUN_TIMING_POLICIES["g1"]["moving_duration_s"]),
                        self._auto_brake_moving_duration_s,
                    )
                    prompt = (
                        f"D PHANH — lượt {task.get('sequence_index', '?')}/6, giới hạn "
                        f"{float(task.get('speed_cap_mps', 0.0)):.2f} m/s. "
                        "Chờ robot đứng yên, lùi thẳng cho số camera đạt 2,20 m trong 10 frame; "
                        "MiR tự bắt đầu bám, tự gửi lệnh dừng sau 4 giây chuyển động và /odom tự ghi đến khi đứng yên. "
                        f"Đã ghi chuyển động {speed_s:.1f}/4.0 giây; còn tối đa {remaining} giây. "
                        "Giơ 3 ngón hoặc nhấn Tạm dừng đo để dừng sớm."
                    )
                else:
                    prompt = (
                        ("BƯỚC 1 — Khi đã sẵn sàng khu vực, nhấn Bắt đầu lượt D phanh. " if not self.run_active else "")
                        + "D PHANH — Làm theo thứ tự trên lịch; cho MiR chạy ổn định ở trần tốc độ của lượt, "
                        "đánh dấu stop_command một lần, rồi đứng yên. /odom tự ghi brake_start và robot_rest; "
                        f"đến robot_rest lượt tự đóng. Còn tối đa {remaining} giây; hết hạn thiếu mốc sẽ lưu CHƯA ĐẠT."
                    )
            else:
                prompt = (
                    "KỊCH BẢN ĐANG KHÓA — Chưa thu lượt này. Xem lý do khóa ở trạng thái bên dưới."
                    if not self.start_button.isEnabled() and not self.run_active else
                    f"Làm theo từng bước trong Quy trình phía trên. Còn tối đa {remaining} giây; "
                    "đủ mốc sự kiện sẽ tự đóng, quá hạn sẽ lưu CHƯA ĐẠT."
                )
            self.guided_action_label.setText(prompt)
            return

        if phase == "evaluation":
            self.guided_action_label.setText(
                "G3 CHƯA MỞ — Chưa thu dữ liệu đánh giá chính. Hoàn thành pilot, khóa cấu hình và cỡ mẫu theo kế hoạch trước. "
                f"Giới hạn lượt khi được mở là {RUN_TIMING_POLICIES['evaluation']['maximum_duration_s']:g} giây; timeout không được tính là đạt."
            )

    @staticmethod
    def _format_countdown(seconds):
        seconds = max(0, int(seconds))
        return f"{seconds // 60:02d}:{seconds % 60:02d}"

    def _update_countdown_display(self, phase):
        """Keep the stop criteria and remaining time prominent in the guide."""
        if not hasattr(self, "countdown_label"):
            return
        policy = RUN_TIMING_POLICIES.get(phase, {})
        elapsed = max(
            0.0,
            time.monotonic() - self._research_run_started_monotonic,
        ) if self.run_active and self._research_run_started_monotonic else 0.0

        if phase == "preflight":
            maximum = float(policy.get("maximum_duration_s", 120.0))
            maximum_left = max(0, math.ceil(maximum - elapsed))
            actions_complete = {
                "g0_gesture_follow", "g0_gesture_stop",
                "g0_target_loss", "g0_target_reacquired",
            }.issubset(self._g0_auto_events)
            if not self.run_active:
                text = (
                    "G0: tự kết thúc khi đủ 4 thao tác + 30 giây + 150 frame. "
                    f"Giới hạn {self._format_countdown(maximum)} kể từ lúc bắt đầu."
                )
            elif actions_complete:
                minimum_left = max(0, math.ceil(float(policy["minimum_duration_s"]) - elapsed))
                text = (
                    f"G0 — CÒN {self._format_countdown(minimum_left)} tới mốc tối thiểu 00:30; "
                    f"giới hạn tuyệt đối còn {self._format_countdown(maximum_left)}. "
                    "Đủ thời gian và frame thì tự lưu/đóng; hết 02:00 thiếu bước là CHƯA ĐẠT."
                )
            else:
                text = (
                    f"G0 — GIỚI HẠN CÒN {self._format_countdown(maximum_left)}. "
                    "Tự kết thúc khi đủ 4 thao tác + 30 giây + 150 frame; hết giờ thiếu điều kiện là CHƯA ĐẠT."
                )
        elif phase == "g1":
            maximum = float(policy.get("maximum_duration_s", 20.0))
            maximum_left = max(0, math.ceil(maximum - elapsed))
            if not self.run_active:
                text = (
                    "G1: giơ 2 ngón THEO DÕI 10 frame rồi bước chậm ra xa camera. "
                    "Tự dừng khi đủ 4 giây chuyển động + 30 frame + 40 mẫu /odom; trần 00:20."
                )
            elif self._auto_stop_waiting_for_rest:
                text = "G1 — ĐÃ GỬI LỆNH DỪNG; chờ /odom xác nhận MiR đứng yên 0,5 giây để tự đóng lượt."
            else:
                movement_left = max(
                    0.0,
                    float(policy.get("moving_duration_s", 4.0)) - self._g1_moving_duration_s,
                )
                text = (
                    f"G1 — CÒN TỐI ĐA {self._format_countdown(maximum_left)}. "
                    f"Còn {movement_left:.1f} giây chuyển động để đạt mốc 4 giây; cần đủ 30 frame và 40 mẫu /odom. "
                    "Đủ cả ba thì dừng ngay; hết giờ sẽ lưu CHƯA ĐẠT."
                )
        elif phase == "pilot":
            study = self.study_combo.currentData() or "A"
            profile = self.profile_combo.currentData() or ""
            condition = self.condition_combo.currentData() or ""
            campaign = (
                "D_STATIC" if study == "D" and condition == "static_geometry"
                else "D_BRAKE" if study == "D" and profile == "D_BRAKE"
                else "B_R0" if study == "B" and profile == "R0"
                else ""
            )
            maximum = float(policy.get("study_maximum_duration_s", {}).get(campaign, policy.get("maximum_duration_s", 120.0)))
            maximum_left = max(0, math.ceil(maximum - elapsed))
            if study == "B" and profile == "R0" and condition == "no_occlusion":
                target_frames = self._b_no_occlusion_target_frames
                seconds = float(policy.get("no_occlusion_duration_s", 15.0))
                if self.run_active and self._b_no_occlusion_start_at is not None:
                    criterion_left = max(0, math.ceil(seconds - (time.monotonic() - self._b_no_occlusion_start_at)))
                else:
                    criterion_left = int(seconds)
                text = (
                    f"B-R0 KHÔNG CHE — còn {self._format_countdown(criterion_left)} để đủ 15 giây; "
                    f"frame owner {target_frames}/{policy.get('minimum_no_occlusion_target_frames', 100)}. "
                    f"Đủ cả hai tự đóng; giới hạn lượt còn {self._format_countdown(maximum_left)}."
                )
            elif study == "B" and profile == "R0" and self._b_reacquisition_complete_at is not None:
                left = max(0, math.ceil(float(policy.get("post_reacquisition_s", 3.0)) - (time.monotonic() - self._b_reacquisition_complete_at)))
                completion_label = (
                    "mốc kết thúc lượt đi ngang"
                    if self._b_reacquisition_source == "operator_occlusion_end"
                    else "owner ổn định 10 frame sau khi xuất hiện lại"
                )
                text = (
                    f"B-R0 — TỰ ĐÓNG SAU {self._format_countdown(left)} kể từ {completion_label}; "
                    f"giới hạn lượt còn {self._format_countdown(maximum_left)}."
                )
            elif study == "D" and condition == "static_geometry":
                task = self.current_schedule_trial or {}
                done = int(task.get("point_cursor", 0))
                required = int(task.get("required_measurements", policy.get("d_static_required_points_per_trial", 4)))
                text = (
                    f"D TĨNH — còn {max(0, required - done)} điểm ({done}/{required}); "
                    f"đủ {required} điểm tự đóng lượt. Trần còn {self._format_countdown(maximum_left)}."
                )
            elif study == "D" and profile == "D_BRAKE":
                if self._auto_brake_only:
                    moving_left = max(0.0, 4.0 - self._auto_brake_moving_duration_s)
                    text = (
                        f"D PHANH — tự phát lệnh dừng sau khi đủ 4 giây chuyển động "
                        f"(còn {moving_left:.1f} giây chuyển động); /odom xác nhận phanh và đứng yên. "
                        f"Trần lượt còn {self._format_countdown(maximum_left)}."
                    )
                else:
                    text = (
                        f"D PHANH — đánh dấu stop_command khi muốn dừng; /odom tự ghi brake_start và robot_rest, "
                        f"sau robot_rest lượt tự đóng. Trần còn {self._format_countdown(maximum_left)}; hết giờ thiếu mốc là CHƯA ĐẠT."
                    )
            else:
                text = (
                    f"LƯỢT PILOT — trần còn {self._format_countdown(maximum_left)}. "
                    "Tự đóng khi đủ mốc kịch bản; hết trần thiếu mốc sẽ lưu CHƯA ĐẠT."
                )
            if not self.run_active:
                text = text.replace("còn ", "tối đa ", 1)
        elif phase == "evaluation":
            maximum = float(policy.get("maximum_duration_s", 180.0))
            maximum_left = max(0, math.ceil(maximum - elapsed))
            text = (
                f"G3 CHƯA MỞ — khi được mở, trần mỗi lượt là {self._format_countdown(maximum)}; "
                "tự đóng theo tiêu chí đã khóa, timeout không được tính là đạt."
            )
            if self.run_active:
                text = f"G3 — CÒN TỐI ĐA {self._format_countdown(maximum_left)}; thiếu tiêu chí khi hết giờ là CHƯA ĐẠT."
        else:
            text = "Chọn một giai đoạn để xem thời lượng và điều kiện tự kết thúc."
        self.countdown_label.setText(text)

    def _auto_mark_g0_event(self, event_name, details=None):
        if event_name in self._g0_auto_events:
            return
        self._g0_auto_events.add(event_name)
        self.current_phase_id = event_name
        info = dict(self.current_task or self._collect_info())
        info.update({
            "auto_event": True,
            "event_capture_source": "camera_gesture_and_tracking_telemetry",
            "guided_protocol_id": "G0_auto_v1",
            "detected_frame_count": details.get("frame_count", "") if details else "",
        })
        self.event_requested.emit(event_name, info)
        labels = {
            "g0_gesture_follow": "Đã tự ghi nhận cử chỉ THEO DÕI.",
            "g0_gesture_stop": "Đã tự ghi nhận cử chỉ DỪNG.",
            "g0_target_loss": "Đã tự ghi nhận mục tiêu mất khỏi camera.",
            "g0_target_reacquired": "Đã tự ghi nhận camera nhận lại mục tiêu.",
            "g0_invalid_depth": "Đã tự ghi nhận frame có depth không hợp lệ.",
        }
        self.status_label.setText(labels.get(event_name, f"Đã tự ghi: {event_name}"))
        self._update_g0_prompt()

    def observe_g0_start_gesture(self, gesture_command):
        """Start G0 after a deliberate, sustained FOLLOW gesture."""
        if self.run_active or self.phase_combo.currentData() != "preflight":
            self._g0_start_gesture_frames = 0
            return
        if str(gesture_command or "").strip().lower() == "follow":
            self._g0_start_gesture_frames += 1
            required = RUN_TIMING_POLICIES["preflight"]["auto_start_gesture_frames"]
            if self._g0_start_gesture_frames >= required and self.start_button.isEnabled():
                self._start_run()
                if self.run_active:
                    # The gesture that opened the recording is also the first
                    # required G0 FOLLOW event.
                    self._g0_last_gesture_command = "idle"
                    self._g0_gesture_baseline_set = True
        else:
            self._g0_start_gesture_frames = 0

    def observe_g0_frame(self, gesture_command, target_present, controller_input_state=""):
        """Automatically mark G0 actions from the already logged camera telemetry."""
        if (
            not self.run_active
            or self.phase_combo.currentData() != "preflight"
            or self._g0_start_monotonic is None
        ):
            return

        self._g0_frame_count += 1

        if "g0_invalid_depth" not in self._g0_auto_events and "invalid_depth" in str(controller_input_state):
            self._auto_mark_g0_event("g0_invalid_depth")

        normalized_gesture = str(gesture_command or "").strip().lower()
        if not self._g0_gesture_baseline_set:
            self._g0_last_gesture_command = normalized_gesture
            self._g0_gesture_baseline_set = True
        elif normalized_gesture != self._g0_last_gesture_command:
            if normalized_gesture == "follow" and "g0_gesture_follow" not in self._g0_auto_events:
                self._auto_mark_g0_event("g0_gesture_follow")
            elif (
                normalized_gesture == "stop"
                and "g0_gesture_follow" in self._g0_auto_events
                and "g0_gesture_stop" not in self._g0_auto_events
            ):
                self._auto_mark_g0_event("g0_gesture_stop")
            self._g0_last_gesture_command = normalized_gesture

        if "g0_gesture_stop" in self._g0_auto_events:
            if target_present and "g0_target_loss" not in self._g0_auto_events:
                self._g0_target_seen = True
                self._g0_loss_frames = 0
            elif self._g0_target_seen and not target_present and "g0_target_loss" not in self._g0_auto_events:
                self._g0_loss_frames += 1
                if self._g0_loss_frames >= self._g0_loss_frame_threshold:
                    self._auto_mark_g0_event(
                        "g0_target_loss",
                        {"frame_count": self._g0_loss_frames},
                    )
            elif target_present and "g0_target_loss" in self._g0_auto_events:
                self._auto_mark_g0_event(
                    "g0_target_reacquired",
                    {"frame_count": self._g0_loss_frames},
                )

        self._update_g0_prompt()
        actions_complete = {
            "g0_gesture_follow", "g0_gesture_stop",
            "g0_target_loss", "g0_target_reacquired",
        }.issubset(self._g0_auto_events)
        if (
            actions_complete
            and time.monotonic() - self._g0_start_monotonic
            >= RUN_TIMING_POLICIES["preflight"]["minimum_duration_s"]
            and self._g0_frame_count
            >= RUN_TIMING_POLICIES["preflight"]["minimum_frames"]
            and not self._g0_stop_queued
        ):
            self._g0_stop_queued = True
            self._g0_run_completed = True
            self._update_g0_prompt()
            QTimer.singleShot(0, self._stop_run)

    def observe_g1_start_gesture(self, gesture_command):
        """Start a ready G1 run after ten consecutive FOLLOW gesture frames."""
        if self.run_active or self.phase_combo.currentData() != "g1":
            self._g1_start_gesture_frames = 0
            return
        normalized = str(gesture_command or "").strip().lower()
        if self._g1_start_rearm_required:
            self._g1_start_gesture_frames = 0
            if normalized != "follow":
                self._g1_start_rearm_required = False
                self._update_guided_prompt()
            return
        if normalized == "follow":
            self._g1_start_gesture_frames += 1
            required = RUN_TIMING_POLICIES["g1"]["auto_start_gesture_frames"]
            safely_stationary = bool(
                self._odom_rest_since_monotonic is not None
                and time.monotonic() - self._odom_rest_since_monotonic >= 0.5
            )
            if (
                self._g1_start_gesture_frames >= required
                and self.start_button.isEnabled()
                and safely_stationary
            ):
                self._start_run()
                if self.run_active:
                    self._g1_last_gesture_command = "follow"
                    self._g1_start_gesture_frames = 0
        else:
            self._g1_start_gesture_frames = 0

    def observe_g1_frame(self, gesture_command):
        """Track G1 frames and preserve the three-finger early-stop override."""
        if not self.run_active or self.phase_combo.currentData() != "g1":
            return
        self._g1_frame_count += 1
        if self._g1_stop_event_logged:
            return
        normalized = str(gesture_command or "").strip().lower()
        if self._g1_last_gesture_command is None:
            self._g1_last_gesture_command = normalized
            return
        if normalized == "stop" and self._g1_last_gesture_command != "stop":
            self._queue_research_stop(
                "DỪNG bằng cử chỉ 3 ngón",
                event_source="gesture_telemetry",
            )
        self._g1_last_gesture_command = normalized

    def _observe_g1_odometry(self, linear_x, linear_y, angular_z):
        now = time.monotonic()
        speed = math.hypot(float(linear_x), float(linear_y))
        angular_speed = abs(float(angular_z))
        self._latest_odom_speed_mps = speed
        self._latest_odom_angular_speed_rps = angular_speed
        if speed <= 0.02 and angular_speed <= 0.02:
            if self._odom_rest_since_monotonic is None:
                self._odom_rest_since_monotonic = now
        else:
            self._odom_rest_since_monotonic = None
        if not self.run_active:
            return
        if self.phase_combo.currentData() == "g1":
            if speed > 0.02:
                self._g1_moving_odom_samples += 1
                previous = self._g1_last_moving_sample_monotonic
                if previous is not None:
                    delta = now - previous
                    if 0.0 < delta <= 0.2:
                        self._g1_moving_duration_s += delta
                self._g1_last_moving_sample_monotonic = now
            else:
                self._g1_last_moving_sample_monotonic = None
            return
        if (
            self._auto_brake_only and self.phase_combo.currentData() == "pilot"
            and self.research_session
            and self.research_session.data.get("campaign") == "D_BRAKE"
            and self.current_schedule_trial
        ):
            if self._auto_brake_stop_requested and not self._auto_brake_start_logged:
                pre_stop_speed = float(self._auto_brake_pre_stop_speed_mps or 0.0)
                drop_threshold = max(0.02, pre_stop_speed * 0.05)
                if 0.03 < pre_stop_speed <= 0.05 and speed <= pre_stop_speed - drop_threshold:
                    info = dict(self.current_task or self._collect_info())
                    info.update({
                        "auto_event": True,
                        "event_capture_source": "odometry_speed_drop_after_stop",
                        "pre_stop_speed_mps": pre_stop_speed,
                        "observed_speed_mps": speed,
                        "brake_start_drop_threshold_mps": drop_threshold,
                    })
                    self.event_requested.emit("brake_start", info)
                    self._auto_brake_start_logged = True
            if speed > 0.02:
                previous = self._auto_brake_last_moving_sample
                if previous is not None:
                    delta = now - previous
                    if 0.0 < delta <= 0.2:
                        self._auto_brake_moving_duration_s += delta
                self._auto_brake_last_moving_sample = now
            else:
                self._auto_brake_last_moving_sample = None
            required_s = float(
                self.research_session.data.get("settings", {}).get("automatic_stop_after_moving_s", 4.0)
            )
            if self._auto_brake_moving_duration_s >= required_s:
                self._queue_research_stop(
                    f"D phanh tự động đủ {required_s:g} giây chuyển động; đang ghi đến lúc robot dừng."
                )

    def _queue_research_stop(self, reason, event_source="automatic_data_gate", timeout=False):
        if not self.run_active or self._auto_stop_waiting_for_rest:
            return
        self._research_stop_event_seen = True
        self._auto_stop_waiting_for_rest = self.control_mode == "live"
        self._auto_timeout_reason = str(reason) if timeout else ""
        info = dict(self.current_task or self._collect_info())
        info.update({
            "auto_event": True,
            "event_capture_source": event_source,
            "auto_stop_reason": str(reason),
            "auto_timeout": bool(timeout),
        })
        if self.current_task is not None:
            self.current_task.update({
                "auto_stop_reason": str(reason),
                "auto_timeout": bool(timeout),
                "auto_timeout_reason": str(reason) if timeout else "",
            })
        if self._auto_brake_only:
            self._auto_brake_stop_requested = True
            self._auto_brake_pre_stop_speed_mps = self._latest_odom_speed_mps
            self._auto_brake_start_logged = False
        self._g1_stop_event_logged = True
        self.event_requested.emit("stop_command", info)
        self.motion_inhibit_requested.emit(True)
        if self._auto_sensor_only:
            self._auto_stop_waiting_for_rest = False
            self.status_label.setText(f"{reason}; đang tự đóng lượt tĩnh và lưu dữ liệu.")
            QTimer.singleShot(0, self._stop_run)
            return
        self.status_label.setText(
            f"{reason}; đã gửi lệnh 0 và đang chờ /odom xác nhận đứng yên."
            if self.control_mode == "live" else f"{reason}; đang đóng và lưu lượt."
        )
        self._update_guided_prompt()
        if self.control_mode != "live":
            QTimer.singleShot(0, self._stop_run)

    def _handle_automatic_odom_event(self, event_name):
        if (
            event_name == "robot_rest"
            and self.run_active
            and self._auto_stop_waiting_for_rest
            and self._research_stop_event_seen
        ):
            self.status_label.setText(
                "/odom xác nhận MiR đã đứng yên; ứng dụng tự đóng và kiểm tra log."
            )
            QTimer.singleShot(0, self._stop_run)

    def _update_automatic_preflight_state(self):
        """Derive checklist state from the current snapshot, completed G0, and disk."""
        snapshot_ok = bool(
            self._software_snapshot.get("source_snapshot_complete")
            and self._software_snapshot.get("yolo_weights_sha256")
        )
        g0_ok = self._has_verified_phase_run("preflight")
        try:
            free_gib = shutil.disk_usage(
                os.environ.get("EXPERIMENT_LOG_ROOT", "/app/experiments/logs")
            ).free / (1024 ** 3)
            storage_ok = free_gib >= 2.0
        except OSError:
            free_gib = 0.0
            storage_ok = False
        self._storage_ready = storage_ok

        automatic_states = (
            snapshot_ok,
            g0_ok,
            g0_ok,
            g0_ok,
            storage_ok,
        )
        for checkbox, checked in zip(self.preflight_checks, automatic_states):
            checkbox.blockSignals(True)
            checkbox.setChecked(bool(checked))
            checkbox.setEnabled(False)
            checkbox.blockSignals(False)

        # The operator previously confirmed this fixed lab setup and that the
        # physical stop is kept available. The live motion release remains a
        # separate deliberate action for each trial.
        self.safety_check.setChecked(True)
        self.safety_check.setEnabled(False)
        if not snapshot_ok:
            self.preflight_status_label.setText(
                "Đang thiếu snapshot code/model hoàn chỉnh; ứng dụng tự đối chiếu sau khi cập nhật cấu hình."
            )
        elif not g0_ok:
            self.preflight_status_label.setText(
                "Chưa có G0 đạt với đúng snapshot hiện tại. Hoàn tất một lượt G0; các mục log sẽ tự chuyển sang đạt."
            )
        elif not storage_ok:
            self.preflight_status_label.setText(
                f"G0 đã đạt; dung lượng còn {free_gib:.1f} GiB, thấp hơn ngưỡng 2 GiB để tiếp tục ghi an toàn."
            )
        else:
            self.preflight_status_label.setText(
                f"G0, checksum, timestamp, CSV/bag, /odom và cấu hình đã tự xác nhận; còn {free_gib:.1f} GiB."
            )
        return g0_ok

    def _refresh(self, *_args):
        self._set_g0_layout(self.phase_combo.currentData() == "preflight")
        if self.phase_combo.currentData() == "g1" and self.study_combo.currentData() != "D":
            self._set_combo_data(self.study_combo, "D")
            self._set_g0_layout(False)
        if self.run_active:
            study_id = self.study_combo.currentData() or "A"
            profile_id = self.profile_combo.currentData() or ""
            profile = next((item for item in STUDIES[study_id]["profiles"] if item[0] == profile_id), None)
            can_unlock = bool(
                self.control_mode == "live"
                and study_id in {"A", "B", "D"}
                and profile_id in {"S0", "R0", "D_BRAKE"}
                and profile and profile[2]
                and self.safety_check.isChecked()
                and self.phase_combo.currentData() in {"pilot", "g1"}
                and (self.phase_combo.currentData() != "g1" or (study_id == "D" and profile_id == "D_BRAKE"))
            )
            self.motion_button.setEnabled(can_unlock)
            self.reference_button.setEnabled(
                self.phase_combo.currentData() == "pilot"
                and STUDIES[study_id].get("gap_reference_required", False)
            )
            self.point_button.setEnabled(
                study_id == "D"
                and self.phase_combo.currentData() == "pilot"
                and self.condition_combo.currentData() == "static_geometry"
            )
            self.start_button.setEnabled(False)
            self._refresh_schedule_controls()
            return
        study_id = self.study_combo.currentData() or "A"
        study = STUDIES[study_id]
        self._selected_study = study_id
        prior_profile = self.profile_combo.currentData()
        self.profile_combo.blockSignals(True)
        self.profile_combo.clear()
        for profile_id, label, implemented in study["profiles"]:
            readiness = "sẵn trong nhánh hiện tại" if implemented else "chưa triển khai/xác nhận"
            self.profile_combo.addItem(f"{profile_id} — {label} ({readiness})", profile_id)
        selected_profile = self.profile_combo.findData(prior_profile)
        if selected_profile >= 0:
            self.profile_combo.setCurrentIndex(selected_profile)
        self.profile_combo.blockSignals(False)
        if self.phase_combo.currentData() == "g1":
            brake_profile = self.profile_combo.findData("D_BRAKE")
            if brake_profile >= 0:
                self.profile_combo.setCurrentIndex(brake_profile)

        prior_condition = self.condition_combo.currentData()
        self.condition_combo.blockSignals(True)
        self.condition_combo.clear()
        for condition in self.CONDITION_OPTIONS[study_id]:
            self.condition_combo.addItem(self.CONDITION_LABELS[condition], condition)
        selected_condition = self.condition_combo.findData(prior_condition)
        if selected_condition >= 0:
            self.condition_combo.setCurrentIndex(selected_condition)
        self.condition_combo.blockSignals(False)
        if self.phase_combo.currentData() == "g1" and study_id == "D":
            if not str(self.condition_combo.currentData() or "").startswith("brake_"):
                self.condition_combo.blockSignals(True)
                brake_condition = self.condition_combo.findData("brake_speed_low_no_load")
                if brake_condition >= 0:
                    self.condition_combo.setCurrentIndex(brake_condition)
                self.condition_combo.blockSignals(False)

        self.event_combo.clear()
        event_options = study["events"]
        if self.phase_combo.currentData() in {"preflight", "g1"}:
            event_options = []
        for event_id, event_label in event_options:
            if event_id in self.ODOM_AUTOMATIC_EVENTS:
                continue
            self.event_combo.addItem(event_label, event_id)

        phase = self.phase_combo.currentData()
        procedure = "\n".join(f"{i + 1}. {step}" for i, step in enumerate(study["procedure"]))
        prep = "\n".join(f"• {item}" for item in study["preparation"])
        if phase == "preflight":
            procedure = "\n".join((
                "1. Đăng ký khuôn mặt; chờ giao diện báo có owner.",
                "2. Giơ 2 ngón THEO DÕI liên tục 10 khung hình để tự bắt đầu G0. Robot vẫn bị khóa; RGB-D chỉ bắt đầu ghi sau cử chỉ này.",
                "3. Làm theo ô hướng dẫn màu xanh: giơ 2 ngón THEO DÕI, giơ 3 ngón DỪNG, bước khỏi khung hình đến khi mất dấu được xác nhận, rồi quay lại.",
                "4. Sau khi đủ thao tác và tối thiểu 30 giây, G0 tự đóng và kiểm tra CSV, /odom, stage timing cùng khả năng mở lại bag. Nếu chưa đủ thao tác sau 120 giây, lượt tự đóng nhưng sẽ bị đánh dấu chưa đạt.",
                "5. Thời gian UTC, monotonic, ROS, frame RGB-D, lệnh và trạng thái được ghi tự động; không cần điện thoại, video ngoài, sync marker hay bấm đánh dấu sự kiện.",
            ))
            prep = "• G0 là kiểm tra hệ thống, không phải kết quả A–D. Ứng dụng giữ chế độ LIVE nhưng khóa publish /cmd_vel trong G0; khi chuyển sang G1, cùng giao diện tự mở điều khiển tốc độ thấp. Bag chỉ ghi trong lượt đã bắt đầu, không ghi nền. Depth lỗi được lưu nếu tự xuất hiện; không cần tạo lỗi này."
        elif phase == "g1":
            procedure = "\n".join((
                "1. Ứng dụng đã tự chọn D_BRAKE, MiR100-01, sàn cố định và tải thêm 0 kg. Giữ hành lang trống, dừng vật lý trong tầm với.",
                "2. Đăng ký khuôn mặt trong ứng dụng LIVE; chờ giao diện báo có owner.",
                "3. Đứng ở vị trí bám thường dùng (xấp xỉ 1,4 m từ tâm camera); giữ MiR đứng yên, giơ 2 ngón THEO DÕI liên tục 10 frame (0,3–0,5 giây). Hạ tay ngay khi thấy ĐANG G1. Mỗi cử chỉ chỉ mở một lượt.",
                "4. Khi giao diện hiện ĐANG G1, bước chậm ra xa camera 1–2 bước theo đường thẳng để MiR bám tới. Ứng dụng đếm tiến độ: 4 giây chuyển động, 30 frame và 40 mẫu /odom; đủ cả ba thì tự dừng.",
                "5. Sau lệnh dừng, đứng yên; ứng dụng tự chờ /odom xác nhận vận tốc dưới 0,02 m/s trong 0,5 giây rồi đóng lượt. Cử chỉ 3 ngón và nút dừng vật lý vẫn dùng được để dừng sớm.",
                "6. Nếu không thấy chuyển động, ứng dụng gửi dừng ở giây thứ 20 và giữ lượt ở trạng thái chưa đạt nếu odometry không xác nhận được chuyển động.",
            ))
            prep = "• G1 chỉ xác nhận điều khiển/odometry/an toàn; không phải kết quả D phanh. Pin/firmware không có telemetry sẽ được ghi unknown."
        self.instructions.setPlainText(
            f"{study['title']} — {study['journal']}\n\n"
            f"Câu hỏi: {study['question']}\n\n"
            f"Chuẩn bị:\n{prep}\n\n"
            f"Quy trình:\n{procedure}\n\n"
            f"Số liệu chính: {study['metrics']}\n\n"
            "Lượt là đơn vị phân tích; frame chỉ là chuỗi mẫu trong một lượt. Giữ lượt lỗi và kết quả xấu, ghi lý do; không xóa dữ liệu gốc."
        )
        if phase == "preflight":
            guide_metrics = (
                "<b>Tự ghi trong G0:</b> RGB-D và số frame; gesture; trạng thái có/mất dấu và nhận lại owner; "
                "depth/đầu vào bộ điều khiển; lệnh yêu cầu và publish; /odom; thời gian UTC, monotonic, ROS; "
                "stage timing; phiên bản và checksum code/model. G0 là kiểm tra hệ thống, không phải kết quả nghiên cứu."
            )
        elif phase == "g1":
            guide_metrics = (
                "<b>Điều kiện tự dừng G1:</b> ≥4 giây chuyển động đo bằng /odom + ≥30 frame + ≥40 mẫu /odom khi đang chuyển động. "
                "Tự dừng khi đủ cả ba; giới hạn 20 giây, thiếu điều kiện thì lưu CHƯA ĐẠT. Chỉ cần 1 lượt G1 hợp lệ."
            )
        elif phase == "pilot":
            guide_metrics = (
                f"<b>Trần thời gian:</b> tối đa {RUN_TIMING_POLICIES['pilot']['maximum_duration_s']:g} giây cho pilot chưa có giới hạn riêng; "
                "B-R0 tối đa 90 giây, D tĩnh 300 giây, D phanh 30 giây. Hết hạn khi thiếu tiêu chí sẽ lưu CHƯA ĐẠT."
            )
        elif phase == "evaluation":
            guide_metrics = (
                f"<b>Trần G3:</b> {RUN_TIMING_POLICIES['evaluation']['maximum_duration_s']:g} giây; "
                "hiện G3 đang khóa đến khi chốt đủ điều kiện đánh giá."
            )
        else:
            guide_metrics = f"<b>Trạng thái code:</b> {study['ready_note']}"
        self.metrics_label.setText(guide_metrics)

        profile_id = self.profile_combo.currentData()
        profile = next((item for item in study["profiles"] if item[0] == profile_id), None)
        implemented = bool(profile and profile[2])
        rgbd_enabled = os.environ.get("EXPERIMENT_RECORD_RGBD", "0").strip().lower() in {"1", "true", "yes", "on"}
        is_preflight = phase == "preflight"
        is_g1 = phase == "g1"
        is_evaluation = phase == "evaluation"
        g0_bag_requested = is_preflight
        g0_mode_ok = not is_preflight or self.control_mode == "live"
        g0_verified = self._update_automatic_preflight_state()
        all_preflight = all(item.isChecked() for item in self.preflight_checks)
        human_study = study_id in {"A", "B"}
        live_profile = study_id in {"A", "B", "D"} and profile_id not in {"D_STATIC"}
        safety_ok = (
            self.safety_check.isChecked()
            if live_profile and self.control_mode == "live" and not is_preflight else True
        )
        registration_required = is_preflight or is_g1
        registration_ok = not registration_required or self._g0_owner_registered
        live_motion_required = (
            is_g1
            or (study_id == "B" and phase == "pilot")
            or (study_id == "D" and profile_id == "D_BRAKE" and phase == "pilot")
        )
        live_mode_ok = not live_motion_required or self.control_mode == "live"
        brake_metadata_required = (
            study_id == "D" and profile_id == "D_BRAKE"
            and phase in {"pilot", "g1"}
        )
        brake_metadata_ok = True
        if brake_metadata_required:
            try:
                speed = float(self.speed_target_edit.text())
                payload = float(self.payload_edit.text())
                max_trial_cap = 0.10 if is_g1 else 0.35
                brake_metadata_ok = (
                    math.isfinite(speed) and 0.04 <= speed <= max_trial_cap
                    and math.isfinite(payload) and payload >= 0
                    and bool(self.floor_edit.text().strip())
                )
            except (TypeError, ValueError):
                brake_metadata_ok = False
        consent_ok = self.consent_check.isChecked() if human_study and phase in {"pilot", "evaluation"} else True
        reference_ok = (
            self.reference_check.isChecked()
            if study["reference_required"] and phase in {"pilot", "evaluation"}
            else True
        )
        if (
            self._auto_sensor_only and study_id == "D"
            and self.condition_combo.currentData() == "static_geometry"
            and phase == "pilot"
        ):
            reference_ok = True
        if (
            self._auto_brake_only and study_id == "D"
            and profile_id == "D_BRAKE" and phase == "pilot"
        ):
            reference_ok = True
        sync_ok = self.preflight_checks[1].isChecked() if phase in {"pilot", "evaluation"} else True
        recording_ok = rgbd_enabled or (
            phase not in {"pilot", "evaluation"} and not g0_bag_requested
        )
        g1_supported = study_id == "D" and profile_id == "D_BRAKE"
        pilot_supported = (implemented and not is_evaluation) or (is_g1 and g1_supported)
        if is_g1:
            pilot_supported = bool(implemented and g1_supported)
        study_specific_block = study_id == "C" and phase in {"g1", "pilot", "evaluation"}
        a_replay_block = study_id == "A" and phase in {"g1", "pilot", "evaluation"}
        if study_specific_block:
            pilot_supported = False
        if a_replay_block:
            pilot_supported = False
        if is_preflight:
            pilot_supported = True
        preflight_ok = all_preflight or is_preflight
        g1_verified = g0_verified and self._has_verified_phase_run("g1")
        self._g1_gate_complete = bool(g1_verified)
        if is_g1 and g1_verified and not self.run_active and not self._g2_handoff_running:
            self._handoff_to_g2_if_gates_passed()
            return
        phase_gate_ok = (
            is_preflight
            or (is_g1 and g0_verified)
            or (phase in {"pilot", "evaluation"} and g0_verified and g1_verified)
        )
        ready = (
            preflight_ok and safety_ok and live_mode_ok and g0_mode_ok
            and registration_ok
            and (not is_preflight or bool(getattr(self, "_storage_ready", False)))
            and brake_metadata_ok and consent_ok
            and reference_ok and sync_ok and recording_ok and pilot_supported
            and phase_gate_ok
            and not (is_g1 and g1_verified)
        )
        if is_preflight and not bool(getattr(self, "_storage_ready", False)):
            reason = "Dung lượng trống dưới 2 GiB; ứng dụng tạm chặn G0 để tránh tạo bag dở dang."
        elif is_preflight and g0_bag_requested and not rgbd_enabled:
            reason = "G0 bắt buộc ghi và mở lại bag RGB-D ngắn; bật EXPERIMENT_RECORD_RGBD=1 trước khi mở ứng dụng."
        elif is_preflight and not g0_mode_ok:
            reason = "G0/G1 dùng cùng chế độ LIVE; G0 khóa publish /cmd_vel, G1 chỉ mở bám sau cử chỉ bắt đầu."
        elif is_preflight and not registration_ok:
            reason = "Đăng ký khuôn mặt trên camera trước; nút bắt đầu sẽ tự mở khi giao diện nhận owner."
        elif is_preflight:
            reason = "Sẵn sàng: đăng ký owner rồi giơ 2 ngón THEO DÕI trong 10 khung hình để tự bắt đầu G0."
        elif is_g1 and not g0_verified:
            reason = "Chưa có G0 đạt kiểm tra trong log cùng phiên bản code/model. Hoàn tất G0: đủ 30 giây, frame/stage timing, thao tác tự nhận diện, bag đọc lại được và lệnh /cmd_vel không publish."
        elif is_g1 and g1_verified:
            reason = "G1 đã có một lượt hợp lệ với đúng snapshot code/model; cổng chỉ cần 1 lượt. Không ghi thêm G1; chuyển sang G2 khi sẵn sàng."
        elif phase in {"pilot", "evaluation"} and not g0_verified:
            reason = "Chưa có G0 đạt kiểm tra trong log cùng phiên bản code/model. Hoàn tất G0 trước khi chuyển sang pilot."
        elif phase in {"pilot", "evaluation"} and not g1_verified:
            reason = "Chưa có G1 đạt kiểm tra trong log cùng phiên bản code/model. Hoàn tất D_BRAKE tốc độ thấp sau G0 trước khi chuyển sang pilot."
        elif is_g1 and not g1_supported:
            reason = "G1 dùng D_BRAKE baseline để kiểm tra MiR; chọn nghiên cứu D và profile D_BRAKE."
        elif is_g1 and not registration_ok:
            reason = "Đăng ký lại khuôn mặt sau khi mở ứng dụng LIVE; nút bắt đầu sẽ tự mở khi nhận owner."
        elif is_g1 and not all_preflight:
            reason = "Chờ G0 và kiểm tra dung lượng; các mục xác nhận được ứng dụng tự cập nhật."
        elif is_g1 and not live_mode_ok:
            reason = "G1 cần chế độ LIVE; G0 và G1 đã dùng cùng phiên ứng dụng, không cần khởi động lại."
        elif is_g1 and not brake_metadata_ok:
            reason = "Cấu hình G1 tự đặt tốc độ 0,05 m/s, sàn cố định và tải thêm 0 kg."
        elif is_g1:
            reason = "Sẵn sàng: giữ robot đứng yên, đăng ký owner rồi giơ 2 ngón THEO DÕI trong 10 khung hình; G1 tự ghi, mở bám tốc độ thấp và dừng khi đủ mẫu."
        elif is_evaluation:
            reason = "Chưa mở G3: cần hoàn tất pilot, triển khai/khóa đủ profile đối chứng và chốt cỡ mẫu/tiêu chí."
        elif study_specific_block:
            reason = "C đang khóa live: cần dữ liệu phanh D, tham chiếu gap và triển khai/kiểm chứng B1–B3 trước."
        elif a_replay_block:
            reason = "A0 replay bench chưa có runner và S1/S2 chưa được triển khai; chỉ ghi G0 cho tới khi đủ ba lịch S0/S1/S2."
        elif not implemented and not is_preflight:
            reason = "Profile này chưa có thuật toán đã xác nhận; giao diện không cho ghi nhãn kết quả như thể đã chạy profile."
        elif not recording_ok:
            reason = "Lượt cần RGB-D nhưng EXPERIMENT_RECORD_RGBD chưa bật trước khi mở ứng dụng."
        elif not live_mode_ok:
            reason = "Kịch bản này cần chuyển động robot thật; dry-run không được ghi nhãn thành lượt pilot live."
        elif not brake_metadata_ok:
            reason = "D phanh dùng tốc độ đã lập, sàn cố định và tải thêm 0 kg."
        elif not all_preflight:
            reason = "Chờ G0 đạt và đủ dung lượng; các mục kỹ thuật được xác nhận tự động."
        elif not safety_ok:
            reason = "Cần xác nhận khu vực và giám sát trước lượt có chuyển động live."
        elif not consent_ok:
            reason = "Cần hoàn tất đồng thuận/quyền sử dụng hình ảnh cho nghiên cứu có người."
        elif not reference_ok:
            reason = "Nghiên cứu này cần nguồn gap độc lập đã đồng bộ."
        elif not sync_ok:
            reason = "Chưa xác nhận sai số đồng bộ; chưa bắt đầu thu pilot."
        else:
            reason = "Đã qua checklist hiện tại. G0 chỉ ghi kiểm tra; pilot vẫn phải làm đúng quy trình lab."
        self.ready_label.setText(("SẴN SÀNG — " if ready else "CHƯA SẴN SÀNG — ") + reason)
        scheduled_start_allowed = True
        if self.research_session and self.research_session.data.get("state") in {"active", "paused"}:
            scheduled_task = self.research_session.current_task()
            scheduled_start_allowed = bool(
                self.research_session.data.get("state") == "active"
                and scheduled_task and scheduled_task.get("status") == "pending"
            )
        self.start_button.setEnabled(ready and not self.run_active and scheduled_start_allowed)
        self.start_button.setText(
            "Bắt đầu ghi G0" if is_preflight
            else "Bắt đầu G1 — kiểm tra MiR" if is_g1
            else "Bắt đầu ghi lượt pilot"
        )
        can_unlock = bool(
            self.run_active and self.control_mode == "live" and live_profile
            and safety_ok and not is_preflight and not is_evaluation
            and implemented and not study_specific_block
            and (not is_g1 or g1_supported)
        )
        self.motion_button.setEnabled(can_unlock)
        self.motion_button.setChecked(False)
        self.motion_button.setText("Mở khóa chuyển động trong lượt")
        self.reference_button.setEnabled(
            self.run_active and phase == "pilot"
            and study.get("gap_reference_required", False)
        )
        is_static_geometry = (
            self.run_active and study_id == "D"
            and phase == "pilot"
            and self.condition_combo.currentData() == "static_geometry"
        )
        self.point_button.setEnabled(is_static_geometry)
        self._update_guided_prompt()
        self._update_progress(study_id)
        self._update_storage_label()
        self._refresh_schedule_controls()

    def _refresh_schedule_controls(self):
        session = self.research_session
        state = session.data.get("state") if session else ""
        active = state in {"active", "paused"}
        task = session.current_task() if session else None
        if session:
            counts = session.summary()
            self.schedule_status_label.setText(
                f"{session.data['campaign_title']} — {session.data['session_id']} — "
                + ", ".join(f"{key}: {value}" for key, value in counts.items() if value)
                + f". Lịch: {session.path}"
            )
        selected = self.schedule_campaign_combo.currentData()
        if selected in BLOCKED_CAMPAIGNS and not active:
            self.schedule_trial_label.setText(BLOCKED_CAMPAIGNS[selected])
        elif not active and self._g1_gate_complete:
            self.schedule_trial_label.setText(self._campaign_start_guidance(selected))
        self.schedule_campaign_combo.setEnabled(not active and not self.run_active)
        self.schedule_distances_edit.setEnabled(not active and not self.run_active)
        self.schedule_pitches_edit.setEnabled(not active and not self.run_active)
        self.schedule_speeds_edit.setEnabled(not active and not self.run_active)
        self.schedule_payloads_edit.setEnabled(not active and not self.run_active)
        self.schedule_create_button.setEnabled(
            not active and not self.run_active
            and self.schedule_campaign_combo.currentData() not in BLOCKED_CAMPAIGNS
        )
        self.schedule_pause_button.setEnabled(active and bool(task))
        self.schedule_pause_button.setText("Tiếp tục đo" if state == "paused" else "Tạm dừng đo")
        self.schedule_skip_button.setEnabled(bool(
            active and not self.run_active and task
            and task.get("status") in {"pending", "incomplete", "interrupted"}
        ))
        self.schedule_retry_button.setEnabled(bool(
            active and not self.run_active and task
            and task.get("status") in {"incomplete", "interrupted"}
        ))
        self.schedule_cancel_button.setEnabled(active and not self.run_active)
        schedule_fields = (
            self.study_combo, self.phase_combo, self.profile_combo, self.condition_combo,
            self.block_spin, self.repeat_spin, self.participant_edit, self.operator_edit,
            self.notes_edit, self.speed_target_edit, self.payload_edit, self.floor_edit,
            self.battery_edit, self.robot_firmware_edit, self.payload_position_edit,
            self.consent_check, self.reference_check, self.safety_check,
            self.g0_rgbd_check, self.point_distance_index, self.point_placement_index,
            self.point_pitch, self.point_height, self.point_offset,
            *self.preflight_checks,
        )
        for widget in schedule_fields:
            widget.setEnabled(not active and not self.run_active)
        self.g0_rgbd_check.setEnabled(False)
        self.safety_check.setEnabled(False)
        for checkbox in self.preflight_checks:
            checkbox.setEnabled(False)
        if (
            active and not self.run_active and task
            and session.data.get("campaign") == "D_BRAKE"
            and task.get("status") == "pending"
        ):
            self.battery_edit.setEnabled(False)
            self.payload_position_edit.setEnabled(False)
        auto_guided = bool(
            self._auto_guided_workflow
            or (
                self._g1_gate_complete
                and self.phase_combo.currentData() == "pilot"
                and self.study_combo.currentData() == "D"
                and self.schedule_campaign_combo.currentData() == "D_STATIC"
            )
        )
        if auto_guided:
            for widget in (
                self.schedule_campaign_combo, self.schedule_distances_edit,
                self.schedule_pitches_edit, self.schedule_speeds_edit,
                self.schedule_payloads_edit, self.schedule_create_button,
                self.schedule_skip_button, self.schedule_retry_button,
                self.schedule_cancel_button, self.start_button, self.stop_button,
                self.motion_button, self.event_combo, self.event_button,
                self.point_button, self.reference_button,
                self.study_combo, self.phase_combo, self.profile_combo,
                self.condition_combo, self.block_spin, self.repeat_spin,
                self.participant_edit, self.operator_edit, self.notes_edit,
                self.speed_target_edit, self.payload_edit, self.floor_edit,
                self.battery_edit, self.robot_firmware_edit, self.payload_position_edit,
                self.point_distance_index, self.point_placement_index,
                self.point_pitch, self.point_height, self.point_offset,
                self.point_g_ref, self.point_pixel_x, self.point_pixel_y,
                self.point_note, self.consent_check, self.reference_check,
            ):
                widget.setVisible(False)
                if hasattr(self, "session_form"):
                    label = self.session_form.labelForField(widget)
                    if label is not None:
                        label.setVisible(False)
                label = self.schedule_form.labelForField(widget)
                if label is not None:
                    label.setVisible(False)
            self.schedule_pause_button.setVisible(active)
            self.reference_box.setVisible(False)
            self.point_box.setVisible(False)
            self.schedule_create_button.setVisible(False)
            self.schedule_skip_button.setVisible(False)
            self.schedule_retry_button.setVisible(False)
            self.schedule_cancel_button.setVisible(False)
            self.start_button.setVisible(False)
            self.stop_button.setVisible(False)
            self.motion_button.setVisible(False)
            self.event_combo.setVisible(False)
            self.event_button.setVisible(False)
            self.point_button.setVisible(False)

    @staticmethod
    def _campaign_start_guidance(campaign):
        if campaign == "D_STATIC":
            return (
                "G1 ĐÃ ĐẠT — bước tiếp theo: G2 / ma trận D TĨNH. Tổng 36 điểm: "
                "4 khoảng cách × 3 góc pitch × 3 lần đặt độc lập; giao diện chia thành 9 lượt, mỗi lượt ghi 4 điểm. "
                "Sau khi đăng ký owner, ứng dụng tự lập phiên và tự bắt đầu từng lượt khi khoảng cách hiển thị ổn định 10 frame. "
                "Làm theo yêu cầu thay đổi vị trí/góc đang hiện; không cần bấm bắt đầu hay ghi từng điểm. "
                "Robot bị khóa trong D tĩnh. Chế độ hiện tại ghi độ ổn định từ camera, không có g_ref độc lập nên không kết luận độ chính xác."
            )
        if campaign == "D_BRAKE":
            return (
                "G1 ĐÃ ĐẠT — ma trận D PHANH gồm 6 lượt: 0,05 và 0,10 m/s, mỗi mức 3 lần, tải thêm 0 kg. "
                "Sau đăng ký owner, đứng cách camera 2,20 ± 0,05 m đủ 10 frame. Mỗi lượt tự mở, MiR bám theo ở trần tốc độ đã đặt, "
                "tự dừng sau 4 giây chuyển động và tự chuyển lượt sau khi /odom xác nhận đứng yên. "
                "Để lặp lại, lùi ra mốc 2,20 m khi giao diện yêu cầu. Tạm dừng bằng nút duy nhất hoặc giơ 3 ngón."
            )
        if campaign == "B_R0":
            return (
                "G1 ĐÃ ĐẠT — ma trận B-R0 có 12 episode: 3 block × 4 điều kiện (che một phần, che kín, decoy trước, không che). "
                "Cần owner, người hỗ trợ/decoy và video tham chiếu theo kế hoạch. Mỗi lượt sẽ hiện riêng hành động và mốc cần đánh dấu. "
                "Nếu hiện chưa có người hỗ trợ hoặc nguồn tham chiếu, để ma trận này chờ; đừng lập phiên chưa thể thực hiện."
            )
        if campaign in BLOCKED_CAMPAIGNS:
            return BLOCKED_CAMPAIGNS[campaign]
        return "G1 đã đạt. Chọn ma trận G2 khả thi rồi bấm “Lập phiên theo kế hoạch”; giao diện sẽ hướng dẫn từng lượt."

    def _next_unfinished_auto_campaign(self):
        completed = set()
        for path in self._session_root().glob("*.json"):
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                continue
            if data.get("state") == "completed":
                completed.add(data.get("campaign"))
        if "D_BRAKE" in completed:
            return "B_R0"
        if "D_STATIC" in completed:
            return "D_BRAKE"
        return "D_STATIC"

    def _handoff_to_g2_if_gates_passed(self):
        if self._g2_handoff_running or self.run_active:
            return False
        if self.research_session and self.research_session.data.get("state") in {"active", "paused"}:
            return False
        if not (
            self._has_verified_phase_run("preflight")
            and self._has_verified_phase_run("g1")
        ):
            return False
        self._g2_handoff_running = True
        self._g1_gate_complete = True
        self._set_combo_data(self.phase_combo, "pilot")
        self._set_combo_data(self.study_combo, "D")
        next_campaign = self._next_unfinished_auto_campaign()
        if next_campaign in {"D_BRAKE", "B_R0"}:
            self._auto_guided_workflow = True
        if self.schedule_campaign_combo.findData(next_campaign) >= 0:
            self._set_combo_data(self.schedule_campaign_combo, next_campaign)
        self._refresh()
        self._g2_handoff_running = False
        return True

    def _collect_info(self):
        study_id = self.study_combo.currentData() or "A"
        study = STUDIES[study_id]
        phase = self.phase_combo.currentData() or "preflight"
        profile_id = self.profile_combo.currentData() or ""
        profile = next((item for item in study["profiles"] if item[0] == profile_id), None)
        condition = self.condition_combo.currentData() or "unspecified"
        return {
            "config_id": "p_tapered",
            "scenario_id": "research_" + study_id,
            "variant": f"{phase}_{profile_id}_{condition}",
            "repeat_id": self.repeat_spin.value(),
            "block_id": self.block_spin.value(),
            "operator_id": self.operator_edit.text().strip(),
            "operator_notes": self.notes_edit.text().strip(),
            "speed_target_mps": self.speed_target_edit.text().strip(),
            "payload_kg": self.payload_edit.text().strip(),
            "payload_position": self.payload_position_edit.text().strip(),
            "robot_firmware": self.robot_firmware_edit.text().strip(),
            "floor_type": self.floor_edit.text().strip(),
            "battery_soc_pct": self.battery_edit.text().strip(),
            "collection_stage": "research_" + phase,
            "data_partition": phase,
            "source": "real" if self.control_mode == "live" else "dry_run",
            "control_mode": self.control_mode,
            "motion_publish_policy": (
                "suppress_all_cmd_vel_while_G0_selected; enable_live_output_after_G1_start_gesture"
                if self.control_mode == "live" else "non_live_mode"
            ),
            "research_study_id": study_id,
            "research_study_title": study["title"],
            "research_phase": phase,
            "research_profile_id": profile_id,
            "research_profile_implemented": bool(profile and profile[2]),
            "research_condition_id": condition,
            "participant_code": self.participant_edit.text().strip(),
            "environment_id": LAB_SETUP["environment_id"],
            "robot_instance_id": LAB_SETUP["robot_instance_id"],
            "fixed_lab_setup": {
                "floor_type": LAB_SETUP["floor_type"],
                "payload_kg": LAB_SETUP["payload_kg"],
                "payload_position": LAB_SETUP["payload_position"],
            },
            "safety_checked": self.safety_check.isChecked(),
            "safety_check_source": "operator_confirmed_fixed_lab_setup",
            "consent_checked": self.consent_check.isChecked(),
            "sync_preflight_checked": self.preflight_checks[1].isChecked(),
            "preflight_checklist": [
                {"label": label, "checked": checkbox.isChecked()}
                for label, checkbox in zip(COMMON_PREFLIGHT, self.preflight_checks)
            ],
            "g0_rgbd_test_requested": phase == "preflight",
            "guided_protocol_id": "G0_auto_v1" if phase == "preflight" else "",
            "g0_external_video_required": False if phase == "preflight" else None,
            "g0_timestamps_auto_recorded": phase == "preflight",
            "reference_ready": self.reference_check.isChecked(),
            "rgbd_capture_required": bool(
                study["rgbd_required"] and phase in {"pilot", "evaluation"}
                or phase == "preflight"
            ),
            "motion_inhibited_by_protocol": phase != "g1",
            "run_timing_policy": dict(RUN_TIMING_POLICIES.get(phase, {})),
            "profile_label": profile[1] if profile else "",
            "auto_sequence": False,
        }

    def _start_run(self):
        if not self.start_button.isEnabled():
            return
        info = self._collect_info()
        if not info["operator_id"]:
            info["operator_id"] = LAB_SETUP["operator_id"]
        if (info["research_study_id"] == "D"
                and info["research_profile_id"] == "D_BRAKE"
                and info["research_phase"] in {"pilot", "g1"}):
            try:
                speed = float(info["speed_target_mps"])
                payload = float(info["payload_kg"])
                numeric_ok = (
                    math.isfinite(speed)
                    and 0.04 <= speed <= (0.10 if info["research_phase"] == "g1" else 0.35)
                    and math.isfinite(payload) and payload >= 0
                )
            except (TypeError, ValueError):
                numeric_ok = False
            if (
                not numeric_ok or not info["floor_type"]
                or not info["robot_firmware"].strip()
                or not info["payload_position"].strip()
            ):
                QMessageBox.warning(
                    self, "Thiếu điều kiện phanh",
                    "Nhập giới hạn tốc độ trong [0.04, 0.10] m/s cho G1 hoặc [0.04, 0.35] cho pilot; "
                    "tải thêm 0 kg và sàn lab cố định được ứng dụng tự ghi. Pin/firmware không có telemetry "
                    "sẽ được đánh dấu unknown.",
                )
                return
            info["trial_speed_cap_mps"] = float(info["speed_target_mps"])
        scheduled_task = None
        if self.research_session and self.research_session.data.get("state") == "active":
            scheduled_task = self.research_session.current_task()
            if scheduled_task and scheduled_task.get("status") == "pending":
                session_data = self.research_session.data
                info.update({
                    "auto_sequence": True,
                    "research_session_managed": True,
                    "research_session_id": session_data["session_id"],
                    "research_campaign": session_data["campaign"],
                    "research_task_id": scheduled_task["task_id"],
                    "auto_task_id": scheduled_task["task_id"],
                    "research_task_index": scheduled_task["sequence_index"],
                    "research_task_count": len(session_data["tasks"]),
                    "research_task_retry_of": scheduled_task.get("retry_of", ""),
                    "research_task_spec": dict(scheduled_task),
                    "research_session_snapshot_sha256": snapshot_digest(
                        session_data.get("software_snapshot", {})
                    ),
                })
                if session_data["campaign"] == "B_R0":
                    info["participant_code"] = session_data.get("settings", {}).get("participant_code", "")
                if scheduled_task.get("speed_cap_mps") is not None:
                    info["speed_target_mps"] = str(scheduled_task["speed_target_mps"])
                    info["trial_speed_cap_mps"] = float(scheduled_task["speed_cap_mps"])
                if session_data["campaign"] == "D_STATIC":
                    info["research_task_spec"].update({
                        "planned_distances_m": scheduled_task["planned_distances_m"],
                        "point_order": scheduled_task["point_order"],
                        "distance_capture_mode": session_data.get("settings", {}).get(
                            "distance_capture_mode", "independent_geometry_reference"
                        ),
                        "independent_reference_available": session_data.get("settings", {}).get(
                            "independent_reference_available", True
                        ),
                        "camera_height_m": session_data.get("settings", {}).get("camera_height_m", ""),
                        "front_offset_m": session_data.get("settings", {}).get("front_offset_m", ""),
                        "geometry_values_source": session_data.get("settings", {}).get(
                            "geometry_values_source", "measured"
                        ),
                    })
                elif session_data["campaign"] == "D_BRAKE":
                    info["research_task_spec"].update({
                        "distance_capture_mode": session_data.get("settings", {}).get(
                            "distance_capture_mode", "independent_video_and_odometry"
                        ),
                        "automatic_motion_start": bool(
                            session_data.get("settings", {}).get("automatic_motion_start", False)
                        ),
                        "automatic_stop_after_moving_s": session_data.get("settings", {}).get(
                            "automatic_stop_after_moving_s", ""
                        ),
                        "independent_reference_available": session_data.get("settings", {}).get(
                            "independent_reference_available", True
                        ),
                    })
                self.research_session.mark_started(scheduled_task["task_id"])
                self.current_schedule_trial = scheduled_task
                self._update_scheduled_point_prompt()
            else:
                QMessageBox.warning(
                    self, "Phiên chưa sẵn sàng",
                    "Lượt hiện tại đang bị chặn hoặc phiên đang tạm dừng. Thử lại/bỏ qua lượt lỗi hoặc tiếp tục phiên trước.",
                )
                return
        self.run_active = True
        self.run_started_at = time.time()
        self._research_run_started_monotonic = time.monotonic()
        if info["research_phase"] == "preflight":
            self._g0_auto_events.clear()
            self._g0_target_seen = False
            self._g0_loss_frames = 0
            self._g0_frame_count = 0
            self._g0_start_gesture_frames = 0
            self._g0_start_monotonic = time.monotonic()
            self._g0_stop_queued = False
            self._g0_run_completed = False
            self._g0_last_prompt = ""
            self._g0_last_gesture_command = None
            self._g0_gesture_baseline_set = False
            self.current_task = dict(info)
        else:
            self._g0_start_monotonic = None
            if info["research_phase"] == "g1":
                self._g1_last_gesture_command = None
                self._g1_stop_event_logged = False
                self._g1_start_gesture_frames = 0
                self._g1_start_rearm_required = True
                self._g1_run_started_monotonic = time.monotonic()
                self._g1_last_moving_sample_monotonic = None
                self._g1_moving_duration_s = 0.0
                self._g1_moving_odom_samples = 0
                self._g1_frame_count = 0
                self._g1_auto_stop_queued = False
                self._g1_auto_timeout = False
            elif self._auto_brake_only and info["research_phase"] == "pilot":
                self._auto_brake_moving_duration_s = 0.0
                self._auto_brake_last_moving_sample = None
                self._auto_brake_stop_requested = False
                self._auto_brake_pre_stop_speed_mps = None
                self._auto_brake_start_logged = False
            self._research_stop_event_seen = False
            self._auto_stop_waiting_for_rest = False
            self._auto_timeout_reason = ""
            self._b_target_loss_seen = False
            self._b_reacquisition_complete_at = None
            self._b_reacquisition_source = ""
            self._b_owner_was_present = False
            self._b_no_occlusion_target_frames = 0
            self._b_no_occlusion_start_at = (
                time.monotonic()
                if info["research_study_id"] == "B"
                and info["research_phase"] == "pilot"
                and info["research_profile_id"] == "R0"
                and info["research_condition_id"] == "no_occlusion"
                else None
            )
        self.current_task = dict(info)
        self.current_phase_id = "run_started"
        self.status_label.setText(
            "Đang ghi G0 — làm theo hướng dẫn; thao tác và mốc thời gian được nhận diện tự động."
            if info["research_phase"] == "preflight"
            else "Đang ghi G1 — tự dừng sau khi đủ thời lượng và mẫu chuyển động."
            if info["research_phase"] == "g1"
            else "Đang ghi lượt — làm theo hướng dẫn, đánh dấu các mốc sự kiện."
        )
        self.event_button.setEnabled(info["research_phase"] != "preflight")
        self.stop_button.setEnabled(True)
        self.start_button.setEnabled(False)
        self.timer.start(500)
        self.motion_button.blockSignals(True)
        self.motion_button.setChecked(False)
        self.motion_button.blockSignals(False)
        auto_start_motion = bool(
            info["research_phase"] == "g1"
            or (self._auto_brake_only and info["research_phase"] == "pilot")
        )
        info["g1_auto_start"] = auto_start_motion
        info["auto_brake_follow"] = bool(self._auto_brake_only and info["research_phase"] == "pilot")
        info["motion_inhibited_by_protocol"] = not auto_start_motion
        self.current_task = dict(info)
        self.motion_inhibit_requested.emit(not auto_start_motion)
        self._geometry_pixel_selected = False
        self._update_guided_prompt()
        self.run_start_requested.emit(info)
        if self.run_active:
            self._set_run_controls(False)
        else:
            self._set_run_controls(True)
        self._refresh()

    def _stop_run(self):
        if not self.run_active:
            return
        info = self._collect_info()
        self.run_active = False
        self.timer.stop()
        self.current_phase_id = "scenario_end"
        self.motion_button.blockSignals(True)
        self.motion_button.setChecked(False)
        self.motion_button.blockSignals(False)
        self.motion_inhibit_requested.emit(True)
        info = dict(self.current_task or self._collect_info())
        self.status_label.setText("Đang đóng tệp log và kiểm tra lượt…")
        self.run_stop_requested.emit(info)
        self.event_button.setEnabled(False)
        self.stop_button.setEnabled(False)
        self._set_run_controls(True)
        self._refresh()

    def _toggle_motion(self, unlocked):
        if not self.run_active:
            self.motion_button.setChecked(False)
            return
        study_id = self.study_combo.currentData() or "A"
        profile_id = self.profile_combo.currentData() or ""
        live = self.control_mode == "live"
        is_supported = profile_id in {"R0", "D_BRAKE", "S0"}
        if unlocked and (not live or not is_supported or not self.safety_check.isChecked()):
            QMessageBox.warning(
                self, "Chưa cho phép chuyển động",
                "Chỉ mở khóa sau khi G0/G1 đạt, chế độ live sẵn sàng và quy trình dừng vật lý đã được xác nhận.",
            )
            self.motion_button.setChecked(False)
            return
        self.motion_inhibit_requested.emit(not unlocked)
        self.current_phase_id = "motion_released" if unlocked else "motion_locked"
        self.event_requested.emit(
            "motion_released" if unlocked else "motion_locked",
            self._collect_info(),
        )
        self.motion_button.setText(
            "Khóa chuyển động và gửi lệnh 0" if unlocked
            else "Mở khóa chuyển động trong lượt"
        )

    def _mark_event(self):
        if not self.run_active:
            return
        event_id = self.event_combo.currentData()
        if (
            event_id == "occlusion_end"
            and self.study_combo.currentData() == "B"
            and self.phase_combo.currentData() == "pilot"
            and self.profile_combo.currentData() == "R0"
            and self.condition_combo.currentData() == "partial_occlusion"
        ):
            self._b_reacquisition_complete_at = time.monotonic()
            self._b_reacquisition_source = "operator_occlusion_end"
        if event_id == "stop_command":
            self._research_stop_event_seen = True
            self._g1_stop_event_logged = True
            self._auto_stop_waiting_for_rest = self.control_mode == "live"
        self.current_phase_id = event_id or ""
        self.event_requested.emit(event_id, self._collect_info())
        self.status_label.setText(f"Đã đánh dấu mốc: {self.event_combo.currentText()}")

    def _record_reference(self):
        if not self.run_active or self.gap_spin.value() <= 0:
            return
        if (self.reference_uncertainty.value() <= 0
                or not self.reference_datum.text().strip()):
            QMessageBox.warning(
                self, "Thiếu mô tả tham chiếu",
                "Nhập datum và độ bất định (>0) của phép đo ngoài trước khi ghi mẫu.",
            )
            return
        info = self._collect_info()
        info.update({
            "ground_truth_source": self.reference_method.currentData(),
            "ground_truth_definition": self.reference_datum.text().strip(),
            "ground_truth_note": "Mẫu gap tham chiếu độc lập; xem datum/phương pháp trong manifest.",
            "reference_uncertainty_m": self.reference_uncertainty.value(),
        })
        self.ground_truth_requested.emit(self.gap_spin.value(), info)
        self.status_label.setText(f"Đã ghi g_ref = {self.gap_spin.value():.3f} m")

    def _pixel_pair_widget(self):
        widget = QWidget()
        layout = QHBoxLayout(widget)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(QLabel("x"))
        layout.addWidget(self.point_pixel_x)
        layout.addWidget(QLabel("y"))
        layout.addWidget(self.point_pixel_y)
        return widget

    def _record_geometry_point(self):
        if not self.run_active:
            return
        if not self._geometry_pixel_selected:
            QMessageBox.warning(
                self, "Chưa chọn pixel",
                "Với mỗi điểm, hãy bấm lại vào đúng điểm đánh dấu trên ảnh camera để "
                "liên kết pixel với frame hiện tại.",
            )
            return
        if (self.point_g_ref.value() <= 0 or self.point_height.value() <= 0
                or self.point_offset.value() <= 0
                or self.reference_uncertainty.value() <= 0):
            QMessageBox.warning(
                self, "Thiếu số đo hình học",
                "Nhập g_ref độc lập, độ bất định (>0), chiều cao tâm camera và offset L đã đo. Không dùng 0 làm mẫu thay thế.",
            )
            return
        info = self._collect_info()
        info.update({
            "measurement_type": "geometry_point",
            "distance_index": self.point_distance_index.value(),
            "placement_index": self.point_placement_index.value(),
            "partition": (
                "held_out_test" if self.point_placement_index.value() == 3
                else "calibration"
            ),
            "g_ref_m": self.point_g_ref.value(),
            "planned_distance_m": "",
            "pitch_deg": self.point_pitch.value(),
            "camera_height_m": self.point_height.value(),
            "front_offset_m": self.point_offset.value(),
            "pixel_x": self.point_pixel_x.value(),
            "pixel_y": self.point_pixel_y.value(),
            "method": "deprojected_from_realsense_bag",
            "quality": "operator_recorded",
            "uncertainty_m": self.reference_uncertainty.value(),
            "note": self.point_note.text().strip(),
        })
        session = self.research_session
        task = self.current_schedule_trial
        if session and task and session.data.get("campaign") == "D_STATIC":
            distance_key = str(self.point_distance_index.value())
            planned = task.get("planned_distances_m", {}).get(distance_key)
            if planned is None:
                QMessageBox.warning(self, "Sai điểm trong ma trận", "Khoảng cách đang chọn không thuộc lượt hiện tại.")
                return
            info["planned_distance_m"] = float(planned)
            info["note"] = (info["note"] + f"; khoảng cách danh định={float(planned):.3f} m").strip("; ")
        self.study_measurement_requested.emit(info)
        self._geometry_pixel_selected = False
        self.point_pixel_x.setValue(0)
        self.point_pixel_y.setValue(0)
        self.point_g_ref.setValue(0.0)
        if session and task and session.data.get("campaign") == "D_STATIC":
            cursor = int(task.get("point_cursor", 0)) + 1
            session.update_point_cursor(task["task_id"], cursor)
            self.current_schedule_trial = session.current_task()
            self._update_scheduled_point_prompt()
            self.status_label.setText(f"Đã lưu điểm {cursor}/4 vào study_measurements.csv")
            required_points = int(
                task.get(
                    "required_measurements",
                    RUN_TIMING_POLICIES["pilot"]["d_static_required_points_per_trial"],
                )
            )
            if cursor >= required_points:
                self._queue_research_stop(
                    f"Đã ghi đủ {required_points} điểm của lượt D tĩnh; tự đóng để kiểm tra và chuyển ma trận."
                )
        else:
            self.status_label.setText("Đã ghi một điểm hình học vào study_measurements.csv")

    def set_geometry_pixel_from_preview(self, x, y):
        """Use a camera-preview click to select the D static target pixel."""
        if not self.run_active:
            return False
        if (self.phase_combo.currentData() != "pilot"
                or self.study_combo.currentData() != "D"
                or self.condition_combo.currentData() != "static_geometry"):
            return False
        self.point_pixel_x.setValue(int(x))
        self.point_pixel_y.setValue(int(y))
        self._geometry_pixel_selected = True
        self.status_label.setText(
            f"Đã chọn pixel ảnh gốc ({int(x)}, {int(y)}); nhập g_ref ngoài rồi ghi điểm."
        )
        return True

    def _update_elapsed(self):
        if self._closing or self.run_started_at is None:
            return
        elapsed = max(0, int(time.time() - self.run_started_at))
        self.elapsed_label.setText(f"Thời gian: {elapsed // 60:02d}:{elapsed % 60:02d}")
        if not self.run_active:
            return
        self._update_guided_prompt()

        phase = self.phase_combo.currentData()
        study_id = self.study_combo.currentData() or "A"
        profile_id = self.profile_combo.currentData() or ""
        condition_id = self.condition_combo.currentData() or ""
        policy = RUN_TIMING_POLICIES.get(phase, {})
        maximum_s = float(policy.get("maximum_duration_s", 120.0))
        if phase == "pilot":
            campaign_key = (
                "D_STATIC" if study_id == "D" and condition_id == "static_geometry"
                else "D_BRAKE" if study_id == "D" and profile_id == "D_BRAKE"
                else "B_R0" if study_id == "B" and profile_id == "R0"
                else ""
            )
            maximum_s = float(
                policy.get("study_maximum_duration_s", {}).get(campaign_key, maximum_s)
            )

            if (
                study_id == "B" and profile_id == "R0"
                and self._b_reacquisition_complete_at is not None
                and time.monotonic() - self._b_reacquisition_complete_at
                >= float(policy.get("post_reacquisition_s", 3.0))
                and not self._auto_stop_waiting_for_rest
            ):
                self._queue_research_stop(
                    "Đã ghi nhận owner xuất hiện lại và ổn định đủ frame; tự kết thúc pilot B."
                )
                return
            if (
                study_id == "B" and profile_id == "R0"
                and condition_id == "no_occlusion"
                and self._b_no_occlusion_start_at is not None
                and time.monotonic() - self._b_no_occlusion_start_at
                >= float(policy.get("no_occlusion_duration_s", 15.0))
                and self._b_no_occlusion_target_frames
                >= int(policy.get("minimum_no_occlusion_target_frames", 100))
                and not self._auto_stop_waiting_for_rest
            ):
                self._queue_research_stop(
                    "Đã ghi đủ 15 giây và ít nhất 100 frame đối chứng không che."
                )
                return

        if phase == "g1":
            g1_policy = RUN_TIMING_POLICIES["g1"]
            if (
                self._g1_moving_duration_s >= float(g1_policy["moving_duration_s"])
                and self._g1_frame_count >= int(g1_policy["minimum_frames"])
                and self._g1_moving_odom_samples
                >= int(g1_policy["minimum_moving_odom_samples"])
                and not self._g1_auto_stop_queued
            ):
                self._g1_auto_stop_queued = True
                self._queue_research_stop(
                    "G1 đã đủ 4 giây chuyển động, frame và mẫu /odom."
                )
                return

        g0_timeout_already_queued = phase == "preflight" and self._g0_stop_queued
        if (
            elapsed >= maximum_s
            and not self._auto_stop_waiting_for_rest
            and not g0_timeout_already_queued
        ):
            reason = f"Hết thời lượng tối đa {maximum_s:g} giây; lượt được lưu nhưng không tự đánh dấu đạt."
            if self.current_task is not None:
                self.current_task["auto_timeout"] = True
                self.current_task["auto_timeout_reason"] = reason
            if phase == "preflight":
                self._g0_stop_queued = True
                self._g0_run_completed = False
                info = dict(self.current_task or self._collect_info())
                info.update({"auto_event": True, "event_capture_source": "phase_time_limit"})
                self.event_requested.emit("g0_timeout", info)
                self.motion_inhibit_requested.emit(True)
                self.status_label.setText(reason + " Đang đóng G0.")
                QTimer.singleShot(0, self._stop_run)
            else:
                self._queue_research_stop(
                    reason,
                    event_source="phase_time_limit",
                    timeout=True,
                )

    def set_run_directory(self, run_dir):
        self.run_dir_label.setText(f"Thư mục dữ liệu: {run_dir}")
        session = self.research_session
        task = session.current_task() if session else None
        if session and task and task.get("status") == "running":
            session.attach_run(task["task_id"], run_dir=str(run_dir))

    def set_run_quality(self, quality):
        self.current_run_quality = quality

    @staticmethod
    def _hash_file(path):
        digest = hashlib.sha256()
        with path.open("rb") as handle:
            for chunk in iter(lambda: handle.read(1024 * 1024), b""):
                digest.update(chunk)
        return digest.hexdigest()

    def _compute_current_software_snapshot(self):
        project_root = Path(__file__).resolve().parents[1]
        source_hashes = {}
        for relative_path in SOURCE_VERSION_PATHS:
            path = project_root / relative_path
            if path.is_file():
                source_hashes[relative_path] = self._hash_file(path)
        weights_path = project_root / "assets/models/yolo11s.pt"
        weights_hash = self._hash_file(weights_path) if weights_path.is_file() else ""
        return {
            "source_sha256": source_hashes,
            "source_snapshot_complete": set(source_hashes) == set(SOURCE_VERSION_PATHS),
            "yolo_weights_sha256": weights_hash,
        }

    def _matches_current_software(self, metadata):
        recorded = metadata.get("software_snapshot") or {}
        recorded_sources = recorded.get("source_sha256") or {}
        current_sources = self._software_snapshot["source_sha256"]
        if not self._software_snapshot["source_snapshot_complete"] or not recorded_sources:
            return False
        if recorded_sources != current_sources:
            compatible_prior_hashes = {
                "src/research_ui.py": GUIDANCE_ONLY_COMPATIBLE_UI_HASHES,
                "src/main.py": GUIDANCE_ONLY_COMPATIBLE_MAIN_HASHES,
                # Only adds a read-only mount for the existing model cache;
                # this does not change the experiment protocol or controller.
                "docker-compose.yml": COMPATIBLE_INSIGHTFACE_CACHE_COMPOSE_HASHES,
            }
            compatible_guidance_snapshot = set(recorded_sources) == set(current_sources)
            for key, current_hash in current_sources.items():
                recorded_hash = recorded_sources.get(key, "")
                if recorded_hash == current_hash:
                    continue
                if recorded_hash not in compatible_prior_hashes.get(key, set()):
                    compatible_guidance_snapshot = False
                    break
            if not compatible_guidance_snapshot:
                return False
        current_weights = self._software_snapshot["yolo_weights_sha256"]
        return bool(current_weights and recorded.get("yolo_weights_sha256") == current_weights)

    @staticmethod
    def _event_names(run_dir):
        path = run_dir / "events.csv"
        try:
            with path.open(newline="", encoding="utf-8") as handle:
                return [row.get("event", "") for row in csv.DictReader(handle)]
        except (OSError, csv.Error):
            return []

    @staticmethod
    def _has_measured_translation(run_dir):
        path = run_dir / "odometry.csv"
        try:
            with path.open(newline="", encoding="utf-8") as handle:
                return any(
                    abs(float(row.get("linear_x_mps") or 0.0)) > 0.03
                    for row in csv.DictReader(handle)
                )
        except (OSError, csv.Error, TypeError, ValueError):
            return False

    @classmethod
    def _commands_within_speed_cap(cls, run_dir, cap_mps):
        try:
            cap_mps = float(cap_mps)
            if not math.isfinite(cap_mps) or cap_mps <= 0:
                return False
            rows = cls._read_csv_rows(Path(run_dir) / "commands.csv")
            if not rows:
                return False
            values = [float(row.get("linear_x_mps") or 0.0) for row in rows]
            return all(math.isfinite(value) and abs(value) <= cap_mps + 1e-6 for value in values)
        except (TypeError, ValueError):
            return False

    @classmethod
    def _has_published_linear_motion(cls, run_dir):
        rows = cls._read_csv_rows(Path(run_dir) / "commands.csv")
        for row in rows:
            published = row.get("published", "").strip().lower() in {"1", "true", "yes"}
            try:
                speed = float(row.get("linear_x_mps") or 0.0)
            except (TypeError, ValueError):
                continue
            if published and math.isfinite(speed) and abs(speed) > 0.03:
                return True
        return False

    @staticmethod
    def _commands_were_suppressed(run_dir):
        path = run_dir / "commands.csv"
        try:
            with path.open(newline="", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            return bool(rows) and all(
                row.get("published", "").strip().lower() in {"0", "false", "no"}
                for row in rows
            )
        except (OSError, csv.Error):
            return False

    @classmethod
    def _has_frame_command_links(cls, run_dir):
        frames = cls._read_csv_rows(run_dir / "frames.csv")
        commands = cls._read_csv_rows(run_dir / "commands.csv")
        frame_ids = {str(row.get("frame_idx", "")) for row in frames if row.get("frame_idx", "") != ""}
        return bool(frame_ids) and any(
            str(row.get("frame_idx", "")) in frame_ids
            and row.get("source_frame_id", "") != ""
            for row in commands
        )

    def _has_verified_phase_run(self, phase):
        root = Path(os.environ.get("EXPERIMENT_LOG_ROOT", "/app/experiments/logs")) / "four_studies"
        if not root.is_dir():
            return False
        for run_dir in root.iterdir():
            metadata_path = run_dir / "run_metadata.json"
            if not run_dir.is_dir() or not metadata_path.is_file():
                continue
            try:
                metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                continue
            if (
                metadata.get("research_phase") != phase
                or metadata.get("status") != "scenario_completed"
                or not self._matches_current_software(metadata)
            ):
                continue
            counts = metadata.get("counts") or {}
            events = self._event_names(run_dir)
            try:
                duration_s = float(metadata.get("duration_s", 0.0) or 0.0)
            except (TypeError, ValueError):
                duration_s = 0.0
            if phase == "preflight":
                recording = metadata.get("rgbd_recording", {}) or {}
                frame_rows = self._read_csv_rows(run_dir / "frames.csv")
                has_stop_gesture = any(row.get("gesture_command") == "stop" for row in frame_rows)
                has_follow_gesture = any(row.get("gesture_command") == "follow" for row in frame_rows)
                if (
                    metadata.get("control_mode") == "live"
                    and duration_s >= 30.0
                    and counts.get("frames", 0) > 0
                    and counts.get("commands", 0) > 0
                    and counts.get("odometry", 0) > 0
                    and counts.get("stage_timing_rows", 0) > 0
                    and all(name in events for name in (
                        "g0_gesture_stop", "g0_gesture_follow",
                        "g0_target_loss", "g0_target_reacquired",
                    ))
                    and metadata.get("rgbd_capture_active_at_start")
                    and recording.get("reopened_ok") is True
                    and self._has_frame_command_links(run_dir)
                    and has_stop_gesture
                    and has_follow_gesture
                    and int((metadata.get("counts", {}) or {}).get("target_loss_events", 0) or 0) > 0
                    and int((metadata.get("counts", {}) or {}).get("target_reacquisition_events", 0) or 0) > 0
                    and self._commands_were_suppressed(run_dir)
                ):
                    return True
            elif phase == "g1":
                try:
                    g1_cap = float(metadata.get("speed_cap_applied_mps"))
                except (TypeError, ValueError):
                    g1_cap = math.inf
                if (
                    metadata.get("research_study_id") == "D"
                    and metadata.get("research_profile_id") == "D_BRAKE"
                    and metadata.get("control_mode") == "live"
                    and metadata.get("safety_checked")
                    and math.isfinite(g1_cap) and 0 < g1_cap <= 0.10
                    and counts.get("frames", 0) > 0
                    and counts.get("commands", 0) > 0
                    and counts.get("odometry", 0) > 0
                    and "stop_command" in events
                    and "robot_rest" in events
                    and self._commands_within_speed_cap(run_dir, g1_cap)
                    and self._has_published_linear_motion(run_dir)
                    and self._has_measured_translation(run_dir)
                ):
                    return True
        return False

    def fail_current_run_start(self, message, run_dir=None):
        self.run_active = False
        self.timer.stop()
        self._set_run_controls(True)
        self.status_label.setText(message)
        session = self.research_session
        task = session.current_task() if session else None
        if session and task and task.get("status") == "running":
            if run_dir:
                session.mark_finalized(task["task_id"], str(run_dir), {
                    "passed": False,
                    "issues": [str(message)],
                    "run_dir": str(run_dir),
                })
            else:
                session.mark_start_failed(task["task_id"], message)
            self.current_task = None
            self._loaded_schedule_task_id = ""
            self._prepare_next_schedule_task()
        self.stop_button.setEnabled(False)
        self.event_button.setEnabled(False)
        self.motion_inhibit_requested.emit(True)
        self._refresh()

    def _set_run_controls(self, enabled):
        for widget in (
            self.study_combo, self.phase_combo, self.profile_combo,
            self.condition_combo, self.block_spin, self.repeat_spin,
            self.participant_edit, self.operator_edit, self.notes_edit,
            self.speed_target_edit, self.payload_edit, self.floor_edit,
            self.battery_edit, self.robot_firmware_edit, self.payload_position_edit,
            self.g0_rgbd_check,
            self.consent_check, self.reference_check, self.safety_check,
            self.point_distance_index, self.point_placement_index,
            self.point_pitch, self.point_height, self.point_offset,
            *self.preflight_checks,
        ):
            widget.setEnabled(enabled)
        self.safety_check.setEnabled(False)
        for checkbox in self.preflight_checks:
            checkbox.setEnabled(False)

    def refresh_progress(self):
        self._refresh()

    def _update_storage_label(self):
        storage_root = os.environ.get("EXPERIMENT_LOG_ROOT", "/app/experiments/logs")
        try:
            free_gib = shutil.disk_usage(storage_root).free / (1024 ** 3)
            self.storage_label.setText(
                f"Dung lượng còn trống: {free_gib:.1f} GiB. "
                "Ứng dụng tự kiểm tra; G0 tạm dừng nếu còn dưới 2 GiB."
            )
        except OSError:
            self.storage_label.setText(
                "Chưa đọc được dung lượng thư mục log; kiểm tra ổ đĩa trước khi ghi bag."
            )

    def _update_progress(self, study_id):
        root = Path(os.environ.get("EXPERIMENT_LOG_ROOT", "/app/experiments/logs")) / "four_studies"
        counts = {}
        statuses = {}
        measurements = 0
        if root.is_dir():
            for run_dir in root.iterdir():
                metadata_path = run_dir / "run_metadata.json"
                if not run_dir.is_dir() or not metadata_path.is_file():
                    continue
                try:
                    metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
                except (OSError, json.JSONDecodeError):
                    continue
                if metadata.get("research_study_id") != study_id:
                    continue
                key = (
                    metadata.get("research_phase", "?"),
                    metadata.get("research_profile_id", "?"),
                )
                counts[key] = counts.get(key, 0) + 1
                status = metadata.get("status", "đang ghi")
                statuses[status] = statuses.get(status, 0) + 1
                measurements += int(
                    metadata.get("counts", {}).get("study_measurement_rows", 0) or 0
                )
        if not counts:
            self.progress_label.setText("Tiến độ nghiên cứu này: chưa có lượt mới.")
            return
        detail = "; ".join(
            f"{phase}/{profile}: {count} lượt"
            for (phase, profile), count in sorted(counts.items())
        )
        status_detail = ", ".join(
            f"{status}: {count}" for status, count in sorted(statuses.items())
        )
        self.progress_label.setText(
            f"Tiến độ (mọi lần thử đều được giữ): {detail}. Trạng thái: {status_detail}. "
            f"Điểm đo bổ sung: {measurements}."
        )

    def update_operator_state(self, target_selected=False, follow_enabled=False, target_distance_m=None):
        was_registered = self._g0_owner_registered
        self._g0_owner_registered = bool(target_selected)
        if (
            self.run_active
            and self.study_combo.currentData() == "B"
            and self.phase_combo.currentData() == "pilot"
            and self.profile_combo.currentData() == "R0"
        ):
            if target_selected:
                self._b_owner_was_present = True
                if self.condition_combo.currentData() == "no_occlusion":
                    # Keep the control condition's owner-visible frames as its
                    # sufficiency count; it completes after the configured window.
                    self._b_no_occlusion_target_frames += 1
            elif self._b_owner_was_present:
                self._b_target_loss_seen = True
        distance = "--" if target_distance_m is None else f"{target_distance_m:.2f} m"
        self.operator_state_label.setText(
            f"Tracking: {'có owner' if target_selected else 'chưa có owner'}; "
            f"Follow: {'bật' if follow_enabled else 'tắt'}; depth camera: {distance}"
        )
        if (
            was_registered != self._g0_owner_registered
            and not self.run_active
            and self.phase_combo.currentData() in {"preflight", "g1"}
        ):
            self._refresh()
        if (
            target_selected and not self.run_active
            and self.phase_combo.currentData() == "pilot"
            and self.study_combo.currentData() == "D"
            and self._g1_gate_complete
        ):
            if self.schedule_campaign_combo.currentData() == "D_BRAKE":
                self._ensure_auto_d_brake_session()
            else:
                self._ensure_auto_d_static_session()
        self._observe_auto_distance(target_selected, target_distance_m)
        self._observe_auto_brake_start(target_selected, target_distance_m)

    def update_controller_safety_state(self, is_tracking=False, loss_latched=False, stable_frames=0):
        self.controller_state_label.setText(
            f"Latch mất dấu: {'đang khóa' if loss_latched else 'không'}; "
            f"số frame ổn định: {stable_frames}; tracking: {'có' if is_tracking else 'không'}"
        )
        if (
            self.run_active
            and self.study_combo.currentData() == "B"
            and self.phase_combo.currentData() == "pilot"
            and self.profile_combo.currentData() == "R0"
            and self._b_target_loss_seen
            and stable_frames
            >= RUN_TIMING_POLICIES["pilot"]["minimum_reacquisition_stable_frames"]
            and self._b_reacquisition_complete_at is None
        ):
            self._b_reacquisition_complete_at = time.monotonic()
            self._b_reacquisition_source = "stable_owner_after_loss"

    def shutdown_timers(self):
        self._closing = True
        self.timer.stop()
