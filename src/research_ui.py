Warning: truncated output (original token count: 29372)
Total output lines: 2234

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

from research_protocol import COMMON_PREFLIGHT, LAB_SETUP, SOURCE_VERSION_PATHS, STUDIES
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
    automatic_odom_event = pyqtSignal(str)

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
        self._g1_last_gesture_command = None
        self._g1_stop_event_logged = False
        self.automatic_odom_event.connect(self._handle_automatic_odom_event)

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
        self.schedule_distances_edit.setPlaceholderText("4 khoảng cách m, ví dụ: 0.8, 1.2, 1.6, 2.0")
        self.schedule_pitches_edit = QLineEdit()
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
        self.schedule_box = QGroupBox("Bộ thu tự động theo kế hoạch — lưu tiến độ, không tự chạy robot")
        schedule_layout = QVBoxLayout(self.schedule_box)
        schedule_layout.addLayout(schedule_form)
        schedule_layout.addWidget(QLabel(
            "Chỉ tạo lịch cho profile đã có. D phanh dùng các mức tốc độ làm trần lệnh trong lượt; "
            "robot vẫn cần người vận hành mở khóa riêng ở từng lượt. A0, C và so sánh B R0/R1/R2 "
            "đang khóa tới khi đủ thuật toán theo kế hoạch."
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

    def _prepare_next_schedule_task(self):
        session = self.research_session
        if not session:
            self._refresh_schedule_controls()
            return
        task = session.current_task()
        if task is None:
            if session.finish_if_done():
                self.current_schedule_trial = None
                self.schedule_trial_label.setText("Đã hoàn tất mọi lượt trong phiên. Tiến độ và file lịch đã được lưu.")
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
                self.point_placement_index.setVa…11372 tokens truncated…data.get("state") in {"active", "paused"}:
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
        self._update_g0_prompt()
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
        self.schedule_campaign_combo.setEnabled(not active and not self.run_active)
        self.schedule_distances_edit.setEnabled(not active and not self.run_active)
        self.schedule_pitches_edit.setEnabled(not active and not self.run_active)
        self.schedule_speeds_edit.setEnabled(not active and not self.run_active)
        self.schedule_payloads_edit.setEnabled(not active and not self.run_active)
        self.schedule_create_button.setEnabled(
            not active and not self.run_active
            and self.schedule_campaign_combo.currentData() not in BLOCKED_CAMPAIGNS
        )
        self.schedule_pause_button.setEnabled(active and not self.run_active and bool(task))
        self.schedule_pause_button.setText("Tiếp tục phiên" if state == "paused" else "Tạm dừng phiên")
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
            "motion_inhibited_by_protocol": True,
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
        if info["research_phase"] == "preflight":
            self._g0_auto_events.clear()
            self._g0_target_seen = False
            self._g0_loss_frames = 0
            self._g0_start_monotonic = time.monotonic()
            self._g0_stop_queued = False
            self._g0_run_completed = False
            self._g0_last_prompt = ""
            self._g0_last_gesture_command = None
            self._g0_gesture_baseline_set = False
        else:
            self._g0_start_monotonic = None
            if info["research_phase"] == "g1":
                self._g1_last_gesture_command = None
                self._g1_stop_event_logged = False
        self.current_task = dict(info)
        self.current_phase_id = "run_started"
        self.status_label.setText(
            "Đang ghi G0 — làm theo hướng dẫn; thao tác và mốc thời gian được nhận diện tự động."
            if info["research_phase"] == "preflight"
            else "Đang ghi G1 — cử chỉ DỪNG và trạng thái /odom được ghi tự động."
            if info["research_phase"] == "g1"
            else "Đang ghi lượt — làm theo hướng dẫn, đánh dấu các mốc sự kiện."
        )
        self.event_button.setEnabled(info["research_phase"] != "preflight")
        self.stop_button.setEnabled(True)
        self.start_button.setEnabled(False)
        self.timer.start(500)
        self.motion_button.setChecked(False)
        self.motion_inhibit_requested.emit(True)
        self._geometry_pixel_selected = False
        self._update_g0_prompt()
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
        if (
            not self._software_snapshot["source_snapshot_complete"]
            or not recorded_sources
            or recorded_sources != current_sources
        ):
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
                    metadata.get("control_mode") == "dry_run"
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

    def update_controller_safety_state(self, is_tracking=False, loss_latched=False, stable_frames=0):
        self.controller_state_label.setText(
            f"Latch mất dấu: {'đang khóa' if loss_latched else 'không'}; "
            f"số frame ổn định: {stable_frames}; tracking: {'có' if is_tracking else 'không'}"
        )

    def shutdown_timers(self):
        self._closing = True
        self.timer.stop()
