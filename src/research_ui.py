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
        for edit in (
            self.speed_target_edit, self.payload_edit,
            self.floor_edit, self.battery_edit,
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
            "G0: ghi một bag RGB-D ngắn để kiểm tra file/dung lượng (tùy chọn)"
        )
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
        form.addRow("Tốc độ mục tiêu (m/s):", self.speed_target_edit)
        form.addRow("Tải thêm (kg):", self.payload_edit)
        form.addRow("Sàn:", self.floor_edit)
        form.addRow("Pin MiR (%):", self.battery_edit)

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
        self.point_height.setValue(1.80)
        self.point_offset = QDoubleSpinBox()
        self.point_offset.setRange(0.0, 3.0)
        self.point_offset.setDecimals(3)
        self.point_offset.setSuffix(" m")
        self.point_offset.setValue(0.89)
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
            "Trong lượt D tĩnh, bấm vào điểm đánh dấu trên ảnh camera để tự điền pixel x/y "
            "theo ảnh gốc; sau đó nhập g_ref từ phép đo ngoài. Sau lượt đo, script đọc frame "
            "tương ứng trong bag để deproject y/z. Không dùng D435 làm chuẩn của chính nó."
        )
        self.point_help.setWordWrap(True)
        point_layout.addRow(self.point_help)

        guide_box = QGroupBox("Hướng dẫn thao tác và dữ liệu cần ghi")
        guide_layout = QVBoxLayout(guide_box)
        guide_layout.addWidget(self.instructions)
        guide_layout.addWidget(self.metrics_label)
        guide_layout.addWidget(self.ready_label)

        session_box = QGroupBox("Ghi một lượt / đánh dấu thời điểm")
        session_layout = QVBoxLayout(session_box)
        session_layout.addLayout(form)
        session_layout.addLayout(run_buttons)
        session_layout.addLayout(event_layout)
        session_layout.addWidget(self.status_label)
        session_layout.addWidget(self.elapsed_label)
        session_layout.addWidget(self.run_dir_label)
        session_layout.addWidget(self.operator_state_label)
        session_layout.addWidget(self.controller_state_label)
        session_layout.addWidget(self.progress_label)

        root = QVBoxLayout(self)
        root.addWidget(self.mode_label)
        root.addWidget(guide_box)
        root.addWidget(preflight_box)
        root.addWidget(session_box)
        root.addWidget(reference_box)
        root.addWidget(point_box)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._update_elapsed)
        self._refresh()
        self.motion_inhibit_requested.emit(True)

    def _mode_text(self):
        names = {
            "live": "LIVE — lệnh có thể tới MiR khi người vận hành mở khóa chuyển động.",
            "dry_run": "DRY RUN — ghi dữ liệu, không phát lệnh chuyển động.",
            "pilot": "PILOT/DRY RUN — ghi dữ liệu, không phát lệnh chuyển động.",
            "log_only": "LOG ONLY — ghi dữ liệu, không phát lệnh chuyển động.",
        }
        return f"Chế độ ứng dụng: {names.get(self.control_mode, 'không xác định; chưa thu lượt live')}"

    def _study(self):
        return STUDIES[self.study_combo.currentData() or "A"]

    def _refresh(self, *_args):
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
                brake_condition = self.condition_combo.findData("brake_speed_low_load_low")
                if brake_condition >= 0:
                    self.condition_combo.setCurrentIndex(brake_condition)
                self.condition_combo.blockSignals(False)

        self.event_combo.clear()
        for event_id, event_label in study["events"]:
            if event_id in self.ODOM_AUTOMATIC_EVENTS:
                continue
            self.event_combo.addItem(event_label, event_id)

        phase = self.phase_combo.currentData()
        procedure = "\n".join(f"{i + 1}. {step}" for i, step in enumerate(study["procedure"]))
        prep = "\n".join(f"• {item}" for item in study["preparation"])
        if phase == "preflight":
            procedure = "\n".join((
                "1. Giữ chuyển động khóa; kiểm tra model, weights, cấu hình và hash trong manifest.",
                "2. Quay video ngoài; bấm `sync_marker` ở đầu và cuối, đồng thời tạo dấu vỗ tay/đèn để đo offset và drift.",
                "3. Ghi khoảng 30 giây để kiểm tra camera, frame IDs, stage timing, `/odom` và lệnh 0; không mở khóa MiR.",
                "4. Chỉ bật bag test nếu cần kiểm tra ghi/reopen và dung lượng; recorder chỉ chạy sau khi bấm bắt đầu G0.",
                "5. Kết thúc lượt, kiểm tra CSV/manifest; nếu có bag thì mở lại và đo dung lượng trước khi chuyển G1.",
            ))
            prep = "• G0 là kiểm tra hệ thống, không phải kết quả A–D. Muốn thử bag, bật EXPERIMENT_RECORD_RGBD trước khi mở app rồi chọn ô bag test; không ghi bag nền."
        elif phase == "g1":
            procedure = "\n".join((
                "1. Dùng D_BRAKE baseline; chỉ có một người mục tiêu đã đăng ký trong hành lang, mọi người khác đứng ngoài; người giám sát giữ dừng vật lý.",
                "2. Bắt đầu log khi MiR đứng yên; xác nhận `/cmd_vel`, `/odom` và trạng thái điều khiển.",
                "3. Mở khóa chuyển động, bật theo dõi theo thao tác bình thường và chạy một đoạn rất ngắn ở tốc độ thấp đã được lab cho phép.",
                "4. Đánh dấu `stop_command` và dừng bằng quy trình bình thường; chờ ứng dụng tự ghi `brake_start`/`robot_rest` từ /odom.",
                "5. Khóa chuyển động, kết thúc lượt và đối chiếu lệnh với /odom. Nếu không khớp, không chuyển sang pilot.",
            ))
            prep = "• G1 chỉ xác nhận điều khiển/odometry/an toàn; không phải kết quả D phanh. Không chạy khi hành lang, dừng vật lý hoặc người giám sát chưa sẵn sàng."
        self.instructions.setPlainText(
            f"{study['title']} — {study['journal']}\n\n"
            f"Câu hỏi: {study['question']}\n\n"
            f"Chuẩn bị:\n{prep}\n\n"
            f"Quy trình:\n{procedure}\n\n"
            f"Số liệu chính: {study['metrics']}\n\n"
            "Lượt là đơn vị phân tích; frame chỉ là chuỗi mẫu trong một lượt. Giữ lượt lỗi và kết quả xấu, ghi lý do; không xóa dữ liệu gốc."
        )
        self.metrics_label.setText(f"<b>Trạng thái code:</b> {study['ready_note']}")

        profile_id = self.profile_combo.currentData()
        profile = next((item for item in study["profiles"] if item[0] == profile_id), None)
        implemented = bool(profile and profile[2])
        rgbd_enabled = os.environ.get("EXPERIMENT_RECORD_RGBD", "0").strip().lower() in {"1", "true", "yes", "on"}
        is_preflight = phase == "preflight"
        is_g1 = phase == "g1"
        is_evaluation = phase == "evaluation"
        g0_bag_requested = is_preflight and self.g0_rgbd_check.isChecked()
        g0_mode_ok = not is_preflight or self.control_mode == "dry_run"
        all_preflight = all(item.isChecked() for item in self.preflight_checks)
        human_study = study_id in {"A", "B"}
        live_profile = study_id in {"A", "B", "D"} and profile_id not in {"D_STATIC"}
        safety_ok = (
            self.safety_check.isChecked()
            if live_profile and self.control_mode == "live" and not is_preflight else True
        )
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
                battery = float(self.battery_edit.text())
                brake_metadata_ok = (
                    math.isfinite(speed) and speed > 0
                    and math.isfinite(payload) and payload >= 0
                    and math.isfinite(battery) and 0 <= battery <= 100
                    and bool(self.floor_edit.text().strip())
                )
            except (TypeError, ValueError):
                brake_metadata_ok = False
        consent_ok = self.consent_check.isChecked() if human_study and phase in {"pilot", "evaluation"} else True
        reference_ok = self.reference_check.isChecked() if study["reference_required"] and phase in {"pilot", "evaluation"} else True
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
        g0_verified = self._has_verified_phase_run("preflight")
        g1_verified = g0_verified and self._has_verified_phase_run("g1")
        phase_gate_ok = (
            is_preflight
            or (is_g1 and g0_verified)
            or (phase in {"pilot", "evaluation"} and g0_verified and g1_verified)
        )
        ready = (
            preflight_ok and safety_ok and live_mode_ok and g0_mode_ok
            and brake_metadata_ok and consent_ok
            and reference_ok and sync_ok and recording_ok and pilot_supported
            and phase_gate_ok
        )
        if is_preflight and g0_bag_requested and not rgbd_enabled:
            reason = "Muốn ghi bag test G0 thì bật EXPERIMENT_RECORD_RGBD trước khi mở ứng dụng; nếu không cần bag, bỏ chọn ô đó."
        elif is_preflight and not g0_mode_ok:
            reason = "G0 yêu cầu MIR_CONTROL_MODE=dry_run để chắc chắn lệnh vận tốc không được phát tới MiR."
        elif is_preflight:
            reason = "G0 cần ít nhất 30 giây, frame, stage timing, lệnh dry-run không publish và hai sync marker; chuyển động vẫn khóa. Bag test là tùy chọn và chỉ ghi sau khi bấm bắt đầu lượt."
        elif is_g1 and not g0_verified:
            reason = "Chưa có G0 đạt kiểm tra trong log cùng phiên bản code/model. Hoàn tất G0 dry_run cùng code/model: đủ 30 giây, frame/stage timing, lệnh không publish và hai sync marker trước."
        elif phase in {"pilot", "evaluation"} and not g0_verified:
            reason = "Chưa có G0 đạt kiểm tra trong log cùng phiên bản code/model. Hoàn tất G0 dry_run trước khi chuyển sang pilot."
        elif phase in {"pilot", "evaluation"} and not g1_verified:
            reason = "Chưa có G1 đạt kiểm tra trong log cùng phiên bản code/model. Hoàn tất D_BRAKE tốc độ thấp sau G0 trước khi chuyển sang pilot."
        elif is_g1 and not g1_supported:
            reason = "G1 dùng D_BRAKE baseline để kiểm tra MiR; chọn nghiên cứu D và profile D_BRAKE."
        elif is_g1 and not all_preflight:
            reason = "Hoàn tất G0 và xác nhận từng mục checklist trước khi mở G1."
        elif is_g1 and not live_mode_ok:
            reason = "G1 kiểm tra chuyển động thật; cần mở ứng dụng ở chế độ live sau khi G0 đạt."
        elif is_g1 and not brake_metadata_ok:
            reason = "Nhập tốc độ mục tiêu, tải, loại sàn và pin MiR để ghi điều kiện G1."
        elif is_g1:
            reason = "G1 chỉ kiểm tra lệnh/odometry ở tốc độ thấp; robot vẫn bị khóa cho tới khi bấm mở khóa trong lượt."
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
            reason = "Nhập tốc độ mục tiêu, tải, loại sàn và pin MiR trước lượt D phanh."
        elif not all_preflight:
            reason = "Hoàn tất các bước G0/G1 ở checklist trước khi bắt đầu lượt."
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
        self.start_button.setEnabled(ready and not self.run_active)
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
        self._update_progress(study_id)
        self._update_storage_label()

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
            "safety_checked": self.safety_check.isChecked(),
            "consent_checked": self.consent_check.isChecked(),
            "sync_preflight_checked": self.preflight_checks[1].isChecked(),
            "preflight_checklist": [
                {"label": label, "checked": checkbox.isChecked()}
                for label, checkbox in zip(COMMON_PREFLIGHT, self.preflight_checks)
            ],
            "g0_rgbd_test_requested": bool(
                phase == "preflight" and self.g0_rgbd_check.isChecked()
            ),
            "reference_ready": self.reference_check.isChecked(),
            "rgbd_capture_required": bool(
                study["rgbd_required"] and phase in {"pilot", "evaluation"}
                or phase == "preflight" and self.g0_rgbd_check.isChecked()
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
            QMessageBox.warning(self, "Thiếu mã", "Nhập mã người vận hành trước khi ghi.")
            return
        if (info["research_study_id"] == "D"
                and info["research_profile_id"] == "D_BRAKE"
                and info["research_phase"] in {"pilot", "g1"}):
            try:
                speed = float(info["speed_target_mps"])
                payload = float(info["payload_kg"])
                battery = float(info["battery_soc_pct"])
                numeric_ok = (
                    math.isfinite(speed) and speed > 0
                    and math.isfinite(payload) and payload >= 0
                    and math.isfinite(battery) and 0 <= battery <= 100
                )
            except (TypeError, ValueError):
                numeric_ok = False
            if not numeric_ok or not info["floor_type"]:
                QMessageBox.warning(
                    self, "Thiếu điều kiện phanh",
                    "Nhập tốc độ mục tiêu (>0), tải thêm (0 nếu không có), loại sàn "
                    "và pin MiR (0–100%) trước khi ghi D phanh.",
                )
                return
        self.run_active = True
        self.run_started_at = time.time()
        self.current_task = dict(info)
        self.current_phase_id = "run_started"
        self.status_label.setText("Đang ghi lượt — làm theo hướng dẫn, đánh dấu các mốc sự kiện.")
        self.event_button.setEnabled(True)
        self.stop_button.setEnabled(True)
        self.start_button.setEnabled(False)
        self.timer.start(500)
        self.motion_button.setChecked(False)
        self.motion_inhibit_requested.emit(True)
        self._geometry_pixel_selected = False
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
        self.run_stop_requested.emit(info)
        self.event_button.setEnabled(False)
        self.stop_button.setEnabled(False)
        self._set_run_controls(True)
        self.status_label.setText("Đã kết thúc lượt; giữ dữ liệu và kiểm tra đủ các tệp trước lượt sau.")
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
                "Chỉ mở khóa sau khi G0/G1, chế độ live và checklist an toàn đã đạt.",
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
        if (self.point_g_ref.value() <= 0 or self.point_offset.value() <= 0
                or self.reference_uncertainty.value() <= 0):
            QMessageBox.warning(
                self, "Thiếu số đo hình học",
                "Nhập g_ref độc lập, độ bất định (>0) và offset L đã đo. Không dùng 0 làm mẫu thay thế.",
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
        self.study_measurement_requested.emit(info)
        self._geometry_pixel_selected = False
        self.point_pixel_x.setValue(0)
        self.point_pixel_y.setValue(0)
        self.point_g_ref.setValue(0.0)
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
                if (
                    metadata.get("control_mode") == "dry_run"
                    and duration_s >= 30.0
                    and counts.get("frames", 0) > 0
                    and counts.get("commands", 0) > 0
                    and counts.get("odometry", 0) > 0
                    and counts.get("stage_timing_rows", 0) > 0
                    and events.count("sync_marker") >= 2
                    and self._commands_were_suppressed(run_dir)
                ):
                    return True
            elif phase == "g1":
                if (
                    metadata.get("research_study_id") == "D"
                    and metadata.get("research_profile_id") == "D_BRAKE"
                    and metadata.get("control_mode") == "live"
                    and metadata.get("safety_checked")
                    and counts.get("frames", 0) > 0
                    and counts.get("commands", 0) > 0
                    and counts.get("odometry", 0) > 0
                    and "stop_command" in events
                    and "robot_rest" in events
                    and self._has_measured_translation(run_dir)
                ):
                    return True
        return False

    def fail_current_run_start(self, message):
        self.run_active = False
        self.timer.stop()
        self._set_run_controls(True)
        self.status_label.setText(message)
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
            self.battery_edit, self.g0_rgbd_check,
            self.consent_check, self.reference_check, self.safety_check,
            self.point_placement_index, *self.preflight_checks,
        ):
            widget.setEnabled(enabled)

    def refresh_progress(self):
        self._refresh()

    def _update_storage_label(self):
        storage_root = os.environ.get("EXPERIMENT_LOG_ROOT", "/app/experiments/logs")
        try:
            free_gib = shutil.disk_usage(storage_root).free / (1024 ** 3)
            self.storage_label.setText(
                f"Dung lượng còn trống tại nơi ghi log: {free_gib:.1f} GiB. "
                "Đo dung lượng bag ngắn trước khi lên cả block."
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
        distance = "--" if target_distance_m is None else f"{target_distance_m:.2f} m"
        self.operator_state_label.setText(
            f"Tracking: {'có owner' if target_selected else 'chưa có owner'}; "
            f"Follow: {'bật' if follow_enabled else 'tắt'}; depth camera: {distance}"
        )

    def update_controller_safety_state(self, is_tracking=False, loss_latched=False, stable_frames=0):
        self.controller_state_label.setText(
            f"Latch mất dấu: {'đang khóa' if loss_latched else 'không'}; "
            f"số frame ổn định: {stable_frames}; tracking: {'có' if is_tracking else 'không'}"
        )

    def shutdown_timers(self):
        self._closing = True
        self.timer.stop()
