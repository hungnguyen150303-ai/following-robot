"""Offline visual preview of the A–D research collector; never connects to hardware."""

import sys

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QBrush, QFont, QPainter, QPen
from PyQt5.QtWidgets import (
    QApplication,
    QComboBox,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QProgressBar,
    QPushButton,
    QPlainTextEdit,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

from research_scheduler import CAMPAIGN_DESCRIPTIONS, build_trials
from research_ui import ResearchPanel


class SimulatedCameraView(QWidget):
    """Draw a small synthetic RGB-D preview without opening a camera."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.recording = False
        self.distance_m = 1.40
        self.setMinimumSize(440, 250)

    def set_state(self, recording=False, distance_m=1.40):
        self.recording = bool(recording)
        self.distance_m = float(distance_m)
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        bounds = self.rect()
        painter.fillRect(bounds, QColor("#111827"))

        horizon = int(bounds.height() * 0.62)
        painter.fillRect(0, horizon, bounds.width(), bounds.height() - horizon, QColor("#202d3b"))
        painter.setPen(QPen(QColor("#34465a"), 1))
        for row in range(1, 5):
            y = horizon + row * (bounds.height() - horizon) // 5
            painter.drawLine(0, y, bounds.width(), y)
        for column in range(1, 8):
            x = column * bounds.width() // 8
            painter.drawLine(bounds.width() // 2, horizon, x, bounds.height())

        cx = int(bounds.width() * 0.52)
        ground_y = int(bounds.height() * 0.88)
        scale = min(bounds.width(), bounds.height()) / 300.0
        head = int(19 * scale)
        body_w = int(44 * scale)
        body_h = int(81 * scale)
        head_y = ground_y - body_h - head * 2
        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(QColor("#e6edf5")))
        painter.drawEllipse(cx - head, head_y, head * 2, head * 2)
        painter.drawRoundedRect(cx - body_w // 2, head_y + head * 2, body_w, body_h, 12, 12)
        painter.setPen(QPen(QColor("#e6edf5"), max(4, int(8 * scale)), Qt.SolidLine, Qt.RoundCap))
        painter.drawLine(cx - body_w // 3, ground_y - body_h // 2, cx - body_w, ground_y - body_h // 5)
        painter.drawLine(cx + body_w // 3, ground_y - body_h // 2, cx + body_w, ground_y - body_h // 5)
        painter.drawLine(cx - body_w // 5, ground_y - body_h // 5, cx - body_w // 3, ground_y)
        painter.drawLine(cx + body_w // 5, ground_y - body_h // 5, cx + body_w // 3, ground_y)
        painter.setBrush(Qt.NoBrush)
        painter.setPen(QPen(QColor("#32d583"), 2))
        painter.drawRoundedRect(
            cx - body_w, head_y - 5, body_w * 2, body_h + head * 2 + 12, 7, 7
        )

        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(QColor(5, 12, 20, 180)))
        painter.drawRoundedRect(12, 12, bounds.width() - 24, 38, 8, 8)
        painter.setPen(QColor("#ffffff"))
        painter.setFont(QFont("Sans Serif", 10, QFont.Bold))
        painter.drawText(22, 37, "CAMERA RGB-D · MÔ PHỎNG")
        painter.setFont(QFont("Sans Serif", 10))
        painter.drawText(20, bounds.height() - 18, f"Khoảng cách giả lập: {self.distance_m:.2f} m")
        if self.recording:
            painter.setBrush(QBrush(QColor("#ef4444")))
            painter.drawEllipse(bounds.width() - 112, 22, 12, 12)
            painter.setPen(QColor("#ffffff"))
            painter.setFont(QFont("Sans Serif", 9, QFont.Bold))
            painter.drawText(bounds.width() - 92, 33, "REC GIẢ LẬP")
        else:
            painter.setPen(QColor("#b9c4d0"))
            painter.setFont(QFont("Sans Serif", 9))
            painter.drawText(bounds.width() - 124, bounds.height() - 18, "Không ghi nền")


class CollectorDemoWindow(QMainWindow):
    """Show the real collection panel with a separate, in-memory demo controller."""

    DEMO_DURATION_MS = 2200

    def __init__(self):
        super().__init__()
        self.setWindowTitle("MiR Follow — Xem thử bộ thu dữ liệu (MÔ PHỎNG)")
        self.resize(1420, 980)
        self.steps = []
        self.step_index = 0
        self.completed_steps = 0
        self.elapsed_ms = 0

        content = QWidget()
        layout = QVBoxLayout(content)
        layout.setContentsMargins(16, 14, 16, 18)
        layout.setSpacing(12)

        warning = QLabel(
            "CHẾ ĐỘ XEM THỬ · CAMERA / ROS / MiR ĐỀU GIẢ LẬP · KHÔNG KẾT NỐI THIẾT BỊ · KHÔNG LƯU LOG"
        )
        warning.setWordWrap(True)
        warning.setAlignment(Qt.AlignCenter)
        warning.setStyleSheet(
            "background:#fff1cc;color:#7a4200;border:1px solid #e7aa36;"
            "border-radius:7px;padding:10px;font-size:14px;font-weight:bold"
        )
        layout.addWidget(warning)

        link_row = QHBoxLayout()
        self.camera_status = self._status_pill("CAMERA D435 · ĐÃ KẾT NỐI (GIẢ LẬP)")
        self.robot_status = self._status_pill("MiR100 · SẴN SÀNG (GIẢ LẬP)")
        self.ros_status = self._status_pill("ROS /cmd_vel + /odom · ONLINE (GIẢ LẬP)")
        for pill in (self.camera_status, self.robot_status, self.ros_status):
            link_row.addWidget(pill, 1)
        layout.addLayout(link_row)

        device_row = QHBoxLayout()
        camera_box = QGroupBox("Hình ảnh camera giả lập")
        camera_layout = QVBoxLayout(camera_box)
        self.camera_view = SimulatedCameraView()
        camera_layout.addWidget(self.camera_view)

        robot_box = QGroupBox("Trạng thái robot giả lập")
        robot_layout = QVBoxLayout(robot_box)
        self.fake_robot_detail = QLabel(
            "MiR100: đứng yên\n"
            "Điều khiển: bị khóa mặc định\n"
            "Lệnh tuyến tính: 0.00 m/s\n"
            "Odometry: đang nhận mẫu giả lập\n"
            "Đích bám: owner giả lập, tracking ổn định"
        )
        self.fake_robot_detail.setWordWrap(True)
        self.fake_robot_detail.setStyleSheet(
            "background:#f4f7fb;border-radius:6px;padding:12px;font-size:13px"
        )
        robot_layout.addWidget(self.fake_robot_detail)
        robot_layout.addStretch(1)
        device_row.addWidget(camera_box, 2)
        device_row.addWidget(robot_box, 1)
        layout.addLayout(device_row)

        self.research_panel = ResearchPanel("dry_run", demo_mode=True)
        self.research_panel.setMinimumWidth(900)

        demo_box = QGroupBox("Mô phỏng thu từng đoạn theo kế hoạch")
        demo_layout = QVBoxLayout(demo_box)
        route_row = QHBoxLayout()
        route_row.addWidget(QLabel("Lộ trình:"))
        self.route_combo = QComboBox()
        self.route_combo.addItem("Toàn bộ: G0 → G1 → D tĩnh → D