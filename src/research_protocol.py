"""Operator-facing protocol and readiness map for the four planned MiR studies."""


SOURCE_VERSION_PATHS = (
    "Dockerfile",
    "docker-compose.yml",
    "requirements.txt",
    "run_mir.sh",
    "src/main.py",
    "src/experiment_logger.py",
    "src/research_ui.py",
    "src/research_protocol.py",
    "src/research_scheduler.py",
    "src/experiment_protocol.py",
    "src/c1_range_integrity.py",
    "experiments/scripts/validate_research_run.py",
    "experiments/scripts/import_gap_reference_annotations.py",
    "experiments/scripts/process_static_geometry_bag.py",
    "experiments/paper/four_studies_data_collection_plan.md",
)

# This collection campaign uses one fixed lab setup. Values that are not
# available from robot telemetry are explicitly recorded as unknown.
LAB_SETUP = {
    "environment_id": "LAB01",
    "robot_instance_id": "MIR100-01",
    "participant_code": "P01",
    "operator_id": "OP01",
    "floor_type": "Sàn phòng thí nghiệm hiện có (giữ cố định)",
    "payload_kg": 0.0,
    "payload_position": "Không tải bổ sung",
    "battery_soc_pct": "unknown (không có telemetry pin)",
    "robot_firmware": "unknown (không có telemetry firmware)",
}

# Capture windows follow the protocol's event/sample completion criteria.
# Maximums only close an incomplete run; they never make it pass validation.
RUN_TIMING_POLICIES = {
    "preflight": {
        "minimum_duration_s": 30.0,
        "maximum_duration_s": 120.0,
        "minimum_frames": 150,
        "auto_start_gesture_frames": 10,
    },
    "g1": {
        "moving_duration_s": 4.0,
        "minimum_frames": 30,
        "minimum_moving_odom_samples": 40,
        "maximum_duration_s": 20.0,
        "auto_start_gesture_frames": 10,
        "gesture_release_before_next_run": True,
    },
    "pilot": {
        "maximum_duration_s": 120.0,
        "post_reacquisition_s": 3.0,
        "minimum_reacquisition_stable_frames": 10,
        "no_occlusion_duration_s": 15.0,
        "minimum_no_occlusion_target_frames": 100,
        "d_static_required_points_per_trial": 4,
        "study_maximum_duration_s": {
            "B_R0": 90.0,
            "D_STATIC": 300.0,
            "D_BRAKE": 30.0,
        },
    },
    "evaluation": {
        "maximum_duration_s": 180.0,
        "post_completion_s": 5.0,
    },
}

STUDIES = {
    "A": {
        "title": "A — Lịch xử lý cử chỉ STOP dưới tải",
        "journal": "Advanced Robotics",
        "question": "S1/S2 có giảm p95 độ trễ và thời gian dừng so với S0 không?",
        "preparation": [
            "Chuẩn bị 3 clip nguồn cho mỗi cảnh: một người, crossing, nhiều detection.",
            "Đo hai mức tải nền; giữ cùng model, tracker, P và nguồn frame giữa các lịch.",
            "Gán nhãn độc lập frame đầu đủ pose, frame cuối còn thấy, STOP đúng/sai/miss; hai người chấm một phần clip.",
        ],
        "procedure": [
            "Bench A0: chạy 9 clip × 2 mức tải × 3 lịch S0/S1/S2 = 54 lượt pilot ghép theo clip.",
            "Ghi warm-up, thứ tự replay, tài nguyên, frame drop và timestamp từng stage.",
            "Sau khi chọn baseline và lịch tốt nhất, A2 chạy live tốc độ thấp; giữ nguyên model và luật P.",
            "Đánh dấu cue và lệnh STOP; brake_start/robot_rest được ghi theo /odom, rồi đối chiếu với video ngoài. Giữ lượt dừng do mất dấu riêng với dừng do cue.",
        ],
        "metrics": "p50/p95 cue-to-command theo clip; miss, false stop/phút, FPS, tuổi frame, frame drop, command-to-rest.",
        "events": [
            ("sync_marker", "Đánh dấu đồng bộ"),
            ("cue_first_valid", "Cue đầu tiên đủ điều kiện"),
            ("cue_last_visible", "Frame cuối còn thấy cue"),
            ("stop_command", "Lệnh dừng STOP"),
            ("robot_rest", "MiR đứng yên"),
            ("safety_intervention", "Can thiệp an toàn"),
        ],
        "profiles": [("S0", "Tuần tự hiện có", True), ("S1", "Latest frame", False), ("S2", "Ưu tiên STOP", False)],
        "reference_required": True,
        "gap_reference_required": False,
        "rgbd_required": True,
        "live_motion": True,
        "ready_note": "A pilot đang khóa: chưa có replay runner, S1/S2 và queue/drop telemetry; chỉ thu G0 cho tới khi hoàn tất bench A0.",
    },
    "B": {
        "title": "B — Bắt lại đúng người sau che khuất",
        "journal": "Intelligent Service Robotics",
        "question": "Sau mất dấu, chính sách nào chỉ cho MiR chạy lại theo đúng owner?",
        "preparation": [
            "Có người mục tiêu, người hỗ trợ/decoy, người điều khiển và giám sát dừng.",
            "Đặt video ngoài thấy owner, decoy, vật che, mép trước MiR; đo sai số sync.",
            "Giữ perception, P, giới hạn tốc độ và cách đăng ký owner cố định giữa R0/R1/R2.",
        ],
        "procedure": [
            "Pilot gồm che một phần, che kín rồi owner xuất hiện lại, decoy xuất hiện trước; thêm lượt không che.",
            "Pilot ban đầu: 3 kịch bản che × R0/R1/R2 đổi thứ tự = 9 episode chính, cộng đối chứng không che.",
            "Xác nhận owner và bám ổn định; đánh dấu lúc che, owner/decoy thấy lại, xác nhận ID và nhả latch. Lệnh chạy lại và chuyển động được ghi tự động từ lệnh và /odom.",
            "Nếu MiR chạy theo decoy, giám sát dừng lượt theo quy trình lab; giữ toàn bộ log và ghi displacement/can thiệp.",
        ],
        "metrics": "Xác suất chạy nhầm, thời gian đến lệnh/chuyển động đúng, giữ dừng/timeout và lý do; mẫu số theo episode/block.",
        "events": [
            ("sync_marker", "Đánh dấu đồng bộ"),
            ("occlusion_start", "Bắt đầu che khuất"),
            ("occlusion_end", "Kết thúc che/cắt ngang"),
            ("owner_visible", "Owner xuất hiện lại"),
            ("decoy_visible", "Decoy xuất hiện"),
            ("identity_confirmed", "Xác nhận đúng danh tính"),
            ("motion_released", "Nhả khóa chạy"),
            ("resume_command", "Lệnh bám lại đầu tiên"),
            ("resume_motion", "MiR bắt đầu chuyển động"),
            ("safety_intervention", "Can thiệp an toàn"),
        ],
        "profiles": [("R0", "10 frame ổn định hiện có", True), ("R1", "Thời gian cùng candidate", False), ("R2", "R1 + bằng chứng identity", False)],
        "reference_required": True,
        "gap_reference_required": False,
        "rgbd_required": True,
        "live_motion": True,
        "ready_note": "Có thể thu pilot R0 sau G0/G1. R1/R2 chưa được triển khai và không được gắn nhãn kết quả so sánh.",
    },
    "C": {
        "title": "C — Tốc độ theo tuổi ảnh và năng lực phanh",
        "journal": "Robotics and Autonomous Systems",
        "question": "Giới hạn theo tuổi quan sát và phanh giữ gap thế nào khi jitter/rớt frame?",
        "preparation": [
            "Cần tuổi frame tại quyết định, command-to-brake-start, tốc độ và giảm tốc tới rest.",
            "Cần gap tham chiếu ngoài đồng bộ, datum, miền tải/sàn/tốc độ đã duyệt.",
            "Không dùng người để dò ngưỡng va chạm; bắt đầu bằng mục tiêu mô phỏng và vùng thử có khoảng dư.",
        ],
        "procedure": [
            "Sau D pilot, khóa ngân sách trễ và giới hạn phanh bảo thủ có căn cứ.",
            "Replay cùng trajectory qua B0 P hiện tại, B1 timeout, B2 dự báo trễ, B3 giới hạn tuổi + phanh.",
            "Mô phỏng cùng quỹ đạo/seed, gồm nhịp đều, jitter và drop với FPS trung bình tương đương.",
            "Live pilot: 2 chế độ timing × 2 tốc độ mục tiêu; B0 kiểm tra chức năng trước khi so ghép cặp.",
        ],
        "metrics": "Tuổi mẫu p95, gap thấp nhất, thời gian dưới ngưỡng/tụt, đứng yên, hoàn thành, timeout/can thiệp và coverage tham chiếu.",
        "events": [
            ("sync_marker", "Đánh dấu đồng bộ"),
            ("target_motion_start", "Mục tiêu bắt đầu chuyển động"),
            ("stale_frame", "Quan sát cũ/timeout"),
            ("gap_below_limit", "Gap dưới ngưỡng phân tích"),
            ("stop_command", "Lệnh dừng"),
            ("robot_rest", "MiR đứng yên"),
            ("safety_intervention", "Can thiệp an toàn"),
        ],
        "profiles": [("B0", "P hiện tại", True), ("B1", "Timeout", False), ("B2", "Dự báo đo trễ", False), ("B3", "Giới hạn theo tuổi và phanh", False)],
        "reference_required": True,
        "gap_reference_required": True,
        "rgbd_required": True,
        "live_motion": True,
        "ready_note": "Chỉ thu baseline/log timing ở chế độ khóa hoặc shadow. Chưa chạy live C cho tới khi có D brake pilot, gap tham chiếu và B1–B3.",
    },
    "D": {
        "title": "D — Hình học gá camera, gap trước MiR và phanh",
        "journal": "Facta Universitatis",
        "question": "Góc/offset camera làm sai gap tới datum mép trước bao nhiêu và MiR dừng ra sao?",
        "preparation": [
            "Đo pitch, cao độ tâm quang học, offset tới datum mép trước; chụp gá và sơ đồ trục.",
            "Chuẩn bị tấm phẳng có điểm đánh dấu, thước laser đã kiểm tra hoặc nguồn tham chiếu hiệu chuẩn; đo sai số dụng cụ.",
            "Chốt cùng điểm/mặt phẳng tham chiếu cho D435 và phép đo ngoài; tách điểm hiệu chuẩn/kiểm tra.",
        ],
        "procedure": [
            "D tĩnh pilot: 4 khoảng cách × 3 góc pitch × 3 lần đặt độc lập = 36 điểm.",
            "So axial z, công thức danh định và chuyển đổi hiệu chỉnh; lưu z, y, pitch, L, g_ref, g_est, coverage.",
            "D động pilot: cùng MiR, sàn lab và tải bổ sung 0 kg; 2 tốc độ thấp × 3 lần = 6 lượt.",
            "Đạt tốc độ ổn định → đánh dấu/phát cùng lệnh dừng; ứng dụng ghi brake_start và robot_rest theo /odom, video ngoài dùng để đối chiếu.",
        ],
        "metrics": "Bias/MAE/median AE/P95 AE/coverage tĩnh; trễ phanh, thời gian dừng, quãng dừng và độ lặp theo tốc độ/tải.",
        "events": [
            ("sync_marker", "Đánh dấu đồng bộ"),
            ("brake_trial_start", "Bắt đầu lượt phanh"),
            ("stop_command", "Phát lệnh dừng"),
            ("brake_start", "Bắt đầu giảm tốc"),
            ("robot_rest", "MiR đứng yên"),
            ("safety_intervention", "Can thiệp an toàn"),
        ],
        "profiles": [("D_STATIC", "Hiệu chuẩn hình học tĩnh", True), ("D_BRAKE", "Đáp ứng phanh baseline", True)],
        "reference_required": True,
        "gap_reference_required": True,
        "rgbd_required": True,
        "live_motion": True,
        "ready_note": "Đã có ghi điểm ảnh D tĩnh và trích depth từ bag; còn thiếu so sánh axial/danh định/hiệu chỉnh và phép đo mặt phẳng đầy đủ. D phanh chỉ là baseline P hiện tại, chưa phải luật phanh mới.",
    },
}


COMMON_PREFLIGHT = [
    "Đã ghi phiên bản code/model và checksum cấu hình.",
    "Đã xác nhận UTC/monotonic/ROS được ghi; chỉ đo lệch đồng hồ ngoài khi nghiên cứu dùng video tham chiếu.",
    "Đã mở thử CSV/bag/video và xác nhận frame–lệnh–/odom ghép được.",
    "Đã xác định namespace /cmd_vel, trạng thái robot và chế độ control_mode.",
    "Đã xác nhận dung lượng lưu trữ cho block sắp chạy.",
]
