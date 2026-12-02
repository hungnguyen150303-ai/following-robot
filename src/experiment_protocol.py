"""Structured E1 configurations and operator-facing scenario definitions.

The controller setpoint refers to the RealSense camera-to-target distance used
by the original implementation.  The estimated gap from the MiR front edge to
the target is logged separately because the camera is mounted at the rear edge.
"""

from copy import deepcopy
import math


def effective_linear_speed_caps(profile, trial_cap_mps=None):
    """Return positive/negative speed caps, tightened by an optional trial cap."""
    forward = float(profile.get("max_forward_speed_mps", 0.35))
    reverse = float(profile.get("max_reverse_speed_mps", 0.25))
    if not math.isfinite(forward) or not math.isfinite(reverse) or forward <= 0 or reverse <= 0:
        raise ValueError("Controller linear speed caps must be finite and positive")
    if trial_cap_mps is not None:
        trial_cap = float(trial_cap_mps)
        if not math.isfinite(trial_cap) or trial_cap <= 0:
            raise ValueError("Trial linear speed cap must be finite and positive")
        forward = min(forward, trial_cap)
        reverse = min(reverse, trial_cap)
    return forward, reverse


AUTO_CALIBRATION_DISTANCES_M = (1.0, 1.4, 2.0)
AUTO_PREPARE_SECONDS = 10
AUTO_RESET_SECONDS = 10
AUTO_START_STABILITY_FRAMES = 10
AUTO_START_DISTANCE_TOLERANCE_M = 0.05
AUTO_MAX_ATTEMPTS = 3
AUTO_MIN_FRAME_RATE_HZ = 5.0
AUTO_MIN_ODOMETRY_RATE_HZ = 1.0
AUTO_MIN_VALID_ROI_RATIO = 0.5
E1_REPLAY_PROFILE_IDS = (
    "baseline_p_zero_fallback",
    "p_drop_invalid_depth",
    "p_c1_range_integrity",
)
E1_COLLECTION_STAGES = (
    {"id": "development", "label": "Giai đoạn 1 — 6 bản ghi hiệu chỉnh C1"},
    {"id": "held_out_evaluation", "label": "Giai đoạn 2 — 15 bản ghi đánh giá giữ riêng"},
    {"id": "live_robot_e1", "label": "Giai đoạn 3 — E1 chuyển động thật trên MiR (A/B/C, 45 lượt)"},
)
E1_CAPTURE_SCENARIO_IDS = (
    "E1_C1_crossing_visible",
    "E1_C1_crossing_occlusion",
    "E1_C1_approach_control",
)
E1_LIVE_SCENARIO_IDS = (
    "E1_live_crossing_visible",
    "E1_live_crossing_occlusion",
    "E1_live_person_approach",
)
E1_LIVE_PROFILE_IDS = (
    "p_live_zero_fallback",
    "p_live_no_c1",
    "p_live_c1",
)
E1_LIVE_PAIRED_BLOCKS = 5
E1_LIVE_PROFILE_ORDER_BY_BLOCK = (
    ("p_live_zero_fallback", "p_live_no_c1", "p_live_c1"),
    ("p_live_no_c1", "p_live_c1", "p_live_zero_fallback"),
    ("p_live_c1", "p_live_zero_fallback", "p_live_no_c1"),
    ("p_live_zero_fallback", "p_live_c1", "p_live_no_c1"),
    ("p_live_c1", "p_live_no_c1", "p_live_zero_fallback"),
)


CONFIGURATIONS = [
    {
        "id": "c1_input_capture",
        "label": "Thu nguồn RGB-D — MiR khóa, replay C1 sau",
        "description": (
            "Ghi RGB-D và đầu ra P giả lập với MiR khóa đứng yên. Sau lượt thu, cùng "
            "chuỗi khung hình được replay ngoại tuyến qua A/B/C, gồm cấu hình P+C1. "
            "C1 không phát lệnh tới MiR trong lúc thu."
        ),
        "implemented": True,
        "auto_queue_enabled": True,
        "controller": {
            "profile_id": "c1_input_capture",
            "linear_kp_mps_per_m": 0.75,
            "max_forward_speed_mps": 0.35,
            "max_reverse_speed_mps": 0.25,
            "acceleration_limit_mps2": 0.35,
            "deceleration_limit_mps2": 0.65,
            "deadband_m": 0.03,
            "invalid_depth_policy": "zero_command_and_do_not_update_distance_history",
            "capture_only": True,
        },
    },
    {
        "id": "p_tapered",
        "label": "P giảm tốc theo sai lệch — mặc định",
        "description": "P = 0,75 (m/s)/m; tiến tối đa 0,35 m/s, lùi 0,25 m/s, tăng tốc 0,35 m/s², giảm tốc 0,65 m/s². Bỏ mẫu độ sâu lỗi; trong ±3 cm hoặc mất mục tiêu thì dừng ngay.",
        "implemented": True,
        "auto_queue_enabled": False,
        "controller": {
            "profile_id": "p_tapered",
            "linear_kp_mps_per_m": 0.75,
            "max_forward_speed_mps": 0.35,
            "max_reverse_speed_mps": 0.25,
            "acceleration_limit_mps2": 0.35,
            "deceleration_limit_mps2": 0.65,
            "deadband_m": 0.03,
            "invalid_depth_policy": "zero_command_and_do_not_update_distance_history",
        },
    },
    {
        "id": "p_original",
        "label": "P cũ — đối chứng thủ công",
        "description": (
            "Giữ hệ số và trần tốc độ P cũ (0,90 m/s), nhưng bộ xử lý độ sâu hiện tại "
            "đã bỏ mẫu ROI lỗi khỏi lịch sử. Chưa tái tạo đúng baseline cũ có đưa số 0 vào bộ lọc."
        ),
        "implemented": True,
        "auto_queue_enabled": False,
        "controller": {
            "profile_id": "p_original",
            "linear_kp_mps_per_m": 1.8,
            "max_forward_speed_mps": 0.9,
            "max_reverse_speed_mps": 0.9,
            "acceleration_limit_mps2": None,
            "deceleration_limit_mps2": None,
            "deadband_m": 0.03,
            "invalid_depth_policy": "zero_command_and_do_not_update_distance_history",
        },
    },
    {
        "id": "p_no_zero",
        "label": "P bỏ mẫu vùng đo lỗi",
        "description": (
            "P tapered bỏ mẫu depth không hợp lệ, không cập nhật lịch sử và giữ lệnh 0 "
            "trong frame thiếu dữ liệu. Dùng làm ablation B khi replay."
        ),
        "implemented": True,
        "auto_queue_enabled": False,
        "controller": {
            "profile_id": "p_no_zero",
            "linear_kp_mps_per_m": 0.75,
            "max_forward_speed_mps": 0.35,
            "max_reverse_speed_mps": 0.25,
            "acceleration_limit_mps2": 0.35,
            "deceleration_limit_mps2": 0.65,
            "deadband_m": 0.03,
            "invalid_depth_policy": "ignore_sample_and_zero_command",
            "offline_only": True,
        },
    },
    {
        "id": "p_c1",
        "label": "P có C1 — kiểm tra độ tin cậy khoảng cách",
        "description": (
            "P tapered qua cổng C1: loại mẫu depth nhảy vượt phong bì tốc độ tương đối "
            "và sai số hai mẫu; frame bị loại phát lệnh bóng 0. Chỉ dùng replay/kiểm tra bóng."
        ),
        "implemented": True,
        "auto_queue_enabled": False,
        "controller": {
            "profile_id": "p_c1_range_integrity",
            "linear_kp_mps_per_m": 0.75,
            "max_forward_speed_mps": 0.35,
            "max_reverse_speed_mps": 0.25,
            "acceleration_limit_mps2": 0.35,
            "deceleration_limit_mps2": 0.65,
            "deadband_m": 0.03,
            "invalid_depth_policy": "ignore_sample_and_zero_command",
            "c1_range_integrity_gate": True,
            "offline_only": True,
        },
    },
    {
        "id": "p_live_zero_fallback",
        "label": "E1 live A — P zero-fallback (giới hạn thấp)",
        "description": (
            "Nhánh A trên robot thật: cùng luật P và giới hạn thấp như B/C; khi nhận diện đúng người "
            "nhưng depth ROI lỗi, đưa giá trị 0 vào history. Khi mất người, cả ba nhánh đều dừng "
            "và chờ nhận lại đúng mục tiêu ổn định 10 frame."
        ),
        "implemented": True,
        "auto_queue_enabled": False,
        "live_trial_only": True,
        "controller": {
            "profile_id": "p_live_zero_fallback",
            "linear_kp_mps_per_m": 0.75,
            "max_forward_speed_mps": 0.10,
            "max_reverse_speed_mps": 0.08,
            "max_angular_speed_rps": 0.12,
            "acceleration_limit_mps2": 0.10,
            "deceleration_limit_mps2": 0.10,
            "deadband_m": 0.03,
            "invalid_depth_policy": "zero_fallback_for_detected_target",
            "target_loss_stop_latch": True,
            "target_reacquisition_stable_frames": 10,
            "live_trial_only": True,
        },
    },
    {
        "id": "p_live_no_c1",
        "label": "E1 live B — P bỏ depth lỗi (0,10 m/s)",
        "description": (
            "Đối chứng chuyển động thật: bỏ mẫu depth lỗi khỏi history và phát lệnh 0 ở frame lỗi; "
            "dừng khi mất mục tiêu và chờ 10 frame ổn định. "
            "Giới hạn tiến 0,10 m/s, lùi 0,08 m/s, tăng/giảm tốc 0,10 m/s², quay 0,12 rad/s."
        ),
        "implemented": True,
        "auto_queue_enabled": False,
        "live_trial_only": True,
        "controller": {
            "profile_id": "p_live_no_c1",
            "linear_kp_mps_per_m": 0.75,
            "max_forward_speed_mps": 0.10,
            "max_reverse_speed_mps": 0.08,
            "max_angular_speed_rps": 0.12,
            "acceleration_limit_mps2": 0.10,
            "deceleration_limit_mps2": 0.10,
            "deadband_m": 0.03,
            "invalid_depth_policy": "ignore_sample_and_zero_command",
            "target_loss_stop_latch": True,
            "target_reacquisition_stable_frames": 10,
        },
    },
    {
        "id": "p_live_c1",
        "label": "E1 live C — P + C1 (0,10 m/s)",
        "description": (
            "Cùng bộ P và giới hạn chuyển động với B, thêm C1 kiểm tra bước nhảy range; "
            "frame bị C1 từ chối phát lệnh 0. "
            "Đây là profile cho hàng đợi live đã khóa C1; không dùng để thu 15 nguồn/replay."
        ),
        "implemented": True,
        "auto_queue_enabled": False,
        "live_trial_only": True,
        "controller": {
            "profile_id": "p_live_c1_range_integrity",
            "linear_kp_mps_per_m": 0.75,
            "max_forward_speed_mps": 0.10,
            "max_reverse_speed_mps": 0.08,
            "max_angular_speed_rps": 0.12,
            "acceleration_limit_mps2": 0.10,
            "deceleration_limit_mps2": 0.10,
            "deadband_m": 0.03,
            "invalid_depth_policy": "ignore_sample_and_zero_command",
            "c1_range_integrity_gate": True,
            "target_loss_stop_latch": True,
            "target_reacquisition_stable_frames": 10,
            "live_trial_only": True,
        },
    },
]


SCENARIOS = [
    {
        "id": "E1_calibration",
        "title": "E1-0 — Kiểm tra khoảng cách và hiệu chuẩn",
        "objective": "Kiểm tra ảnh màu–độ sâu, độ ổn định khoảng cách với người đứng yên và cách đo độc lập.",
        "recommended_repetitions": 3,
        "minimum_repetitions": 3,
        "maximum_repetitions": 3,
        "auto_queue_enabled": False,
        "duration_s": 60,
        "auto_min_target_presence_ratio": 0.7,
        "suggested_walking_speed_mps": 0.0,
        "variant_hint": "cal_3muc_1p0_1p4_2p0",
        "preparation": [
            "Đỗ robot trên sàn phẳng, giữ robot đứng yên và dùng cùng một người/mục tiêu.",
            "Chuẩn bị thước laser hoặc mốc sàn đã đo độc lập; xác định rõ điểm tham chiếu trên người.",
            "Dọn trống vùng xung quanh robot và giữ nút dừng khẩn cấp trong tầm với.",
            "Ghi điều kiện ánh sáng, khoảng cách tham chiếu và xác nhận ảnh màu/độ sâu không bị mất khung.",
        ],
        "measurement_procedure": [
            "Giao diện tự chuyển qua các mốc camera–người khoảng 1,0 m; 1,4 m; 2,0 m, mỗi mốc giữ 15 giây và lặp ba lượt.",
            "Khi dòng hướng dẫn đổi mốc, di chuyển người tới dấu sàn đã đo độc lập rồi đứng yên đến hết đếm ngược.",
            "Robot được khóa đứng yên trong phần hiệu chuẩn; không cần bấm nút ghi hay đánh dấu sự kiện.",
            "Các giá trị 1,0/1,4/2,0 m là mốc bố trí; không được coi là khoảng cách chuẩn nếu chưa đo độc lập.",
        ],
        "ground_truth_method": "Khoảng cách chuẩn phải đến từ thước laser/mốc đo ngoài, không lấy lại từ D435. Ghi rõ phép đo là tâm camera–điểm trên người hay mép robot–người.",
        "operator_steps": [
            "Đứng yên tại ba mốc khoảng cách 1,0; 1,4; 2,0 m.",
            "Mỗi mốc giữ khoảng 15 giây và ghi giá trị chuẩn độc lập.",
            "Đây là dữ liệu hiệu chuẩn, không gộp vào đánh giá người cắt ngang/tiến lại gần.",
        ],
        "required_events": ["scenario_start", "calibration_point", "scenario_end"],
        "metrics": ["trung vị độ sâu vùng quan tâm", "độ phân tán khoảng cách", "tỷ lệ vùng đo rỗng", "tỷ lệ số đo độ sâu bằng 0", "tốc độ khung hình"],
    },
    {
        "id": "E1_C1_crossing_visible",
        "title": "C1-1A — Người cắt ngang, mục tiêu vẫn được theo dõi",
        "scenario_action": "crossing_no_loss",
        "objective": (
            "Đo nhiễu khoảng cách khi người hỗ trợ đi qua trước mục tiêu nhưng hệ thống vẫn theo dõi được mục tiêu. "
            "Robot khóa đứng yên; cùng dữ liệu RGB-D sẽ được phát lại qua P gốc, P bỏ mẫu 0 và P+C1."
        ),
        "recommended_repetitions": 5,
        "minimum_repetitions": 2,
        "maximum_repetitions": 5,
        "development_repetitions_per_condition": 1,
        "duration_s": 25,
        "auto_action_start_s": 5,
        "auto_action_end_s": 12,
        "auto_start_distance_m": 2.2,
        "auto_min_target_presence_ratio": 0.25,
        "auto_queue_enabled": True,
        "auto_conditions": [
            {"variant": "partial_90deg_0p4mps_trai_phai", "walking_speed_mps": 0.4,
             "crossing_angle_deg": 90.0, "crossing_direction": "trái sang phải"},
            {"variant": "partial_90deg_0p4mps_phai_trai", "walking_speed_mps": 0.4,
             "crossing_angle_deg": 90.0, "crossing_direction": "phải sang trái"},
        ],
        "motion_inhibited": True,
        "record_shadow_controller": True,
        "c1_capture_only": True,
        "requires_rgbd_recording": True,
        "offline_comparison_profiles": [
            "A: P baseline zero-fallback (chỉ chạy nếu tái tạo đúng mã gốc)",
            "B: P loại mẫu depth 0/không hợp lệ",
            "C: P + C1-v1 kiểm tra bước nhảy khoảng cách trong replay ngoại tuyến",
        ],
        "allow_dry_run_capture": True,
        "crowd_count": 2,
        "target_role": "stationary_tracked_person",
        "occluder_role": "partial_crossing_helper",
        "variant_hint": "C1_muc_tieu_2p2m_che_mot_phan",
        "preparation": [
            "Cần hai người: mục tiêu đã đăng ký đứng yên ở camera–ROI 2,20 m; người hỗ trợ đi qua phía trước theo vạch sàn đã đánh dấu.",
            "Đặt đường người hỗ trợ gần camera hơn mục tiêu (khoảng 1,9–2,0 m), để đi qua ROI nhưng chỉ che một phần. Dùng cùng người, đường đi và tốc độ 0,40 m/s; đổi chiều theo hướng hiện trên giao diện.",
            "Robot bị khóa lệnh chuyển động trong mọi lượt. Lượt này lưu RGB-D và lệnh P giả lập; C1 được so sánh ngoại tuyến sau khi thu.",
            "Bật lưu RGB-D trước khi mở ứng dụng. Rosbag màu–độ sâu dùng để rà lại diễn biến; video/đo độc lập chỉ cần nếu muốn báo sai số khoảng cách tuyệt đối.",
        ],
        "measurement_procedure": [
            "Đứng ở mốc camera–ROI 2,20 m; chờ 10 khung hình liên tiếp trong ±0,05 m rồi đứng yên ghi nền 5 giây.",
            "Khi giao diện báo BẮT ĐẦU CẮT NGANG, người hỗ trợ đi q