Warning: truncated output (original token count: 41846)
Total output lines: 3452

#!/usr/bin/env python3

import cv2
import hashlib
import importlib.metadata
import json
import math
import os
import sys
import numpy as np
import torch
import pyrealsense2 as rs
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from ultralytics import YOLO
from insightface.app import FaceAnalysis
import pygame
import time
import mediapipe as mp
from collections import deque
import tf
from tf.transformations import euler_from_quaternion
import matplotlib.pyplot as plt
import threading
import queue
import subprocess
from pathlib import Path as FilePath
import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped
from experiment_logger import ExperimentLogger, NullExperimentLogger
from c1_range_integrity import C1RangeIntegrityGate, C1_VERSION
from experiment_protocol import (
    AUTO_MIN_FRAME_RATE_HZ,
    AUTO_MIN_ODOMETRY_RATE_HZ,
    AUTO_MIN_VALID_ROI_RATIO,
    E1_LIVE_SCENARIO_IDS,
    effective_linear_speed_caps,
    get_configuration,
    get_scenario,
)
from research_protocol import SOURCE_VERSION_PATHS
from research_ui import ResearchPanel

# PyQt5 imports
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QLabel,
    QPushButton, QFrame, QSizePolicy, QStatusBar, QMessageBox, QTabWidget, QScrollArea,
    QSplitter,
)
from PyQt5.QtGui import QImage, QPixmap, QFont, QColor
from PyQt5.QtCore import Qt, QTimer, QPointF
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas

# --- Constants ---
# The experimental setpoint is the camera-to-target distance used by the
# original controller.  The camera is mounted at the rear edge, centred on the
# robot longitudinal axis, and points 30 degrees down.  The corresponding
# MiR-front-edge gap is logged separately for safety/geometry analysis.
ROBOT_LENGTH_M = float(os.environ.get('ROBOT_LENGTH_M', '0.89'))
CAMERA_HEIGHT_M = float(os.environ.get('CAMERA_HEIGHT_M', '1.80'))
CAMERA_PITCH_DEG = float(os.environ.get('CAMERA_PITCH_DEG', '30.0'))
CAMERA_FPS = max(5, int(os.environ.get('CAMERA_FPS', '30')))
DESIRED_CAMERA_DISTANCE_M = float(
    os.environ.get('DESIRED_CAMERA_DISTANCE_M', '1.40')
)

# Backward-compatible names used by the existing controller/log analyzer.
DESIRED_DISTANCE = DESIRED_CAMERA_DISTANCE_M
DISTANCE_TOLERANCE = 0.03  # ±3cm tolerance at the camera target distance
MIN_DISTANCE = 0.5  # minimum camera-to-target distance
MAX_SPEED = 1.8
ANGULAR_SPEED = 1.5
DISTANCE_SMOOTHING = 5  # number of samples for moving average
GESTURE_CONFIRM_FRAMES_STOP = 5  # frames for stop gesture
GESTURE_CONFIRM_FRAMES_FOLLOW = 10  # frames for follow gesture
GESTURE_CONFIRM_FRAMES_PARKING = 20  # frames for parking gesture
FACE_DISTANCE_THRESHOLD = 0.4
DELAY_TIME = 3  # seconds before alert
GOAL_DISTANCE_THRESHOLD = 2.5  # meters for gesture-based goal


def camera_point_to_robot_geometry(point_m):
    """Convert a RealSense point (x-right, y-down, z-forward) to robot geometry.

    The camera optical centre is the origin of ``point_m``.  With the camera
    centred at the rear edge and pitched down, ``forward_from_camera_m`` is the
    horizontal distance in the robot-forward direction.  Subtracting the
    nominal MiR body length gives the gap from the robot front edge to the
    observed target point.
    """
    camera_x_m, camera_y_m, camera_z_m = [float(value) for value in point_m]
    pitch_rad = np.deg2rad(CAMERA_PITCH_DEG)
    forward_from_camera_m = (
        camera_z_m * np.cos(pitch_rad) - camera_y_m * np.sin(pitch_rad)
    )
    lateral_from_center_m = -camera_x_m
    height_m = (
        CAMERA_HEIGHT_M
        - camera_z_m * np.sin(pitch_rad)
        - camera_y_m * np.cos(pitch_rad)
    )
    return {
        'camera_x_m': camera_x_m,
        'camera_y_m': camera_y_m,
        'camera_z_m': camera_z_m,
        'forward_from_camera_m': float(forward_from_camera_m),
        'front_gap_m': float(forward_from_camera_m - ROBOT_LENGTH_M),
        'lateral_offset_m': float(lateral_from_center_m),
        'target_height_m': float(height_m),
    }


# --- ROS Setup ---

# ============================================================================
# Robot IP already set by run_mir.sh via environment variable
print("=" * 70)
print("🤖 MiR ROBOT PERSON FOLLOWER - STARTING")
print("=" * 70)

# Get robot IP from environment (set by run_mir.sh)
robot_ip = os.environ.get('ROBOT_IP', '192.168.12.20')

# Create QApplication for GUI
app = QApplication(sys.argv)
app.setApplicationName("Robot MiR — Theo dõi người")

print(f"📡 Robot IP: {robot_ip}")
print(f"🔗 ROS Master: http://localhost:11311 (container)")
print("=" * 70)

# ============================================================================
# CONTINUE WITH ORIGINAL ROS INIT BELOW
# ============================================================================

rospy.init_node('mir_follower')
cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)

# Keep startup/device metadata in memory. A run directory is created only after
# the operator starts a measurement, so opening the application does not leave
# empty or unspecified experiment folders.
experiment_log_root = FilePath(
    os.environ.get('EXPERIMENT_LOG_ROOT', '/app/experiments/logs')
) / 'four_studies'
control_mode = os.environ.get('MIR_CONTROL_MODE', 'live').strip().lower()
if control_mode not in {'live', 'dry_run', 'pilot', 'log_only'}:
    print(f"Unknown MIR_CONTROL_MODE={control_mode!r}; falling back to live")
    control_mode = 'live'

experiment_capture_active = False
research_motion_event_state = {}
active_research_panel = None
experiment_logger = NullExperimentLogger(metadata={
    'application': 'Robot MiR — Theo dõi người',
    'robot_model': 'MiR100',
    'camera_requested': {
        'color': '640x480 BGR8',
        'depth': '640x480 Z16',
        'fps': CAMERA_FPS,
        'alignment': 'depth aligned to color',
        'mount_position': 'rear_edge_centerline',
        'height_m': CAMERA_HEIGHT_M,
        'pitch_down_deg': CAMERA_PITCH_DEG,
        'rear_offset_m': 0.0,
    },
    'controller_parameters': {
        **get_configuration('p_tapered').get('controller', {}),
        'profile_id': 'p_tapered',
        'distance_reference': 'RealSense optical center to target ROI point',
        'desired_camera_distance_m': DESIRED_CAMERA_DISTANCE_M,
        'robot_length_m': ROBOT_LENGTH_M,
        'camera_height_m': CAMERA_HEIGHT_M,
        'camera_pitch_down_deg': CAMERA_PITCH_DEG,
        'distance_tolerance_m': DISTANCE_TOLERANCE,
        'distance_tolerance_behavior': (
            'publish_zero_linear_and_angular_velocity_inside_deadband'
        ),
        'minimum_distance_m': MIN_DISTANCE,
        'distance_history_samples': DISTANCE_SMOOTHING,
        'command_linear_clip_mps': MAX_SPEED,
        'effective_linear_cap_mps': 0.35,
        'command_angular_clip_rps': ANGULAR_SPEED,
        'roi_valid_range_m': [0.3, 6.0],
        'empty_roi_value_m': 0.0,
        'zero_depth_history_policy': 'ignored_by_p_tapered_fail_safe',
    },
    'measurement_note': (
        'distance_smoothed_m is the camera-to-target distance used by the '
        'controller; front-edge gap is logged separately from deprojected '
        'geometry. ground_truth_distance_m remains optional for independent annotation.'
    ),
})

def start_scenario_logger(run_info):
    """Create the isolated log directory for one operator-started measurement."""
    global experiment_logger

    previous_logger = experiment_logger
    inherited_metadata = {}
    if hasattr(previous_logger, 'metadata'):
        for key in (
            'application',
            'robot_model',
            'camera_requested',
            'controller_parameters',
            'runtime',
            'camera',
            'environment',
            'measurement_note',
            'rgbd_recording',
        ):
            if key in previous_logger.metadata:
                inherited_metadata[key] = previous_logger.metadata[key]
        previous_logger.close('idle_logger_replaced')

    scenario = get_scenario(run_info['scenario_id'])
    config = get_configuration(run_info['config_id'])
    configured_speed_cap = run_info.get('trial_speed_cap_mps')
    effective_forward_cap, effective_reverse_cap = effective_linear_speed_caps(
        config.get('controller', {}), configured_speed_cap
    )
    variant = run_info.get('variant', 'unspecified')
    repeat_id = int(run_info.get('repeat_id', 1))
    timestamp = time.strftime('%Y%m%d_%H%M%S')
    run_id = f"{timestamp}_{config['id']}_{scenario['id']}_{variant}_r{repeat_id:02d}"
    project_root = FilePath(__file__).resolve().parents[1]
    source_hashes = {}
    for relative_path in SOURCE_VERSION_PATHS:
        file_path = project_root / relative_path
        if file_path.is_file():
            digest = hashlib.sha256()
            with file_path.open('rb') as source_file:
                for chunk in iter(lambda: source_file.read(1024 * 1024), b''):
                    digest.update(chunk)
            source_hashes[relative_path] = digest.hexdigest()
    weights_path = project_root / 'assets/models/yolo11s.pt'
    weights_sha256 = ''
    if weights_path.is_file():
        digest = hashlib.sha256()
        with weights_path.open('rb') as weights_file:
            for chunk in iter(lambda: weights_file.read(1024 * 1024), b''):
                digest.update(chunk)
        weights_sha256 = digest.hexdigest()
    try:
        git_commit = subprocess.run(
            ['git', '-C', str(project_root), 'rev-parse', 'HEAD'],
            check=True, capture_output=True, text=True, timeout=2,
        ).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        git_commit = ''
    inherited_metadata.update({
        'software_snapshot': {
            'git_commit': git_commit,
            'git_commit_available': bool(git_commit),
            'source_sha256': source_hashes,
            'yolo_weights_path': str(weights_path),
            'yolo_weights_sha256': weights_sha256,
        },
        'source': run_info.get('source', 'real'),
        'operator_id': run_info.get('operator_id', ''),
        'operator_notes': run_info.get('operator_notes', ''),
        'environment_id': run_info.get('environment_id', ''),
        'robot_instance_id': run_info.get('robot_instance_id', ''),
        'fixed_lab_setup': run_info.get('fixed_lab_setup', {}),
        'safety_check_source': run_info.get('safety_check_source', ''),
        'speed_target_mps': run_info.get('speed_target_mps', ''),
        'trial_speed_cap_mps': configured_speed_cap if configured_speed_cap is not None else '',
        'speed_cap_applied_mps': configured_speed_cap if configured_speed_cap is not None else '',
        'payload_kg': run_info.get('payload_kg', ''),
        'payload_position': run_info.get('payload_position', ''),
        'robot_firmware': run_info.get('robot_firmware', ''),
        'floor_type': run_info.get('floor_type', ''),
        'battery_soc_pct': run_info.get('battery_soc_pct', ''),
        'scenario_id': scenario['id'],
        'scenario_action': scenario.get('scenario_action', ''),
        'target_role': run_info.get('target_role', ''),
        'occluder_role': run_info.get('occluder_role', ''),
        'motion_inhibited_by_protocol': bool(
            run_info.get('motion_inhibited_by_protocol', False)
        ),
        'scenario_variant': variant,
        'repeat_id': repeat_id,
        'block_id': run_info.get('block_id', ''),
        'collection_stage': run_info.get('collection_stage', ''),
        'data_partition': run_info.get('data_partition', 'unspecified'),
        'research_study_id': run_info.get('research_study_id', ''),
        'research_study_title': run_info.get('research_study_title', ''),
        'research_phase': run_info.get('research_phase', ''),
        'research_profile_id': run_info.get('research_profile_id', ''),
        'research_profile_implemented': run_info.get('research_profile_implemented', ''),
        'research_condition_id': run_info.get('research_condition_id', ''),
        'odom_event_detection': {
            'brake_start_speed_drop_mps': 0.02,
            'brake_start_speed_drop_fraction': 0.05,
            'robot_rest_linear_speed_mps': 0.02,
            'robot_rest_angular_speed_rps': 0.02,
            'robot_rest_stable_duration_s': 0.5,
            'resume_motion_speed_mps': 0.03,
            'status': 'initial thresholds; confirm against G0 noise and external video before G3',
        },
        'participant_code': run_info.get('participant_code', ''),
        'consent_checked': bool(run_info.get('consent_checked', False)),
        'sync_preflight_checked': bool(run_info.get('sync_preflight_checked', False)),
        'reference_ready': bool(run_info.get('reference_ready', False)),
        'safety_checked': bool(run_info.get('safety_checked', False)),
        'preflight_checklist': run_info.get('preflight_checklist', []),
        'scenario_definition': scenario,
        'configuration_definition': config,
        'controller_profile_id': config.get('controller', {}).get('profile_id', config['id']),
        'controller_parameters': {
            **inherited_metadata.get('controller_parameters', {}),
            **config.get('controller', {}),
            'distance_reference': 'RealSense optical center to target ROI point',
            'desired_camera_distance_m': DESIRED_CAMERA_DISTANCE_M,
            'distance_tolerance_m': DISTANCE_TOLERANCE,
            'minimum_distance_m': MIN_DISTANCE,
            'distance_history_samples': DISTANCE_SMOOTHING,
            'command_linear_clip_mps': MAX_SPEED,
            'effective_linear_cap_mps': effective_forward_cap,
            'effective_reverse_cap_mps': effective_reverse_cap,
            'trial_speed_cap_mps': configured_speed_cap,
            'command_angular_clip_rps': ANGULAR_SPEED,
        },
        'c1_range_integrity': (
            {
                'version': C1_VERSION,
                'max_relative_range_rate_mps': 0.75,
                'depth_error_fraction': 0.04,
                'minimum_jump_m': 0.08,
                'maximum_frame_gap_s': 0.50,
                'response': 'reject_sample_and_zero_command_for_frame',
            }
            if config.get('controller', {}).get('c1_range_integrity_gate')
            else None
        ),
        'crossing_command_capture': (
            'shadow_controller_command_only; protocol locks published robot velocity to zero'
            if scenario.get('motion_inhibited') else 'published controller command'
        ),
        'ground_truth_ready': bool(run_info.get('ground_truth_ready', False)),
        'safety_check_source': run_info.get('safety_check_source', ''),
        'live_pilot_completed': bool(run_info.get('live_pilot_completed', False)),
        'participant_height_m': run_info.get('participant_height_m', ''),
        'walking_speed_mps': run_info.get('walking_speed_mps', ''),
        'crossing_speed_mps': run_info.get('crossing_speed_mps', ''),
        'walking_speed_value_type': run_info.get('walking_speed_value_type', 'planned_or_estimated'),
        'crossing_angle_deg': run_info.get('crossing_angle_deg', ''),
        'crossing_direction': run_info.get('crossing_direction', ''),
        'crowd_count': run_info.get('crowd_count', ''),
        'c1_capture_only': bool(run_info.get('c1_capture_only', False)),
        'g0_rgbd_test_requested': bool(run_info.get('g0_rgbd_test_requested', False)),
        'rgbd_capture_required': bool(run_info.get('rgbd_capture_required', False)),
        'rgbd_capture_active_at_start': bool(run_info.get('rgbd_capture_active', False)),
        'rgbd_session_path': run_info.get('rgbd_session_path', ''),
        'offline_comparison_profiles': run_info.get('offline_comparison_profiles', []),
        'replay_profile_ids': run_info.get('replay_profile_ids', []),
        'replay_status': run_info.get('replay_status', 'not_planned'),
        'replay_source_capture_id': run_info.get('replay_source_capture_id', ''),
        'replay_outputs_expected': run_info.get('replay_outputs_expected', 0),
        'paired_profile_id': run_info.get('paired_profile_id', ''),
        'pair_order': run_info.get('pair_order', ''),
        'within_block_order': run_info.get('within_block_order', ''),
        'profile_order': run_info.get('profile_order', []),
        'requires_independent_reference': bool(run_info.get('requires_independent_reference', False)),
        'continuous_independent_reference_required': bool(
            run_info.get('continuous_independent_reference_required', False)
        ),
        'independent_reference_channels': run_info.get(
            'independent_reference_channels', []
        ),
        'held_out_45_complete': bool(run_info.get('held_out_45_complete', False)),
        'c1_freeze_confirmed': bool(run_info.get('c1_freeze_confirmed', False)),
        'c1_freeze_id': run_info.get('c1_freeze_id', ''),
        'ground_truth_source_planned': run_info.get('ground_truth_source', ''),
        'ground_truth_definition_planned': run_info.get('ground_truth_definition', ''),
        'rgbd_segment_start_unix': time.time(),
        'auto_sequence': bool(run_info.get('auto_sequence', False)),
        'research_session_managed': bool(run_info.get('research_session_managed', False)),
        'research_session_id': run_info.get('research_session_id', ''),
        'research_campaign': run_info.get('research_campaign', ''),
        'research_task_id': run_info.get('research_task_id', ''),
        'research_task_index': run_info.get('research_task_index', ''),
        'research_task_count': run_info.get('research_task_count', ''),
        'research_task_retry_of': run_info.get('research_task_retry_of', ''),
        'research_task_spec': run_info.get('research_task_spec', {}),
        'research_session_snapshot_sha256': run_info.get('research_session_snapshot_sha256', ''),
        'auto_task_id': run_info.get('auto_task_id', ''),
        'auto_attempt': run_info.get('auto_attempt', 0),
        'auto_duration_s': run_info.get('auto_duration_s', ''),
        'auto_nominal_distance_m': run_info.get('auto_nominal_distance_m', ''),
        'auto_occlusion_duration_s': run_info.get('auto_occlusion_duration_s', ''),
        'paper_metrics_ready': False,
        'paper_metrics_note': (
            'Independent continuous camera-to-person ground truth must be annotated/synchronized separately.'
        ),
    })
    run_logger = ExperimentLogger(
        root=str(experiment_log_root),
        run_id=run_id,
        config_name=config['id'],
        scenario=f"{scenario['id']}_{variant}",
        control_mode=control_mode,
        metadata=inherited_metadata,
    )
    if not run_logger.enabled:
        run_logger.close('logging_start_failed')
        experiment_logger = NullExperimentLogger(metadata=inherited_metadata)
        return run_logger
    experiment_logger = run_logger
    experiment_logger.log_event(
        'scenario_start',
        'Automated protocol started' if run_info.get('auto_sequence') else 'Operator started a protocol run',
        {
            'scenario_id': scenario['id'],
            'variant': variant,
            'repeat_id': repeat_id,
            'config_id': config['id'],
            'operator_id': run_info.get('operator_id', ''),
            'ros_time_s': rospy.get_time(),
        },
    )
    return experiment_logger


def odometry_callback(message):
    """Persist the raw /odom stream and retain its latest sample for frame logs."""
    if not experiment_capture_active:
        return
    try:
        host_receive_monotonic_ns = time.monotonic_ns()
        orientation = message.pose.pose.orientation
        yaw = euler_from_quaternion((orientation.x, orientation.y, orientation.z, orientation.w))[2]
        stamp_s = message.header.stamp.to_sec() if message.header.stamp else rospy.get_time()
        linear = message.twist.twist.linear
        angular = message.twist.twist.angular
        speed_mps = math.hypot(float(linear.x), float(linear.y))
        angular_speed_rps = abs(float(angular.z))
        experiment_logger.log_odom(
            ros_time_s=rospy.get_time(),
            odom_stamp_s=stamp_s,
            x_m=message.pose.pose.position.x,
            y_m=message.pose.pose.position.y,
            z_m=message.pose.pose.position.z,
            yaw_rad=yaw,
            linear_x_mps=linear.x,
            linear_y_mps=linear.y,
            linear_z_mps=linear.z,
            angular_z_rps=angular.z,
            host_receive_monotonic_ns=host_receive_monotonic_ns,
        )
        state = research_motion_event_state
        if state and state.get('run_id') == experiment_logger.run_id:
            stop_ns = state.get('stop_command_ns')
            pre_stop_speed = state.get('pre_stop_speed_mps') or 0.0
            if stop_ns:
                if pre_stop_speed > 0.05:
                    drop_threshold = max(0.02, pre_stop_speed * 0.05)
                    if (
                        not state.get('brake_start_logged')
                        and speed_mps <= pre_stop_speed - drop_threshold
                    ):
                        experiment_logger.log_event(
                            'brake_start',
                            'Odometry speed crossed the predeclared deceleration threshold after stop command',
                            {
                                'source': 'odom_threshold',
                                'speed_mps': speed_mps,
                                'pre_stop_speed_mps': pre_stop_speed,
                                'drop_threshold_mps': drop_threshold,
                            },
                            ros_time_s=rospy.get_time(),
                            host_monotonic_ns=host_receive_monotonic_ns,
                        )
                        state['brake_start_logged'] = True
                if speed_mps <= 0.02 and angular_speed_rps <= 0.02:
                    if state.get('rest_since_ns') is None:
                        state['rest_since_ns'] = host_receive_monotonic_ns
                    elif (
                        not state.get('robot_rest_logged')
                        and host_receive_monotonic_ns - state['rest_since_ns'] >= 500_000_000
                    ):
                        experiment_logger.log_event(
                            'robot_rest',
                            'Odometry stayed below the rest threshold for 0.5 s',
                            {
                                'source': 'odom_threshold',
                                'linear_speed_threshold_mps': 0.02,
                                'angular_speed_threshold_rps': 0.02,
                                'stable_duration_s': 0.5,
                            },
                            ros_time_s=rospy.get_time(),
                            host_monotonic_ns=host_receive_monotonic_ns,
                        )
                        state['robot_rest_logged'] = True
                        if active_research_panel is not None:
                            active_research_panel.automatic_odom_event.emit('robot_rest')
                else:
                    state['rest_since_ns'] = None
            resume_ns = state.get('resume_command_ns')
            if resume_ns and not state.get('resume_motion_logged') and speed_mps > 0.03:
                experiment_logger.log_event(
                    'resume_motion',
                    'Odometry first exceeded the motion threshold after resume command',
                    {
                        'source': 'odom_threshold',
                        'speed_mps': speed_mps,
                        'motion_threshold_mps': 0.03,
                        'resume_command_monotonic_ns': resume_ns,
                    },
                    ros_time_s=rospy.get_time(),
                    host_monotonic_ns=host_receive_monotonic_ns,
                )
                state['resume_motion_logged'] = True
            state['last_speed_mps'] = speed_mps
            state['last_angular_speed_rps'] = angular_speed_rps
    except Exception as exc:
        experiment_logger.log_event('odometry_error', str(exc))


rospy.Subscriber('/odom', Odometry, odometry_callback, queue_size=100)
experiment_logger.log_event('ros_ready', 'ROS node and /odom logger ready')

# --- Model Initialization ---
device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
print(f"Thiết bị suy luận đang dùng: {device}")
runtime_metadata = {
    'inference_device': str(device),
    'cuda_available': bool(torch.cuda.is_available()),
    'torch_version': torch.__version__,
    'cuda_version': torch.version.cuda,
    'python_version': sys.version.split()[0],
    'ros_distro': os.environ.get('ROS_DISTRO', ''),
    'docker_image_tag': os.environ.get('MIR_FOLLOWER_IMAGE_TAG', ''),
    'ubuntu_release': {},
    'package_versions': {},
}
try:
    with open('/etc/os-release', encoding='utf-8') as release_file:
        for line in release_file:
            key, separator, value = line.strip().partition('=')
            if separator and key in {'NAME', 'VERSION_ID', 'PRETTY_NAME'}:
                runtime_metadata['ubuntu_release'][key.lower()] = value.strip('"')
except OSError:
    pass
for package_name in (
    'ultralytics', 'mediapipe', 'insightface', 'onnxruntime-gpu',
    'pyrealsense2', 'opencv-python', 'numpy',
):
    try:
        runtime_metadata['package_versions'][package_name] = importlib.metadata.version(package_name)
    except importlib.metadata.PackageNotFoundError:
        runtime_metadata['package_versions'][package_name] = 'not-installed'
if torch.cuda.is_available():
    runtime_metadata['gpu_name'] = torch.cuda.get_device_name(0)
    runtime_metadata['gpu_total_memory_bytes'] = torch.cuda.get_device_properties(0).total_memory
experiment_logger.update_metadata(runtime=runtime_metadata)
yolo_model = YOLO("/app/assets/models/yolo11s.pt").to(device)

# Initialize FaceAnalysis
face_app = FaceAnalysis(name="buffalo_s", allowed_modules=['detection', 'recognition'])
face_app.prepare(ctx_id=0 if torch.cuda.is_available() else -1, det_size=(640, 640))

# --- MediaPipe Hands ---
mp_hands = mp.solutions.hands
hands = mp_hands.Hands(max_num_hands=2, min_detection_confidence=0.5)
mp_drawing = mp.solutions.drawing_utils

# --- RealSense Setup ---
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, CAMERA_FPS)
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, CAMERA_FPS)
rgbd_recording_enabled = os.environ.get('EXPERIMENT_RECORD_RGBD', '0').strip().lower() in {
    '1', 'true', 'yes', 'on'
}
rgbd_recording_path = ''
rgbd_recorder = None
try:
    profile = pipeline.start(config)
except Exception as exc:
    experiment_logger.log_event('camera_start_error', repr(exc))
    experiment_logger.close('camera_start_error')
    raise
color_sensor = profile.get_device().first_color_sensor()
color_sensor.set_option(rs.option.enable_auto_exposure, 1)  # Bật auto-exposure
color_sensor.set_option(rs.option.enable_auto_white_balance, 1)  # Bật auto-white balance
align = rs.align(rs.stream.color)  # Align depth and color streams
os.environ['EXPERIMENT_RECORD_RGBD_ACTIVE'] = '0'
os.environ['EXPERIMENT_RECORD_RGBD_PATH'] = ''
experiment_logger.update_metadata(rgbd_recording={
    'requested': rgbd_recording_enabled,
    'enabled': False,
    'active': False,
    'path': '',
    'scope': 'one rosbag file per measurement run; no RGB-D recording while waiting',
})
try:
    camera_device = profile.get_device()
    experiment_logger.update_metadata(camera={
        'name': camera_device.get_info(rs.camera_info.name),
        'serial_number': camera_device.get_info(rs.camera_info.serial_number),
        'firmware': camera_device.get_info(rs.camera_info.firmware_version),
        'depth_scale_m': camera_device.first_depth_sensor().get_depth_scale(),
        'mount_position': 'rear_edge_centerline',
        'height_m': CAMERA_HEIGHT_M,
        'pitch_down_deg': CAMERA_PITCH_DEG,
        'robot_length_m': ROBOT_LENGTH_M,
    })
    experiment_logger.log_event('camera_ready', 'RealSense pipeline started')
except Exception as exc:
    experiment_logger.log_event('camera_metadata_error', str(exc))

# --- Global Variables ---
person_list = []
target_id = None
target_encodings = []  # List to store three face embeddings
encoding_step = 0  # 0: initial, 1: left, 2: right, 3: done
is_tracking = False
is_recognizing = False
lost_time = None
current_frame = None
distance_history = deque(maxlen=DISTANCE_SMOOTHING)
front_gap_history = deque(maxlen=DISTANCE_SMOOTHING)
gesture_command = None
gesture_frames = 0
current_gesture = None
robot_pose = None  # (x, y, theta)
person_map_pos = None
map_data = None
map_resolution = 0.05
map_origin_x = 0
map_origin_y = 0
last_command_linear_x = 0.0
last_command_angular_z = 0.0
last_command_published = False

# --- Sound Setup ---
pygame.mixer.init()
alert_sound = pygame.mixer.Sound("/app/assets/alert.mp3")
alert_sound.set_volume(0.8)
alert2_sound = pygame.mixer.Sound("/app/assets/alert2.mp3")
alert2_sound.set_volume(0.8)
is_sound_playing = False
is_alert2_playing = False

# --- TF Listener ---
tf_listener = tf.TransformListener()

# Queue for thread-safe communication
map_queue = queue.Queue()

class MapCanvas(FigureCanvas):
    def __init__(self, parent=None, width=5, height=4, dpi=100):
        self.fig, self.ax = plt.subplots(figsize=(width, height), dpi=dpi)
        self.fig.patch.set_facecolor('#e0e0e0')  # Màu nền xám
        self.ax.set_facecolor('#e0e0e0')
        super().__init__(self.fig)
        self.setParent(parent)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.updateGeometry()

        # Variables for zoom and pan
        self.current_xlim = None
        self.current_ylim = None
        self.panning = False
        self.pan_start = None
        self.app = parent

        # Connect events
        self.mpl_connect('scroll_event', self.on_scroll)
        self.mpl_connect('button_press_event', self.on_button_press)
        self.mpl_connect('motion_notify_event', self.on_motion)
        self.mpl_connect('button_release_event', self.on_button_release)

    def draw_map(self):
        global map_data, map_resolution, map_origin_x, map_origin_y, robot_pose, person_map_pos
        if map_data is None or map_resolution == 0:
            return
        try:
            self.ax.clear()
            self.ax.set_aspect('equal')
            self.ax.imshow(map_data, cmap='gray', origin='lower', extent=[0, map_data.shape[1], 0, map_data.shape[0]])

            # Draw robot
            if robot_pose:
                robot_width_px = 0.88 / map_resolution
                robot_length_px = 0.55 / map_resolution

                map_x = (robot_pose[0] - map_origin_x) / map_resolution
                map_y = (robot_pose[1] - map_origin_y) / map_resolution

                rect = plt.Rectangle((map_x - robot_width_px / 2, map_y - robot_length_px / 2),
                                     robot_width_px, robot_length_px,
                                     angle=np.degrees(robot_pose[2]), rotation_point='center', color='#3498db',
                                     alpha=0.8)
                self.ax.add_patch(rect)

                arrow_length = robot_length_px * 0.8
                dx = arrow_length * np.cos(robot_pose[2])
                dy = arrow_length * np.sin(robot_pose[2])
                self.ax.arrow(map_x, map_y, dx, dy, head_width=robot_width_px * 0.4, head_length=robot_length_px * 0.3,
                              fc='red', ec='red')

            # Draw person
            if person_map_pos and is_tracking and not self.app.is_moving_to_goal:
                px = (person_map_pos[0] - map_origin_x) / map_resolution
                py = (person_map_pos[1] - map_origin_y) / map_resolution
                self.ax.plot(px, py, 'go', markersize=10)

                if robot_pose:
                    rx = (robot_pose[0] - map_origin_x) / map_resolution
                    ry = (robot_pose[1] - map_origin_y) / map_resolution
                    self.ax.plot([rx, px], [ry, py], 'g--', linewidth=1)

            # Draw goal
            if self.app.goal_position and self.app.is_moving_to_goal:
                gx = (self.app.goal_position[0] - map_origin_x) / map_resolution
                gy = (self.app.goal_position[1] - map_origin_y) / map_resolution
                self.ax.plot(gx, gy, 'ro', markersize=10)

            # Draw path
            if self.app.path_points and self.app.is_moving_to_goal:
                path_x = [(x - map_origin_x) / map_resolution for x, y in self.app.path_points]
                path_y = [(y - map_origin_y) / map_resolution for x, y in self.app.path_points]
                self.ax.plot(path_x, path_y, 'b-', linewidth=1)

            # Draw parking spot
            if self.app.parking_position:
                grid_x = (self.app.parking_position[0] - map_origin_x) / map_resolution
                grid_y = (self.app.parking_position[1] - map_origin_y) / map_resolution
                self.ax.plot(grid_x, grid_y, 'yo', markersize=10)
                if self.app.parking_orientation:
                    quaternion = (0, 0, self.app.parking_orientation[0], self.app.parking_orientation[1])
                    euler = euler_from_quaternion(quaternion)
                    yaw = euler[2]
                    arrow_length = 10
                    dx = arrow_length * np.cos(yaw)
                    dy = arrow_length * np.sin(yaw)
                    self.ax.arrow(grid_x, grid_y, dx, dy, head_width=5, head_length=5, fc='yellow', ec='yellow')

            # Draw rotation target
            if self.app.rotation_target:
                rx = (self.app.rotation_target[0] - map_origin_x) / map_resolution
                ry = (self.app.rotation_target[1] - map_origin_y) / map_resolution
                self.ax.plot(rx, ry, 'r*', markersize=15)
                if robot_pose:
                    rxx = (robot_pose[0] - map_origin_x) / map_resolution
                    ryy = (robot_pose[1] - map_origin_y) / map_resolution
                    self.ax.plot([rxx, rx], [ryy, ry], 'r-', linewidth=2)
                    # Draw arrow
                    angle = np.arctan2(ry - ryy, rx - rxx)
                    arrow_length = 20
                    dx = arrow_length * np.cos(angle)
                    dy = arrow_length * np.sin(angle)
                    self.ax.arrow(rxx, ryy, dx, dy, head_width=10, head_length=10, fc='red', ec='red')

            # Zoom and pan logic
            if gesture_command == "stop":
                if self.current_xlim is None or self.current_ylim is None:
                    self.current_xlim = [0, map_data.shape[1]]
                    self.current_ylim = [0, map_data.shape[0]]
            else:
                if gesture_command in ["follow", "parking"] and robot_pose:
                    robot_map_x = (robot_pose[0] - map_…23846 tokens truncated…
        is_crossing_shadow = bool(
            self.experiment_motion_inhibited
            and active_scenario.get('record_shadow_controller', False)
        )

        if self.is_rotating or self.rotation_mode:
            return
        if self.is_moving_to_goal:
            self.status_label.setText("Đang di chuyển đến mục tiêu")
            self.status_label.setStyleSheet("font-size: 12pt; color: blue;")
            self.gesture_label.setText("Cử chỉ: --")
            self.gesture_label.setStyleSheet("font-size: 11pt; color: white;")
            self.send_velocity_command(0, 0)
            return
        if self.is_registering_face and encoding_step in [0, 1, 2]:
            self.send_velocity_command(0, 0)
            return
        if self.is_idle or gesture_command == 'stop':
            self._reset_controller_speed()
            self.send_velocity_command(0, 0)
            if gesture_command == 'stop':
                self.status_label.setText("ĐANG TẠM DỪNG")
                self.status_label.setStyleSheet("font-size: 12pt; color: orange;")
            return

        if gesture_command == 'follow':
            self.gesture_label.setText("Cử chỉ: THEO DÕI (2 ngón)")
            self.gesture_label.setStyleSheet("font-size: 11pt; color: green;")

        if can_calculate_follow:
            cx, _ = target_person['center']
            shadow_linear, angular_z, distance_error = self._calculate_follow_command(
                smoothed_distance, cx, profile
            )
            self.controller_linear_target_mps = float(
                np.clip(
                    float(profile.get('linear_kp_mps_per_m', 0.75)) * distance_error,
                    -effective_linear_speed_caps(
                        profile, self.current_trial_speed_cap_mps
                    )[1],
                    effective_linear_speed_caps(
                        profile, self.current_trial_speed_cap_mps
                    )[0],
                )
                if abs(distance_error) > float(profile.get('deadband_m', DISTANCE_TOLERANCE))
                and smoothed_distance > MIN_DISTANCE else 0.0
            )
            self.controller_linear_limited_mps = shadow_linear
            self.controller_angular_target_rps = angular_z
            if distance_error > float(profile.get('deadband_m', DISTANCE_TOLERANCE)):
                self.status_label.setText("Đang tiến — tốc độ giảm theo sai lệch khoảng cách")
                self.status_label.setStyleSheet("font-size: 12pt; color: green;")
            elif distance_error < -float(profile.get('deadband_m', DISTANCE_TOLERANCE)):
                self.status_label.setText("Đang lùi — tốc độ giảm theo sai lệch khoảng cách")
                self.status_label.setStyleSheet("font-size: 12pt; color: red;")
            else:
                self.status_label.setText("Giữ khoảng cách trong vùng ±3 cm")
                self.status_label.setStyleSheet("font-size: 12pt; color: blue;")
        else:
            self._reset_controller_speed()
            shadow_linear = 0.0
            if self.target_loss_latched:
                self.status_label.setText(
                    f"Mất dấu — dừng; chờ nhận diện ổn định "
                    f"({self.target_reacquisition_stable_frames}/10 khung hình)"
                )
                self.status_label.setStyleSheet("font-size: 12pt; color: red;")
            elif not target_person or not is_tracking:
                self.status_label.setText("Chưa nhận lại đúng mục tiêu — robot dừng")
                self.status_label.setStyleSheet("font-size: 12pt; color: red;")
            elif not distance_sample_valid:
                self.status_label.setText("Độ sâu không hợp lệ — robot dừng an toàn")
                self.status_label.setStyleSheet("font-size: 12pt; color: red;")
            elif c1_active and not controller_sample_accepted:
                self.status_label.setText(
                    "C1 phát hiện mẫu khoảng cách bất thường — tạm giữ lệnh 0"
                )
                self.status_label.setStyleSheet("font-size: 12pt; color: orange;")
            elif raw_distance_too_close:
                self.status_label.setText("Quá gần — dừng robot an toàn")
                self.status_label.setStyleSheet("font-size: 12pt; color: red;")
            elif smoothed_distance is not None and smoothed_distance <= MIN_DISTANCE:
                self.status_label.setText("Quá gần — dừng robot an toàn")
                self.status_label.setStyleSheet("font-size: 12pt; color: red;")

        if self.experiment_motion_inhibited:
            # Crossing trials log the counterfactual controller output while
            # keeping the physical MiR stopped for the entire pass.
            if not (is_crossing_shadow and can_calculate_follow):
                self._reset_controller_speed()
                angular_z = 0.0
            self.send_velocity_command(0, 0, source='protocol_motion_lock')
            if is_crossing_shadow:
                self.status_label.setText(
                    "Robot đang khóa đứng yên — lệnh điều khiển giả lập được ghi riêng"
                )
            return

        self.send_velocity_command(shadow_linear, angular_z)

    def log_experiment_frame(self, color_frame, depth_frame, image):
        """Write one row after perception and command generation for this frame."""
        if not self.experiment_run_active:
            return
        global target_id, person_list, is_tracking, is_recognizing, gesture_command
        profile = self._active_controller_profile()
        target_person = next((p for p in person_list if p['id'] == target_id), None)
        target_stats = target_person.get('roi_stats', {}) if target_person else {}
        camera_depth_smoothed = float(np.mean(distance_history)) if distance_history else ''
        smoothed_front_gap = float(np.mean(front_gap_history)) if front_gap_history else ''
        distance_error = ''
        if camera_depth_smoothed != '':
            distance_error = float(camera_depth_smoothed - DESIRED_DISTANCE)

        if self.is_idle:
            gate_state = 'idle'
        elif self.is_moving_to_goal:
            gate_state = 'goal_navigation'
        elif self.is_rotating:
            gate_state = 'rotating'
        elif not target_person:
            gate_state = 'no_target'
        elif gesture_command == 'stop':
            gate_state = 'stop'
        elif target_stats.get('empty', True):
            gate_state = (
                'zero_fallback'
                if self.controller_zero_fallback_used else 'invalid_depth'
            )
        elif camera_depth_smoothed != '' and camera_depth_smoothed > DESIRED_DISTANCE + DISTANCE_TOLERANCE:
            gate_state = 'forward'
        elif camera_depth_smoothed != '' and camera_depth_smoothed < DESIRED_DISTANCE - DISTANCE_TOLERANCE:
            gate_state = 'backward'
        else:
            gate_state = 'hold'
        c1_active = bool(profile.get('c1_range_integrity_gate', False))
        if (
            c1_active
            and target_person
            and not self.controller_sample_accepted
            and self.c1_decision.get('state') not in {'disabled', 'target_missing'}
        ):
            gate_state = f"c1_{self.c1_decision.get('state', 'rejected')}"

        def frame_value(frame, method_name):
            try:
                return getattr(frame, method_name)()
            except Exception:
                return ''

        detections = []
        for person in person_list:
            x1, y1, x2, y2 = person['box']
            stats = person.get('roi_stats', {})
            detections.append({
                'id': person['id'],
                'bbox': [x1, y1, x2, y2],
                'camera_depth_m': person.get('distance', ''),
                'front_gap_m': stats.get('front_gap_m', ''),
                'lateral_offset_m': stats.get('lateral_offset_m', ''),
                'roi_empty': stats.get('empty', ''),
            })

        image_height, image_width = image.shape[:2]
        target_box = target_person.get('box') if target_person else ('', '', '', '')
        center = target_person.get('center') if target_person else ('', '')
        row = {
            'host_receive_monotonic_ns': getattr(
                self, '_current_frame_receive_monotonic_ns', ''
            ),
            'sensor_clock_domain': getattr(
                self, '_current_sensor_clock_domain', 'unknown'
            ),
            'decision_id': getattr(self, 'current_decision_id', ''),
            'ros_time_s': rospy.get_time(),
            'auto_phase_id': (
                getattr(self.experiment_panel, 'current_phase_id', '')
                if self.experiment_run_active else ''
            ),
            'frame_idx': self.experiment_frame_idx,
            'realsense_frame_number': frame_value(color_frame, 'get_frame_number'),
            'frame_timestamp_ms': frame_value(color_frame, 'get_timestamp'),
            'color_timestamp_ms': frame_value(color_frame, 'get_timestamp'),
            'depth_timestamp_ms': frame_value(depth_frame, 'get_timestamp'),
            'rgbd_aligned': True,
            'image_width': image_width,
            'image_height': image_height,
            'person_count': len(person_list),
            'all_detections_json': json.dumps(detections, ensure_ascii=False, default=str),
            'target_id': target_id or '',
            'target_present': bool(target_person),
            'target_x1': target_box[0],
            'target_y1': target_box[1],
            'target_x2': target_box[2],
            'target_y2': target_box[3],
            'target_center_x': center[0],
            'target_center_y': center[1],
            'roi_sample_count': target_stats.get('sample_count', ''),
            'roi_nonzero_count': target_stats.get('nonzero_count', ''),
            'roi_valid_count': target_stats.get('valid_count', ''),
            'roi_zero_count': target_stats.get('zero_count', ''),
            'roi_out_of_range_count': target_stats.get('out_of_range_count', ''),
            'roi_median_nonzero_m': target_stats.get('median_nonzero_m', ''),
            'roi_median_filtered_m': target_stats.get('median_filtered_m', ''),
            'roi_empty': target_stats.get('empty', ''),
            'depth_zero_ratio': target_stats.get('zero_ratio', ''),
            'geometry_valid_count': target_stats.get('geometry_valid_count', ''),
            'target_camera_x_m': target_stats.get('camera_x_m', ''),
            'target_camera_y_m': target_stats.get('camera_y_m', ''),
            'target_camera_z_m': target_stats.get('camera_z_m', ''),
            'target_forward_from_camera_m': target_stats.get('forward_from_camera_m', ''),
            'target_front_gap_m': target_stats.get('front_gap_m', ''),
            'target_lateral_offset_m': target_stats.get('lateral_offset_m', ''),
            'target_height_m': target_stats.get('target_height_m', ''),
            'distance_history_len': len(distance_history),
            'distance_history_last_m': distance_history[-1] if distance_history else '',
            'camera_depth_smoothed_m': camera_depth_smoothed,
            'front_gap_history_len': len(front_gap_history),
            'front_gap_history_last_m': front_gap_history[-1] if front_gap_history else '',
            'front_gap_smoothed_m': smoothed_front_gap,
            'front_gap_error_m': '',
            # Keep the old columns for analyzer compatibility.  They retain
            # the original camera-distance controller reference.
            'distance_smoothed_m': camera_depth_smoothed,
            'distance_error_m': distance_error,
            'ground_truth_distance_m': '',
            'distance_error_to_ground_truth_m': '',
            'gate_state': gate_state,
            'c1_state': self.c1_decision.get('state', 'disabled') if c1_active else '',
            'c1_sample_accepted': (
                bool(self.controller_sample_accepted) if c1_active else ''
            ),
            'c1_range_delta_m': self.c1_decision.get('delta_m', '') if c1_active else '',
            'c1_allowed_delta_m': (
                self.c1_decision.get('allowed_delta_m', '') if c1_active else ''
            ),
            'gesture_command': gesture_command or '',
            'is_tracking': bool(is_tracking),
            'is_recognizing': bool(is_recognizing),
            'is_idle': bool(self.is_idle),
            'is_moving_to_goal': bool(self.is_moving_to_goal),
            'is_rotating': bool(self.is_rotating),
            'controller_profile_id': profile.get('profile_id', self.active_controller_config_id),
            'distance_sample_valid': self.controller_distance_sample_valid,
            'controller_input_distance_m': self.controller_input_distance_m,
            'controller_input_state': self.controller_input_state,
            'controller_zero_fallback_used': self.controller_zero_fallback_used,
            'controller_requested_linear_x_mps': self.controller_linear_target_mps,
            'controller_rate_limited_linear_x_mps': self.controller_linear_limited_mps,
            'controller_angular_z_rps': self.controller_angular_target_rps,
            'controller_shadow_active': bool(
                self.experiment_motion_inhibited
                and get_scenario(self.current_experiment_scenario_id or '')
                .get('record_shadow_controller', False)
            ),
            'target_loss_latched': bool(self.target_loss_latched),
            'target_reacquisition_stable_frames': self.target_reacquisition_stable_frames,
            'command_linear_x_mps': last_command_linear_x,
            'command_angular_z_rps': last_command_angular_z,
            'command_generated': bool(self.command_generated_this_frame),
            'command_published': bool(last_command_published),
            'control_mode': control_mode,
        }
        experiment_logger.log_frame(row)
        self.experiment_frame_idx += 1

    def update_gui(self):
        if self._closing:
            return
        frame_loop_start_ns = time.monotonic_ns()
        try:
            camera_wait_start_ns = time.monotonic_ns()
            frames = pipeline.wait_for_frames()
            self._current_frame_receive_monotonic_ns = time.monotonic_ns()
            align_start_ns = time.monotonic_ns()
            aligned_frames = align.process(frames)
            align_end_ns = time.monotonic_ns()
            depth_frame = aligned_frames.get_depth_frame()
            color_frame = aligned_frames.get_color_frame()
            if not depth_frame or not color_frame:
                experiment_logger.set_frame_context(None, None, '')
                self._log_timing_stage(
                    'camera_wait', camera_wait_start_ns,
                    self._current_frame_receive_monotonic_ns,
                    'no_complete_rgbd_frame',
                )
                self._log_timing_stage(
                    'rgbd_align', align_start_ns, align_end_ns,
                    'no_complete_rgbd_frame',
                )
                self._log_timing_stage(
                    'frame_acquire', frame_loop_start_ns, time.monotonic_ns(),
                    'missing_color_or_depth',
                )
                return
            try:
                self._current_sensor_clock_domain = str(
                    color_frame.get_frame_timestamp_domain()
                )
            except Exception:
                self._current_sensor_clock_domain = 'unknown'
            source_frame_id = color_frame.get_frame_number()
            self.current_decision_id = (
                f"{experiment_logger.run_id}:{self.experiment_frame_idx}"
                if self.experiment_run_active else ""
            )
            experiment_logger.set_frame_context(
                self.experiment_frame_idx if self.experiment_run_active else None,
                source_frame_id,
                self.current_decision_id,
            )
            self._log_timing_stage(
                'camera_wait', camera_wait_start_ns,
                self._current_frame_receive_monotonic_ns,
            )
            self._log_timing_stage('rgbd_align', align_start_ns, align_end_ns)
            color_image = self.process_frame(color_frame, depth_frame)

            # Calculate person_map_pos
            global person_map_pos
            if is_tracking and target_id and not self.is_moving_to_goal and not self.is_rotating:
                target_person = next((p for p in person_list if p['id'] == target_id), None)
                if target_person:
                    person_map_pos = self.get_person_map_position(depth_frame, target_person['box'])
                else:
                    person_map_pos = None
            else:
                person_map_pos = None

            # Draw bounding boxes
            if is_tracking and target_id:
                target_person = next((p for p in person_list if p['id'] == target_id), None)
                if target_person:
                    x1, y1, x2, y2 = target_person['box']
                    cv2.rectangle(color_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    cv2.putText(color_image, "MỤC TIÊU", (x1, y1 - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            # Convert to QImage and display
            rgb_image = cv2.cvtColor(color_image, cv2.COLOR_BGR2RGB)
            h, w, ch = rgb_image.shape
            bytes_per_line = ch * w
            qt_image = QImage(rgb_image.data, w, h, bytes_per_line, QImage.Format_RGB888)
            pixmap = QPixmap.fromImage(qt_image)
            self.video_label.setPixmap(pixmap)
            self.command_generated_this_frame = False
            tracked_person = None
            if is_tracking and target_id:
                tracked_person = next(
                    (person for person in person_list if person['id'] == target_id),
                    None,
                )
            target_distance_m = (
                tracked_person['distance']
                if tracked_person and tracked_person['distance'] > 0.0
                else None
            )
            self.experiment_panel.update_operator_state(
                target_selected=bool(is_tracking and target_id),
                follow_enabled=bool(is_tracking and target_id and gesture_command == "follow" and not self.is_idle),
                target_distance_m=target_distance_m,
            )
            control_start_ns = time.monotonic_ns()
            self.control_robot()
            self._log_timing_stage('controller_decision', control_start_ns, time.monotonic_ns())
            self.experiment_panel.update_controller_safety_state(
                is_tracking=is_tracking,
                loss_latched=self.target_loss_latched,
                stable_frames=self.target_reacquisition_stable_frames,
            )
            self.log_experiment_frame(color_frame, depth_frame, color_image)
            if (
                self.experiment_run_active
                and experiment_logger.metadata.get('research_phase') == 'preflight'
            ):
                g0_target = next(
                    (person for person in person_list if person['id'] == target_id),
                    None,
                ) if target_id else None
                self.experiment_panel.observe_g0_frame(
                    gesture_command=gesture_command,
                    target_present=bool(is_tracking and g0_target),
                    controller_input_state=getattr(self, 'controller_input_state', ''),
                )
            elif (
                self.experiment_run_active
                and experiment_logger.metadata.get('research_phase') == 'g1'
            ):
                self.experiment_panel.observe_g1_frame(gesture_command)
            self._log_timing_stage('frame_loop', frame_loop_start_ns, time.monotonic_ns())
        except Exception as e:
            print(f"Error: {e}")
            experiment_logger.log_event(
                'frame_error', str(e), ros_time_s=rospy.get_time(),
                host_monotonic_ns=time.monotonic_ns(),
            )

    def on_video_click(self, event):
        global target_id, target_encodings, encoding_step, is_tracking, is_recognizing, gesture_command, target_brightness, target_histogram
        if current_frame is None:
            return
        x = event.pos().x()
        y = event.pos().y()

        # Adjust for label centering
        label_size = self.video_label.size()
        frame_height, frame_width = current_frame.shape[:2]
        offset_x = (label_size.width() - frame_width) // 2
        offset_y = (label_size.height() - frame_height) // 2
        x -= offset_x
        y -= offset_y
        if x < 0 or y < 0 or x >= frame_width or y >= frame_height:
            return

        if self.experiment_panel.set_geometry_pixel_from_preview(x, y):
            return

        for person in person_list:
            x1, y1, x2, y2 = person['box']
            if x1 <= x <= x2 and y1 <= y <= y2:
                self.is_registering_face = True  # Bật trạng thái đăng ký khuôn mặt
                self.is_idle = False  # Tắt trạng thái chờ khi bắt đầu đăng ký
                face_region = current_frame[y1:y2, x1:x2]
                face_region_rgb = cv2.cvtColor(face_region, cv2.COLOR_BGR2RGB)
                faces = face_app.get(face_region_rgb)
                if len(faces) == 0:
                    self.face_status_label.setText("Không tìm thấy khuôn mặt, vui lòng thử lại")
                    self.face_status_label.setStyleSheet("font-size: 11pt; color: red;")
                    self.is_registering_face = False
                    return

                # Chọn khuôn mặt có diện tích lớn nhất
                max_area_face = None
                max_area = 0
                for face in faces:
                    bbox = face.bbox.astype(int)
                    area = (bbox[2] - bbox[0]) * (bbox[3] - bbox[1])
                    if area > max_area:
                        max_area = area
                        max_area_face = face
                if max_area_face is None:
                    self.is_registering_face = False
                    return

                face_embedding = max_area_face.embedding

                if encoding_step == 0:
                    target_encodings.append(face_embedding)
                    encoding_step = 1
                    self.status_label.setText("Quay mặt sang trái (~45°) và nhấp chuột vào người")
                    self.status_label.setStyleSheet("font-size: 12pt; color: yellow;")
                    self.face_status_label.setText("Hoàn thành bước 1/3")
                    self.face_status_label.setStyleSheet("font-size: 11pt; color: yellow;")
                elif encoding_step == 1:
                    target_encodings.append(face_embedding)
                    encoding_step = 2
                    self.status_label.setText("Quay mặt sang phải (~45°) và nhấp chuột vào người")
                    self.status_label.setStyleSheet("font-size: 12pt; color: yellow;")
                    self.face_status_label.setText("Hoàn thành bước 2/3")
                    self.face_status_label.setStyleSheet("font-size: 11pt; color: yellow;")
                elif encoding_step == 2:
                    target_encodings.append(face_embedding)
                    encoding_step = 3
                    target_id = person['id']
                    is_tracking = True
                    self.is_registering_face = False  # Tắt trạng thái đăng ký sau khi hoàn tất
                    self.is_idle = False  # Đảm bảo robot không ở trạng thái chờ sau khi đăng ký
                    gesture_command = "stop"
                    self.face_status_label.setText("Hoàn thành bước 3/3")
                    self.face_status_label.setStyleSheet("font-size: 11pt; color: green;")
                    self.status_label.setText("Đã đăng ký khuôn mặt — robot đang tạm dừng")
                    self.status_label.setStyleSheet("font-size: 12pt; color: green;")
                    QTimer.singleShot(2000, lambda: self.face_status_label.setText("Đã đăng ký khuôn mặt"))
                    QTimer.singleShot(2000,
                                      lambda: self.face_status_label.setStyleSheet("font-size: 11pt; color: green;"))
                break

    def cancel_tracking(self):
        global target_id, encoding_step, gesture_command, target_encodings, is_tracking, is_recognizing, is_sound_playing
        target_id = None
        encoding_step = 0
        gesture_command = "stop"
        target_encodings = []
        is_tracking = False
        is_recognizing = False
        self.is_registering_face = False  # Đặt lại trạng thái đăng ký khuôn mặt
        self.is_idle = True  # Đặt robot vào trạng thái chờ
        if is_sound_playing:
            alert_sound.stop()
            is_sound_playing = False
        self.send_velocity_command(0, 0)
        self.status_label.setText("Nhìn thẳng vào camera và nhấp chuột vào người")
        self.status_label.setStyleSheet("font-size: 12pt; color: white;")
        self.face_status_label.setText("Chưa đăng ký khuôn mặt")
        self.face_status_label.setStyleSheet("font-size: 11pt; color: white;")
        self.gesture_label.setText("Cử chỉ: --")
        self.gesture_label.setStyleSheet("font-size: 11pt; color: white;")
        # Reset rotation if active
        if self.is_rotating:
            self.rotation_timer.stop()
            self.is_rotating = False
            self.rotation_target = None
            self.rotation_status_label.setText("Chưa chọn hướng quay")
            self.rotation_status_label.setStyleSheet("font-size: 13pt; color: purple;")

    def update_position_continuously(self):
        global robot_pose
        if not rospy.is_shutdown():
            try:
                (trans, rot) = tf_listener.lookupTransform('/map', '/base_link', rospy.Time(0))
                robot_pose = (trans[0], trans[1], euler_from_quaternion(rot)[2])
            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                pass
            self.map_canvas.draw_map()

    def get_person_map_position(self, depth_frame, box):
        global robot_pose
        if robot_pose is None or depth_frame is None:
            return None
        try:
            x1, y1, x2, y2 = box
            center_x, center_y = (x1 + x2) // 2, (y1 + y2) // 2
            distance = depth_frame.get_distance(center_x, center_y)
            if distance <= 0:
                return None
            fov = 69
            angle = (center_x - 320) * (fov / 640)
            angle_rad = np.radians(angle)
            z_cam = distance * np.cos(angle_rad)
            x_cam = distance * np.sin(angle_rad)
            x_rel = z_cam
            y_rel = -x_cam
            robot_x, robot_y, robot_theta = robot_pose
            map_x = robot_x + x_rel * np.cos(robot_theta) - y_rel * np.sin(robot_theta)
            map_y = robot_y + x_rel * np.sin(robot_theta) + y_rel * np.cos(robot_theta)
            return (map_x, map_y)
        except Exception as e:
            rospy.logerr(f"Person position calculation error: {str(e)}")
            return None

    def send_goal(self, x, y):
        global gesture_command, is_alert2_playing
        if self._live_e1_run_active():
            experiment_logger.log_event(
                'move_base_goal_blocked',
                'E1 live chỉ cho phép lệnh vận tốc giới hạn của profile thử nghiệm',
                {'x_m': x, 'y_m': y, 'scenario_id': self.current_experiment_scenario_id or ''},
            )
            return
        if self._suppress_occlusion_navigation_goal('send_goal'):
            gesture_command = 'stop'
            return
        if control_mode != 'live':
            experiment_logger.log_event(
                'move_base_goal_suppressed',
                'Dry-run control mode prevented a navigation goal',
                {'x_m': x, 'y_m': y, 'control_mode': control_mode},
            )
            self.is_moving_to_goal = False
            self.goal_position = None
            gesture_command = 'stop'
            return
        self.is_moving_to_goal = True
        while self.is_moving_to_goal and not rospy.is_shutdown():
            try:
                client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
                client.wait_for_server()
                if self._suppress_occlusion_navigation_goal('send_goal_before_publish'):
                    gesture_command = 'stop'
                    return
                if not self.is_moving_to_goal:
                    break
                goal = MoveBaseGoal()
                goal.target_pose.header.frame_id = "map"
                goal.target_pose.header.stamp = rospy.Time.now()
                goal.target_pose.pose.position.x = x
                goal.target_pose.pose.position.y = y
                z, w = self.calculate_orientation(robot_pose[:2], (x, y))
                goal.target_pose.pose.orientation.z = z
                goal.target_pose.pose.orientation.w = w
                client.send_goal(goal)
                client.wait_for_result()
                state = client.get_state()
                if state == GoalStatus.SUCCEEDED:
                    rospy.loginfo("Robot reached the goal")
                    self.is_moving_to_goal = False
                    self.goal_position = None
                    self.path_points = []
                    gesture_command = "stop"
                    if is_alert2_playing:
                        alert2_sound.stop()
                        is_alert2_playing = False
                    self.map_canvas.draw_map()
                    break
                else:
                    rospy.logwarn("Failed to reach goal, state: %d. Retrying in 1.5 seconds...", state)
                    if not pygame.mixer.get_busy():
                        alert2_sound.play(loops=0)
                        is_alert2_playing = True
                    rospy.sleep(2.0)
            except Exception as e:
                rospy.logerr(f"Error sending goal: {str(e)}")
                rospy.sleep(1)

    def send_goal_parking(self, x_parking, y_parking, z_parking, w_parking):
        global is_alert2_playing, gesture_command
        if self._live_e1_run_active():
            experiment_logger.log_event(
                'move_base_goal_blocked',
                'E1 live chặn goal điều hướng để giữ đúng profile vận tốc thử nghiệm',
                {'scenario_id': self.current_experiment_scenario_id or ''},
            )
            return
        if self._suppress_occlusion_navigation_goal('send_goal_parking'):
            gesture_command = 'stop'
            return
        if control_mode != 'live':
            experiment_logger.log_event(
                'parking_goal_suppressed',
                'Dry-run control mode prevented a parking goal',
                {
                    'x_m': x_parking,
                    'y_m': y_parking,
                    'control_mode': control_mode,
                },
            )
            self.is_moving_to_goal = False
            self.goal_position = None
            gesture_command = 'stop'
            return
        self.is_moving_to_goal = True
        self.goal_position = (x_parking, y_parking)
        while self.is_moving_to_goal and not rospy.is_shutdown():
            try:
                client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
                client.wait_for_server()
                if self._suppress_occlusion_navigation_goal('send_goal_parking_before_publish'):
                    gesture_command = 'stop'
                    return
                if not self.is_moving_to_goal:
                    break
                goal = MoveBaseGoal()
                goal.target_pose.header.frame_id = "map"
                goal.target_pose.header.stamp = rospy.Time.now()
                goal.target_pose.pose.position.x = x_parking
                goal.target_pose.pose.position.y = y_parking
                goal.target_pose.pose.orientation.z = z_parking
                goal.target_pose.pose.orientation.w = w_parking
                client.send_goal(goal)
                client.wait_for_result()
                state = client.get_state()
                if state == GoalStatus.SUCCEEDED:
                    rospy.loginfo("Robot reached the parking spot")
                    self.is_moving_to_goal = False
                    self.goal_position = None
                    self.path_points = []
                    gesture_command = "stop"
                    if is_alert2_playing:
                        alert2_sound.stop()
                        is_alert2_playing = False
                    self.map_canvas.draw_map()
                    break
                else:
                    rospy.logwarn("Failed to reach parking spot, state: %d. Retrying in 1.5 seconds...", state)
                    if not pygame.mixer.get_busy():
                        alert2_sound.play(loops=0)
                        is_alert2_playing = True
                    rospy.sleep(2.0)
            except Exception as e:
                rospy.logerr(f"Error sending parking goal: {str(e)}")
                rospy.sleep(1)

    def closeEvent(self, event):
        global experiment_capture_active
        global rgbd_recorder
        global active_research_panel
        if self._closing:
            event.accept()
            return
        self._closing = True
        for timer_name in ('timer', 'position_timer', 'map_timer', 'rotation_timer'):
            timer = getattr(self, timer_name, None)
            if timer is not None:
                timer.stop()
        panel = getattr(self, 'experiment_panel', None)
        if panel is not None:
            panel.shutdown_timers()
        active_research_panel = None
        self.send_velocity_command(0, 0)
        if self.experiment_run_active:
            experiment_logger.log_event(
                'scenario_aborted',
                'GUI closed before operator ended the protocol run',
                {'run_id': self.current_experiment_run_id},
            )
            self.experiment_run_active = False
        experiment_capture_active = False
        self._pause_rgbd_recording()
        rgbd_recorder = None
        pipeline.stop()
        if is_sound_playing:
            alert_sound.stop()
        if is_alert2_playing:
            alert2_sound.stop()
        experiment_logger.close('gui_closed')
        rospy.signal_shutdown("GUI closed")
        event.accept()


if __name__ == "__main__":
    # app already created in get_robot_ip()
    window = MainWindow()
    window.showMaximized()
    exit_code = app.exec_()
    experiment_logger.close('application_exit')
    sys.exit(exit_code)

