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
        'offline_comparison_pro