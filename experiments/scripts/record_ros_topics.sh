#!/usr/bin/env bash
set -euo pipefail

RUN_ID="${1:-${EXPERIMENT_RUN_ID:-}}"
if [[ -z "${RUN_ID}" ]]; then
  echo "Usage: $0 RUN_ID" >&2
  exit 2
fi

LOG_ROOT="${EXPERIMENT_LOG_ROOT:-/app/experiments/logs}"
if [[ -d "${LOG_ROOT}/four_studies/${RUN_ID}" ]]; then
  OUT_DIR="${LOG_ROOT}/four_studies/${RUN_ID}"
else
  OUT_DIR="${LOG_ROOT}/${RUN_ID}"
fi
mkdir -p "${OUT_DIR}"

echo "Recording ROS topics to ${OUT_DIR}/ros_topics.bag"
echo "Stop with Ctrl+C; the bag is closed by rosbag on exit."

exec rosbag record --lz4 -O "${OUT_DIR}/ros_topics.bag" \
  /odom \
  /odom_enc \
  /cmd_vel \
  /tf \
  /tf_static \
  /robot_pose \
  /robot_state \
  /mir_status_msg \
  /rosout

