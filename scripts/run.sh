#!/usr/bin/env bash
# Main RKO-LIO run script for Leg-KILO "park" sequence.
# Usage:
#   bash scripts/run.sh                # voxel_size=1.0, opens RViz and keeps it open
#   bash scripts/run.sh 0.5            # custom voxel_size, opens RViz and keeps it open
#   bash scripts/run.sh 1.0 --no-rviz  # headless run (used for batch experiments)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

VOXEL_SIZE="${1:-1.0}"
RVIZ_FLAG="${2:-rviz}"
BAG_PATH="${BAG_PATH:-$HOME/odom_work/park_ros2}"
CONFIG_FILE="$REPO_DIR/config/park_rko_lio.yaml"
RVIZ_CONFIG="$REPO_DIR/config/park.rviz"
RESULTS_DIR="$REPO_DIR/results"
STAMP="$(date +%Y%m%d_%H%M%S)"
RUN_NAME="park_voxel_${VOXEL_SIZE}_${STAMP}"

mkdir -p "$RESULTS_DIR"

if [ ! -d "$BAG_PATH" ]; then
  echo "ERROR: Converted ROS 2 bag not found at $BAG_PATH" >&2
  echo "Run: bash scripts/convert_bag.sh" >&2
  exit 1
fi

set +u
source /opt/ros/humble/setup.bash
set -u

RVIZ_PID=""
if [ "$RVIZ_FLAG" != "--no-rviz" ]; then
  echo "Opening RViz2 with $RVIZ_CONFIG (it will stay open after the run finishes)..."
  rviz2 -d "$RVIZ_CONFIG" > /dev/null 2>&1 &
  RVIZ_PID=$!
  sleep 2
fi

echo "Starting RKO-LIO offline run: voxel_size=$VOXEL_SIZE, run_name=$RUN_NAME"
START_TS="$(python3 -c 'import time; print(time.perf_counter())')"

ros2 launch rko_lio odometry.launch.py \
  mode:=offline \
  bag_path:="$BAG_PATH" \
  config_file:="$CONFIG_FILE" \
  voxel_size:="$VOXEL_SIZE" \
  dump_results:=true \
  results_dir:="$RESULTS_DIR" \
  run_name:="$RUN_NAME"

END_TS="$(python3 -c 'import time; print(time.perf_counter())')"
RUNTIME_S="$(python3 -c "print(f'{float($END_TS) - float($START_TS):.3f}')")"

# Find the exact output directory created by rko_lio (auto-indexed by rko_lio)
RUN_OUT_DIR="$(ls -1dt "$RESULTS_DIR/${RUN_NAME}"* 2>/dev/null | head -n 1 || true)"
if [ -n "$RUN_OUT_DIR" ] && [ -d "$RUN_OUT_DIR" ]; then
  echo "$RUNTIME_S" > "$RUN_OUT_DIR/runtime_seconds.txt"
  echo "Saved runtime (${RUNTIME_S} s) to $RUN_OUT_DIR/runtime_seconds.txt"
  echo "Output files in $RUN_OUT_DIR:"
  ls -la "$RUN_OUT_DIR"
else
  echo "WARNING: Could not locate rko_lio output dir matching $RESULTS_DIR/${RUN_NAME}*" >&2
fi

echo "Run complete in ${RUNTIME_S} s."
if [ -n "$RVIZ_PID" ]; then
  echo "RViz2 is still running (PID $RVIZ_PID). Close the window when you finish recording."
fi
