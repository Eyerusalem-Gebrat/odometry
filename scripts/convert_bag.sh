#!/usr/bin/env bash
# Convert ROS 1 park.bag (only /points_raw and /imu_raw) to ROS 2 Humble sqlite3 bag.
set -euo pipefail

SRC_BAG="${1:-/mnt/c/Users/Administrator/Downloads/park.bag}"
DST_DIR="${2:-$HOME/odom_work/park_ros2}"
VENV="${HOME}/odom-venv"

if [ -d "$DST_DIR" ]; then
  echo "Converted bag already exists at $DST_DIR (skipping conversion)."
  source /opt/ros/humble/setup.bash
  ros2 bag info "$DST_DIR"
  exit 0
fi

if [ ! -f "$SRC_BAG" ]; then
  echo "ERROR: Source bag not found at $SRC_BAG" >&2
  exit 1
fi

mkdir -p "$(dirname "$DST_DIR")"
"$VENV/bin/rosbags-convert" \
  --src "$SRC_BAG" \
  --dst "$DST_DIR" \
  --include-topic /points_raw \
  --include-topic /imu_raw

# Patch metadata.yaml from rosbags version 9 format to ROS 2 Humble version 5 format
python3 - "$DST_DIR/metadata.yaml" << 'PYEOF'
import shutil, sys
from pathlib import Path
p = Path(sys.argv[1])
bak = p.with_suffix(".yaml.bak")
if not bak.exists():
    shutil.copy2(p, bak)
text = p.read_text()
text = text.replace("offered_qos_profiles: []", "offered_qos_profiles: ''")
text = text.replace("version: 9", "version: 5")
p.write_text(text)
print(f"Patched {p} for ROS 2 Humble (version 5).")
PYEOF

source /opt/ros/humble/setup.bash
ros2 bag info "$DST_DIR"
