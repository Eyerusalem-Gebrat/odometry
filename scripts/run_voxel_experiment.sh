#!/usr/bin/env bash
# Run voxel_size ablation experiment (0.5, 1.0, 2.0) changing nothing else.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

for V in 0.5 1.0 2.0; do
  echo "=========================================="
  echo "Running RKO-LIO with voxel_size=$V"
  echo "=========================================="
  bash "$SCRIPT_DIR/run.sh" "$V" --no-rviz
done
