#!/usr/bin/env bash
# Read recorded odometry directly. Do not start hardware or replay the ROS graph.
set -eo pipefail
ws=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
source "$ws/install/setup.bash"
data="${UGV_DATA_DIR:-$(dirname "$ws")/data}"
if [[ $# -eq 0 ]]; then
  echo "Usage: $0 BAG_DIR [BAG_DIR ...] [--config YAML] [--no-offsets] [--base-yaw-only]" >&2
  exit 2
fi
mkdir -p "$data/fusion_runs"
out=$(mktemp -d "$data/fusion_runs/$(date +%Y%m%d-%H%M%S)-XXXXXX")
echo "Fusion output: $out"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
status=0
ros2 run ugv_localization offline_fusion "$@" --output "$out" || status=$?
if compgen -G "$out/*/trajectory.csv" >/dev/null; then
  python3 "$ws/scripts/evaluate_fusion.py" "$out"
  echo "Report: $out/report.html"
fi
exit "$status"
