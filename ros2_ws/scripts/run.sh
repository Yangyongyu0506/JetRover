#!/usr/bin/env bash
set -e
ws=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
source "$ws/install/setup.bash"
export UGV_DATA_DIR="${UGV_DATA_DIR:-$(dirname "$ws")/data}"
exec ros2 launch ugv_odom three_odom.launch.py "$@"
