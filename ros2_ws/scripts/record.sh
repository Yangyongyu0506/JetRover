#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
bags="${UGV_DATA_DIR:-$(dirname "$(dirname "$here")")/data}/drive_tests"
label=${1:-drive}
if [[ ! "$label" =~ ^[[:alnum:]_-]+$ ]]; then
    echo 'Use letters, digits, hyphens or underscores for the run name.' >&2
    exit 2
fi
mkdir -p "$bags"
dest="$bags/$(date +%Y%m%d-%H%M%S)-$label"
echo "Recording $dest"
exec ros2 bag record -o "$dest" --qos-profile-overrides-path "$here/record_qos.yaml" \
  /odom /odom/raw /odom/laser /vins/odometry /vins/imu_propagate /vins/health \
  /odom/fused /odom/fusion_status \
  /odom/aligned/base /odom/aligned/laser /odom/aligned/vins \
  /base/motor_control /scan /imu/data_raw /oak/imu/data /oak/left/image_rect /oak/right/image_rect \
  /oak/left/camera_info /oak/right/camera_info /tf /tf_static /cmd_vel /voltage
