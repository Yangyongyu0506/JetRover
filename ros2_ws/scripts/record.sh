#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
data="${UGV_DATA_DIR:-$(dirname "$(dirname "$here")")/data}"
if [[ ${1:-} == --map ]]; then
    shift
    bags="$data/map_bags"
    label=${1:-map}
    mapping=true
    topics=(/tf /tf_static /imu/data_raw /scan /odom)
else
    bags="$data/drive_tests"
    label=${1:-drive}
    mapping=false
    topics=(
        /odom /odom/raw /odom/laser /vins/odometry /vins/imu_propagate /vins/health
        /odom/fused /odom/fusion_status
        /odom/aligned/base /odom/aligned/laser /odom/aligned/vins
        /base/motor_control /scan /imu/data_raw /oak/imu/data /oak/left/image_rect /oak/right/image_rect
        /oak/left/camera_info /oak/right/camera_info /tf /tf_static /cmd_vel /voltage
    )
fi
if (( $# > 1 )) || [[ $label == --* ]]; then
    echo 'Usage: record.sh [--map] [run_name]' >&2
    exit 2
fi
if [[ ! "$label" =~ ^[[:alnum:]_-]+$ ]]; then
    echo 'Use letters, digits, hyphens or underscores for the run name.' >&2
    exit 2
fi
mkdir -p "$bags"
dest="$bags/$(date +%Y%m%d-%H%M%S)-$label"
echo "Recording $dest"
if [[ $mapping == true ]]; then
    printf 'After recording, run\n  source %q && ros2 run ugv_slam offline_map %q\n' \
        "$here/../install/setup.bash" "$dest"
fi
exec ros2 bag record -s sqlite3 -o "$dest" --qos-profile-overrides-path "$here/record_qos.yaml" \
    "${topics[@]}"
