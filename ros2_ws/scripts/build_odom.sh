#!/usr/bin/env bash
set -e
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/humble/setup.bash
for pkg in VINS-Fusion-ROS2/vins rf2o_laser_odometry ldlidar_stl_ros2; do
    if [[ ! -f "src/$pkg/package.xml" ]]; then
        echo 'Missing sources. Run git submodule update --init --recursive from the repository root.' >&2
        exit 1
    fi
done
ros2 pkg prefix depthai_ros_driver >/dev/null
export CMAKE_BUILD_PARALLEL_LEVEL="${JOBS:-2}"
export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
# Keep the system DepthAI driver. Build only the CPU stereo-inertial estimator.
args=(-DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG')
if [[ -n "${OpenCV_DIR:-}" ]]; then
    args+=("-DOpenCV_DIR=$OpenCV_DIR")
elif [[ -f /usr/local/lib/cmake/opencv4/OpenCVConfig.cmake ]]; then
    args+=(-DOpenCV_DIR=/usr/local/lib/cmake/opencv4)
fi
colcon build --executor sequential --packages-select camera_models vins rf2o_laser_odometry \
    --cmake-args "${args[@]}"
colcon build --executor sequential --base-paths \
    src/ldlidar_stl_ros2 src/ugv_description src/ugv_bringup src/ugv_oak src/ugv_vins src/ugv_odom src/ugv_localization
