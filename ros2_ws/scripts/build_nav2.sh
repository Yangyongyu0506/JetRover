#!/usr/bin/env bash
# Build only the navigation stack and its SLAM backend in the isolated workspace.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/humble/setup.bash

if [[ $# -gt 1 || ( $# -eq 1 && $1 != --check ) ]]; then
    echo "Usage: $0 [--check]" >&2
    exit 2
fi
for manifest in src/navigation2/navigation2/package.xml src/slam_toolbox/package.xml; do
    if [[ ! -f "$manifest" ]]; then
        echo "Missing $manifest. Run git submodule update --init --recursive." >&2
        exit 1
    fi
done

# Keep the simulation test suite (Gazebo, TurtleBot) off the robot.
selection=(--base-paths src/navigation2 src/slam_toolbox --packages-skip nav2_system_tests)
packages=$(colcon list "${selection[@]}" --names-only)
for pkg in $packages; do
    if [[ -e "/opt/ros/humble/share/ament_index/resource_index/packages/$pkg" ]]; then
        echo "Found system package $pkg. Remove the binary installation before building." >&2
        exit 1
    fi
done

if [[ ${1:-} != --check ]]; then
    export CMAKE_BUILD_PARALLEL_LEVEL="${JOBS:-2}"
    export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
    colcon build --executor sequential "${selection[@]}" --cmake-args \
        -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG'
fi

source install/setup.bash
python3 - $packages <<'PY'
import sys
from pathlib import Path

from ament_index_python.packages import get_package_prefix

packages = sys.argv[1:]
for pkg in packages:
    prefix = Path(get_package_prefix(pkg)).resolve()
    if prefix != Path.cwd() / 'install' / pkg:
        sys.exit(f'{pkg} resolved outside this workspace: {prefix}')
print(f'Verified {len(packages)} workspace packages for Nav2 and SLAM Toolbox.')
PY
