#!/usr/bin/env bash
# Build only the navigation stack and its SLAM backend in the isolated workspace.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source /opt/ros/humble/setup.bash

if [[ $# -gt 1 || ( $# -eq 1 && $1 != --check ) ]]; then
    echo "Usage: $0 [--check]" >&2
    exit 2
fi
for manifest in src/navigation2/navigation2/package.xml src/slam_toolbox/package.xml src/ugv_nav/package.xml; do
    if [[ ! -f "$manifest" ]]; then
        echo "Missing $manifest. Run git submodule update --init --recursive." >&2
        exit 1
    fi
done

# Keep the simulation test suite (Gazebo, TurtleBot) off the robot.
selection=(--base-paths src/navigation2 src/slam_toolbox src/ugv_nav --packages-skip nav2_system_tests)
packages=$(colcon list "${selection[@]}" --names-only)
for required in navigation2 nav2_bringup slam_toolbox ugv_nav; do
    if ! grep -Fxq "$required" <<< "$packages"; then
        echo "colcon did not discover $required. Check submodules and COLCON_IGNORE." >&2
        exit 1
    fi
done
for pkg in $packages; do
    if [[ -e "/opt/ros/humble/share/ament_index/resource_index/packages/$pkg" ]]; then
        echo "Found $pkg in /opt/ros/humble. Remove the binary installation first." >&2
        exit 1
    fi
done

if [[ ${1:-} != --check ]]; then
    export CMAKE_BUILD_PARALLEL_LEVEL="${JOBS:-2}"
    export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
    colcon build --executor sequential "${selection[@]}" --cmake-args \
        -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG'
fi

if [[ ! -f install/setup.bash ]]; then
    echo "Workspace not built. Run $0 first." >&2
    exit 1
fi
source install/setup.bash
python3 - $packages <<'PY'
import sys
from pathlib import Path

from ament_index_python.search_paths import get_search_paths

packages = sys.argv[1:]
prefixes = {Path(p).resolve() for p in get_search_paths()}
errors = []
for pkg in packages:
    expected = Path.cwd() / 'install' / pkg
    index = Path('share/ament_index/resource_index/packages') / pkg
    matches = {p for p in prefixes if (p / index).is_file()}
    if expected not in matches:
        errors.append(f'Missing: {expected}')
    for other in sorted(matches - {expected}):
        errors.append(f'Conflict: {pkg} in {other}')
if errors:
    sys.exit('\n'.join(errors))
print(f'Verified {len(packages)} workspace packages for Nav2 and SLAM Toolbox.')
PY
