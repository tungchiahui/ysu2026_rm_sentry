#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace="$(cd -- "$root/../.." && pwd)"

if [[ "${1:-}" == "compile" ]]; then
    source /opt/ros/humble/setup.bash
    cd "$workspace"
    shift
    exec colcon build --symlink-install --packages-select cleanup pcd2pgm \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF "$@"
fi

if [[ -f /opt/ros/humble/setup.bash ]]; then
    source /opt/ros/humble/setup.bash
    if [[ -f "$workspace/install/setup.bash" ]]; then
        source "$workspace/install/setup.bash"
    fi
fi
exec python3 -Bu "$root/tools/pipeline.py" "$@"
