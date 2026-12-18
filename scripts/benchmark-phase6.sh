#!/usr/bin/env bash
set -eo pipefail

if [[ ${ROS_DISTRO:-} != lyrical ]]; then
    echo 'Source /opt/ros/lyrical/setup.bash before running the benchmark.' >&2
    exit 2
fi
workspace=$(cd -- "$(dirname -- "$0")/.." && pwd)
mkdir -p "$workspace/results/local"
evidence=$(mktemp -d "$workspace/results/local/phase6-XXXXXXXX")
printf 'Benchmark evidence directory: %s\n' "$evidence"
export MPLCONFIGDIR="$evidence/matplotlib"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}
cd "$workspace"
MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 \
    colcon --log-base "$evidence/colcon-log" build --base-paths "$workspace/src" \
    --build-base "$evidence/build" --install-base "$evidence/install" \
    --executor sequential > "$evidence/build.txt" 2>&1
source "$evidence/install/setup.bash"
python3 -u scripts/benchmark-phase6.py "$evidence" "$@"
