#!/usr/bin/env bash
set -eo pipefail

if [[ ${ROS_DISTRO:-} != lyrical ]]; then
    echo 'Source /opt/ros/lyrical/setup.bash before running this check.' >&2
    exit 2
fi
if (( $# > 2 )); then
    echo "Usage: $0 [scan-samples [scan-range-metres]]" >&2
    exit 2
fi
samples=${1:-72}
range=${2:-3.0}
workspace=$(cd -- "$(dirname -- "$0")/.." && pwd)
mkdir -p "$workspace/results/local"
evidence=$(mktemp -d "$workspace/results/local/phase1-XXXXXXXX")
export ROS_LOG_DIR="$evidence/ros"
export GZ_PARTITION="phase1-${USER:-user}-$$"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-80}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
printf 'Evidence directory: %s\nROS_DOMAIN_ID=%s\nGZ_PARTITION=%s\n' \
    "$evidence" "$ROS_DOMAIN_ID" "$GZ_PARTITION"

cleanup() {
    if [[ -n ${launch_pid:-} ]]; then
        kill -INT "$launch_pid" 2>/dev/null || true
        wait "$launch_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'echo "FAIL at line $LINENO. Logs: $evidence" >&2' ERR

cd "$workspace"
MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 \
    colcon --log-base "$evidence/colcon-log" build --base-paths "$workspace/src" \
    --build-base "$evidence/build" --install-base "$evidence/install" \
    --executor sequential > "$evidence/build.txt" 2>&1
source "$evidence/install/setup.bash"

ros2 launch multi_robot_bringup phase1.launch.py --show-args > "$evidence/launch-args.txt"
timeout -k 10s 160s ros2 launch multi_robot_bringup phase1.launch.py \
    scan_samples:="$samples" scan_range:="$range" > "$evidence/launch.txt" 2>&1 &
launch_pid=$!
timeout -k 4s 130s python3 scripts/check-phase1.py \
    --scan-samples "$samples" --scan-range "$range" 2>&1 | tee "$evidence/check.txt"
echo "PASS: Phase 1 headless drive and ROS interfaces"
