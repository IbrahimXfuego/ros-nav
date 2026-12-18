#!/usr/bin/env bash
set -eo pipefail

if [[ ${ROS_DISTRO:-} != lyrical ]]; then
    echo 'Source /opt/ros/lyrical/setup.bash before running this check.' >&2
    exit 2
fi
if (( $# > 1 )) || [[ ${1:-} != "" && $1 != --rviz ]]; then
    echo "Usage: $0 [--rviz]" >&2
    exit 2
fi
rviz=false
if [[ ${1:-} == --rviz ]]; then
    rviz=true
fi
workspace=$(cd -- "$(dirname -- "$0")/.." && pwd)
mkdir -p "$workspace/results/local"
evidence=$(mktemp -d "$workspace/results/local/phase4-XXXXXXXX")
export ROS_LOG_DIR="$evidence/ros" MPLCONFIGDIR="$evidence/matplotlib"
export GZ_PARTITION="phase4-${USER:-user}-$$"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-84}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}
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
timeout -k 15s 570s ros2 launch multi_robot_bringup phase4.launch.py \
    rviz:="$rviz" > "$evidence/launch.txt" 2>&1 &
launch_pid=$!
timeout -k 5s 535s ros2 run multi_robot_exploration explore "$evidence" 2>&1 | tee "$evidence/check.txt"
cleanup
unset launch_pid
python3 scripts/plot-phase4.py "$evidence"
echo "PASS: Phase 4 autonomous frontier navigation and map growth"
