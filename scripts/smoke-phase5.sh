#!/usr/bin/env bash
set -eo pipefail

if [[ ${ROS_DISTRO:-} != lyrical ]]; then
    echo 'Source /opt/ros/lyrical/setup.bash before running this check.' >&2
    exit 2
fi
if (( $# )); then
    echo "Usage: $0" >&2
    exit 2
fi
workspace=$(cd -- "$(dirname -- "$0")/.." && pwd)
mkdir -p "$workspace/results/local"
evidence=$(mktemp -d "$workspace/results/local/phase5-XXXXXXXX")
export ROS_LOG_DIR="$evidence/ros" MPLCONFIGDIR="$evidence/matplotlib"
export GZ_PARTITION="phase5-${USER:-user}-$$"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-85}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}
printf 'Evidence directory: %s\nROS_DOMAIN_ID=%s\nGZ_PARTITION=%s\n' \
    "$evidence" "$ROS_DOMAIN_ID" "$GZ_PARTITION"

cd "$workspace"
MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 \
    colcon --log-base "$evidence/colcon-log" build --base-paths "$workspace/src" \
    --build-base "$evidence/build" --install-base "$evidence/install" \
    --executor sequential > "$evidence/build.txt" 2>&1
source "$evidence/install/setup.bash"
ros2 launch multi_robot_bringup phase5.launch.py --show-args > "$evidence/launch-args.txt"
timeout -k 20s 470s ros2 launch multi_robot_bringup phase5.launch.py \
    output_dir:="$evidence" > "$evidence/launch.txt" 2>&1
python3 scripts/plot-phase5.py "$evidence"
python3 - "$evidence/summary.json" <<'PY'
import json
from pathlib import Path
import sys

summary = json.loads(Path(sys.argv[1]).read_text())
print(json.dumps(summary, indent=2))
if (summary["stop_reason"] not in {"goal_budget", "no_eligible_frontier"}
        or not summary["clock_advanced"]
        or summary["map_frames"] != ["robot1/map", "robot2/map"]
        or summary["scans"] != {"robot1": 360, "robot2": 360}
        or summary["concurrent_batches"] < 1
        or not all(count > 0 for count in summary["completed"].values())
        or summary["final_known_cells"] <= summary["initial_known_cells"]):
    raise SystemExit("Expected two active robots, concurrent distinct goals and shared map growth")
PY
echo "PASS: Phase 5 two-robot exploration and map fusion"
