#!/usr/bin/env bash
set -eo pipefail

if [[ ${ROS_DISTRO:-} != lyrical || ! -r /opt/ros/lyrical/setup.bash ]]; then
    echo 'UNVERIFIED: Source /opt/ros/lyrical/setup.bash on Ubuntu 26.04 first.' >&2
    exit 2
fi
for tool in ros2 gz colcon rosdep timeout; do
    if ! command -v "$tool" >/dev/null; then
        echo "UNVERIFIED: Missing $tool. See docs/SETUP.md." >&2
        exit 2
    fi
done
if (( $# > 1 )); then
    echo "Usage: $0 [new-log-directory]" >&2
    exit 2
fi

workspace=$(cd -- "$(dirname -- "$0")/.." && pwd)
log_root="$workspace/results/local"
if (( $# == 1 )); then
    mkdir -- "$1"
    evidence=$(realpath -- "$1")
else
    mkdir -p -- "$log_root"
    evidence=$(mktemp -d "$log_root/phase0-XXXXXXXX")
fi
cd "$workspace"
processes=()

cleanup() {
    for pid in "${processes[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'echo "FAIL at line $LINENO. Logs: $evidence" >&2' ERR

# Isolate Gazebo Transport and use the same ROS domain for all child processes.
export GZ_PARTITION="phase0-${USER:-user}-$$"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-79}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
chatter="/phase0_$$/chatter"
printf 'Evidence directory: %s\nROS_DOMAIN_ID=%s\nGZ_PARTITION=%s\n' \
    "$evidence" "$ROS_DOMAIN_ID" "$GZ_PARTITION"

timeout 15s ros2 --help > "$evidence/ros-cli.txt" 2>&1
timeout 15s gz sim --versions > "$evidence/gazebo-version.txt" 2>&1
if ! grep -Eq '(^|[^[:digit:]])10\.[0-9]+\.[0-9]+' "$evidence/gazebo-version.txt"; then
    echo 'FAIL: Gazebo Sim 10.x (Jetty) was not detected.' >&2
    exit 1
fi
for package in demo_nodes_cpp ros_gz_sim ros_gz_bridge navigation2 nav2_bringup \
    slam_toolbox rviz2 turtlebot3_gazebo tf2_ros rclpy rmw_fastrtps_cpp; do
    timeout 10s ros2 pkg prefix "$package" >> "$evidence/package-prefixes.txt"
done
python3 -c 'import rclpy' > "$evidence/rclpy.txt" 2>&1
rosdep --version > "$evidence/rosdep.txt" 2>&1
echo 'PASS: ROS CLI, Gazebo Jetty version and package discovery'

timeout -k 3s 35s ros2 run demo_nodes_cpp talker --ros-args -r "chatter:=$chatter" \
    > "$evidence/talker.txt" 2>&1 &
processes+=("$!")
timeout 20s ros2 topic echo --once "$chatter" std_msgs/msg/String \
    > "$evidence/listener.txt" 2>&1
grep -q 'Hello World' "$evidence/listener.txt"
cleanup
processes=()
echo 'PASS: ROS publisher to subscriber'

MAKEFLAGS=-j1 CMAKE_BUILD_PARALLEL_LEVEL=1 \
    colcon --log-base "$evidence/colcon-log" build --base-paths "$workspace/src" \
    --build-base "$evidence/build" --install-base "$evidence/install" \
    --executor sequential > "$evidence/colcon.txt" 2>&1
source "$evidence/install/setup.bash"
prefix=$(timeout 10s ros2 pkg prefix --share multi_robot_bringup)
world="$prefix/worlds/phase0_smoke.sdf"
test -r "$world"
echo 'PASS: Colcon build and installed world discovery'

timeout -k 4s 60s gz sim --force-version 10 -s -r "$world" > "$evidence/gazebo-server.txt" 2>&1 &
processes+=("$!")
timeout -k 4s 60s ros2 run ros_gz_bridge parameter_bridge \
    '/world/phase0_smoke/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
    --ros-args -r '/world/phase0_smoke/clock:=/clock' \
    > "$evidence/bridge.txt" 2>&1 &
processes+=("$!")

# Two advancing ROS samples demonstrate both the running server and Gazebo-to-ROS exchange.
for sample in 1 2; do
    timeout 18s ros2 topic echo --once /clock rosgraph_msgs/msg/Clock \
        > "$evidence/clock-$sample.txt" 2> "$evidence/clock-$sample.stderr"
done
python3 - "$evidence" <<'PY'
from pathlib import Path
import re
import sys

logs = Path(sys.argv[1])
times = []
for sample in (1, 2):
    message = (logs / f"clock-{sample}.txt").read_text()
    fields = re.search(r"^\s*sec: (\d+)\n\s*nanosec: (\d+)", message, re.MULTILINE)
    if not fields:
        raise SystemExit(f"No simulation time in clock sample {sample}")
    seconds, nanoseconds = map(int, fields.groups())
    times.append(seconds * 1_000_000_000 + nanoseconds)
if not 0 < times[0] < times[1]:
    raise SystemExit(f"Simulation clock did not advance: {times}")
PY
ps -eo pid,ppid,pgid,%cpu,rss,comm | awk -v server="${processes[0]}" -v bridge="${processes[1]}" \
    'NR == 1 || $3 == server || $3 == bridge' \
    > "$evidence/process-snapshot.txt"
free -h > "$evidence/memory.txt"
vmstat -y 1 3 > "$evidence/vmstat.txt"
# The Gazebo stats stream runs continuously. Retain a bounded observation window.
stats_status=0
timeout 4s gz topic -e -t /world/phase0_smoke/stats \
    > "$evidence/gazebo-stats.txt" 2>&1 || stats_status=$?
if (( stats_status != 0 && stats_status != 124 )) ||
    ! grep -q real_time_factor "$evidence/gazebo-stats.txt"; then
    echo 'UNVERIFIED: Gazebo real-time factor sample was unavailable.' >&2
fi
cleanup
processes=()
echo 'PASS: Gazebo server and advancing ROS /clock via ros_gz_bridge'

python3 -m pytest -q tests > "$evidence/pytest.txt" 2>&1
echo "PASS: pytest. GUI and TurtleBot example use the separate checks in docs/TESTING.md."
