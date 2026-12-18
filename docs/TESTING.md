# Verification and replay

Source ROS 2 Lyrical and run from the repository root.

```bash
source /opt/ros/lyrical/setup.bash
rosdep check --from-paths src --ignore-src --rosdistro lyrical
python3 -m pytest -q
bash scripts/smoke-phase5.sh
bash scripts/benchmark-phase6.sh
```

The 42 Python tests cover package and world metadata, A* versus an independent shortest-path oracle, clearance, frontier clustering, greedy allocation, frame alignment, and benchmark scoring. The two-robot smoke test checks scan and map frame IDs, advancement of the shared clock, concurrent assignments, success on both robot stacks, and shared-map growth. Native scripts save run output to the ignored `results/local/` directory.

| Earlier check | What it exercises |
| --- | --- |
| `bash scripts/smoke-phase0.sh` | Native runtime, DDS, build, and Gazebo clock bridge |
| `bash scripts/smoke-phase1.sh` | Stamped drive commands, scans, odometry, TF and stopping |
| `bash scripts/smoke-phase2.sh --rviz` | Online SLAM and two Nav2 waypoints, with optional RViz |
| `bash scripts/smoke-phase4.sh` | One robot selecting its own exploration targets |

## Open the graphical demo

```bash
source /opt/ros/lyrical/setup.bash
colcon build --base-paths src --executor sequential
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 launch multi_robot_bringup phase5.launch.py headless:=false visual_markers:=true
```

The coordinator starts automatically. Use `coordinate:=false` to inspect the two stacks in Gazebo without dispatching goals. Blue marks robot 1 and orange marks robot 2 when the visual markers are enabled. In the [recorded demo](../media/two-robots-goals.mp4), the Gazebo camera shows simulated motion. The separate shared-map panel plots each requested goal as a cross and each robot's estimated pose as a dot. The captions show the actual Nav2 action outcomes. The [goal event log](../results/demo-goals.csv) records assignments, successes and cancellations over the full visual run. The optional `scripts/record-gazebo.py` captures the Gazebo window from a graphical X11 or XWayland session. It uses `xwininfo`, OpenCV and an H.264 encoder. Pass the launch log and an output MP4 path while the demo is running.

## Repeat the benchmark

```bash
source /opt/ros/lyrical/setup.bash
bash scripts/benchmark-phase6.sh --seed 31 --duration 60
```

The default runs one robot, two independent robots and two coordinated robots sequentially with Gazebo headless. Repeat `--seed` to measure additional matched runs. Use `--mode single`, `--mode independent` or `--mode coordinated` to select a configuration. Each run writes per-second coverage, action events and Gazebo ground-truth positions. The benchmark creates a comparison CSV and plot.

The packaged [summary CSV](../results/benchmark-summary.csv) and [coverage series](../results/coverage-series.csv) come from the native seed-31 pilot. See the [technical report](REPORT.md) for the comparison method and limitations.
