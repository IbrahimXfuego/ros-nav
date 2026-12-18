# Multi-Robot Exploration with ROS 2

Two simulated TurtleBot3 Burgers autonomously explore a 10 × 10 m indoor office. Each robot builds its own SLAM map. A central coordinator aligns the maps, ranks frontiers by A* travel cost, and assigns separate targets. Nav2 executes each short navigation leg using NavFn A* and its local obstacle data.

**Stack** · Ubuntu 26.04 · ROS 2 Lyrical · Gazebo Jetty · ros_gz · Nav2 · SLAM Toolbox

[Watch both robots navigate · 48-second annotated MP4](media/two-robots-goals.mp4) · [See the Gazebo office](media/gazebo-office.png) · [See both estimated routes](media/coordinated-robot-routes.png)

## Run the demo

Follow the [native setup guide](docs/SETUP.md) first. Then run from the repository root.

```bash
source /opt/ros/lyrical/setup.bash
python3 -m pytest -q
bash scripts/smoke-phase5.sh
```

The smoke test runs headless, builds the workspace, and saves the fused maps, goal outcomes and estimated tracks under the ignored `results/local/` directory. The [verification guide](docs/TESTING.md) covers the graphical demo and repeatable benchmarks.

## Benchmark pilot

| Setup | Final observed free-space coverage | Time to 45% | Duplicate observation |
| --- | ---: | ---: | ---: |
| One robot | 26.0% | Unreached | — |
| Two independent | 52.8% | 39.2 sim s | 3.38% |
| Two coordinated | 51.8% | 25.0 sim s | 0.64% |

In one matched run per setup, the coordinated pair reached the threshold about 14 simulated seconds sooner and had less duplicate observation. The independent pair finished with slightly higher coverage. Collision counts remain unmeasured, and the installed Nav2 containers reported teardown faults after results were saved.

![Matched coverage and duplicate observation results](results/benchmark-comparison.png)

[Technical report](docs/REPORT.md) · [Architecture](docs/ARCHITECTURE.md) · [Summary CSV](results/benchmark-summary.csv) · [Coverage time series](results/coverage-series.csv)

## Project layout

| Path | Contents |
| --- | --- |
| `src/multi_robot_bringup` | Office world, bridge configuration and ROS launch files |
| `src/multi_robot_exploration` | Four-connected A*, clearance checks and frontier scoring |
| `src/multi_robot_coordination` | Map fusion, task reservations and benchmark evaluation |
| `src/multi_robot_description` | Description package scaffold. The launch uses the installed ROBOTIS Burger assets. |
| `scripts/` and `tests/` | Setup, simulation checks, measurement tools and Python fixtures |
| `media/` and `results/` | Recorded demo footage, plots and selected evidence |
