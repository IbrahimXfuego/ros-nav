# Two-robot indoor exploration report

## Objective

Build and evaluate a simulation in which two differential-drive robots can map an initially unknown office and divide the work between them. The prototype combines ROS 2, Gazebo, SLAM Toolbox and Nav2 with custom Python planning and coordination.

## Method

Each TurtleBot3 Burger runs its own SLAM and navigation stack. The coordinator fuses the maps using known spawn positions and ranks connected free-to-unknown boundaries as exploration targets. It uses custom four-connected A* with clearance checks to score travel cost. It assigns distinct regions and submits short navigation legs to separate Nav2 action servers. Nav2 runs NavFn A* and reports arrival or failure based on its own estimated pose and goal checker.

The benchmark used Gazebo seed 31, a 10 × 10 m office, 0.10 m occupancy cells, and 360-ray LiDAR with a 3 m range. Robot 1 started at (−3.0, −2.0) m. The two-robot configurations added robot 2 at (1.0, 2.6) m. Both yaw angles were zero. Each configuration had an approximately 60 s simulated exploration window after its initial scan rotations.

Coverage is the fraction of ground-truth free cells with an observation. Duplicate observation is the fraction of those observed free cells seen by both robots. Map accuracy compares estimated labels with the known collision geometry for observed cells. Occupied-cell intersection over union makes obstacle alignment errors visible on a mostly free map. Gazebo poses were used for distance and wheel-odometry error.

## Results

| Configuration | Coverage | Time to 45% | Duplicate observation | Goals reached | Map accuracy | Occupied IoU |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| One robot | 26.0% | Unreached | — | 2 | 89.47% | 2.89% |
| Two independent | 52.8% | 39.2 sim s | 3.38% | 2 | 87.19% | 9.38% |
| Two coordinated | 51.8% | 25.0 sim s | 0.64% | 2 | 89.21% | 13.02% |

The coordinated pair reached the fixed coverage target sooner and had less duplicate observation. The independent pair finished with 1.0 percentage point more coverage. Each setup was run once, so the differences describe this pilot. The [full results](../results/benchmark-summary.csv) also include distance, wheel-odometry RMSE, failed goals, wall time, real-time factor, CPU and sampled RSS.

![Estimated tracks and assigned goals from a coordinated trial](../media/coordinated-robot-routes.png)

The track figure shows a separate two-robot run. The [annotated Gazebo recording](../media/two-robots-goals.mp4) places requested targets and estimated robot poses in a shared-map panel beside the Gazebo camera. A robot can receive another goal after Nav2 confirms arrival, and a pause can also occur during replanning or recovery.

## Limitations

- The fixed spawn alignment leaves independent SLAM drift and some map features are misaligned.
- The runs ended at their fixed evaluation cutoff before exploration completion. Collision counts remain unmeasured because the contact instrumentation yielded no usable messages.
- The installed Nav2 containers reported teardown faults after saving results. The short pilot gives no estimate of run-to-run variability.

See [architecture](ARCHITECTURE.md), [verification and reproduction](TESTING.md), and the [benchmark plot](../results/benchmark-comparison.png).

## Résumé summary

Built a two-robot exploration system in ROS 2 and Gazebo with custom A* frontier scoring, occupancy-map fusion, and Nav2 goal reservations. Implemented a headless benchmark that compares one robot, two independent robots, and two coordinated robots against simulator ground truth.
