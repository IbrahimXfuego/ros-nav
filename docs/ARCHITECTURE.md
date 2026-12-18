# Architecture

```mermaid
flowchart LR
    G["Gazebo Jetty office<br/>Two Burger models"] --> B["ros_gz bridges<br/>Shared /clock"]
    B --> S1["Robot 1<br/>LiDAR, wheel odometry, TF"]
    B --> S2["Robot 2<br/>LiDAR, wheel odometry, TF"]
    S1 --> M1["SLAM Toolbox<br/>robot1 map"]
    S2 --> M2["SLAM Toolbox<br/>robot2 map"]
    M1 --> F["Spawn-aligned map fusion"]
    M2 --> F
    F --> A["Frontiers, A* scoring<br/>Goal reservations"]
    A --> N1["Robot 1 Nav2<br/>NavFn A*"]
    A --> N2["Robot 2 Nav2<br/>NavFn A*"]
    N1 --> B
    N2 --> B
    B --> G
    G -. ground truth .-> E["Benchmark evaluator"]
    M1 -. observed map .-> E
    M2 -. observed map .-> E
```

## Navigation and coordination

Each robot has separate ROS topics and actions, along with prefixed `map`, `odom`, base and laser frames. The simulator supplies one shared clock. SLAM Toolbox combines laser scans with wheel odometry in each robot's local map. The coordinator uses configured spawn transforms to place the observed maps on a shared 0.10 m grid. Occupied observations take precedence in conflicting cells.

A frontier consists of observed free cells bordering unknown space. The custom planner uses Manhattan distance and unit-cost axial steps through known free cells, with clearance checked against obstacle and unknown cells. The allocator ranks reachable clusters using size divided by one plus the A* step cost. It dispatches a short reachable approach pose and reserves the target and region while Nav2 executes. The reservation is released after a terminal action outcome. The coordinator can cancel a goal because of a timeout or a newly occupied target.

Nav2 handles the robot's local costmaps, execution and obstacle avoidance. Its global planner uses NavFn with A* enabled. A goal counts as reached when Nav2 reports a successful action result based on the estimated pose and the goal checker. The evaluator observes simulator ground truth separately from navigation decisions. [NavFn planner](https://docs.nav2.org/configuration/packages/configuring-navfn.html) · [Nav2 with SLAM](https://docs.nav2.org/lyrical/tutorials/general_tutorials/navigation2_with_slam/navigation2_with_slam/)
