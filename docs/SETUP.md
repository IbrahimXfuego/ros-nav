# Native Ubuntu setup

This workspace was validated with Ubuntu 26.04 Resolute, ROS 2 Lyrical and Gazebo Jetty. Start with the official Lyrical APT source and Ubuntu Universe enabled. The project uses the packaged ROBOTIS Burger model and the Gazebo binaries supplied through the ROS vendor packages. [ROS 2 Lyrical Ubuntu binaries](https://docs.ros.org/en/lyrical/Get-Started/Installation/Ubuntu-Install-Debs.html) · [Gazebo Jetty and ROS pairing](https://gazebosim.org/docs/jetty/ros_installation/)

Run from the repository root. Install `python3-apt` before using the size estimator.

```bash
bash scripts/diagnose.sh
bash scripts/setup-lyrical.sh --estimate
bash scripts/setup-lyrical.sh --install
source /opt/ros/lyrical/setup.bash
rosdep check --from-paths src --ignore-src --rosdistro lyrical
bash scripts/smoke-phase0.sh
```

The install command asks for confirmation through APT. If rosdep reports that its sources are missing, initialize it once with `sudo rosdep init` and run `rosdep update --rosdistro lyrical`. The optional `bash scripts/prepare-lyrical.sh` bootstraps the pinned ROS APT source, installs the selected packages, updates rosdep and runs the first smoke check. It requires Ubuntu Universe, `curl`, certificates and `python3-apt`.

For the default headless workflow, source the underlay in each fresh Bash terminal. The supplied smoke scripts build sequentially and place logs and build artifacts under `results/local/`. See [verification and replay](TESTING.md).
