#!/usr/bin/env bash
set -eo pipefail

usage() {
    echo "Usage: $0 [--check|--estimate|--install]"
}
mode=${1:---check}
if [[ $# -gt 1 || ( $mode != --check && $mode != --estimate && $mode != --install ) ]]; then
    usage >&2
    exit 2
fi
source /etc/os-release
if [[ $ID != ubuntu || ${VERSION_CODENAME:-} != resolute ]]; then
    printf 'Ubuntu 26.04 Resolute is required for these binaries. Detected %s. See docs/SETUP.md.\n' "$PRETTY_NAME" >&2
    exit 2
fi
architecture=$(dpkg --print-architecture)
if [[ $architecture != amd64 && $architecture != arm64 ]]; then
    echo "Unsupported Lyrical binary architecture: $architecture" >&2
    exit 2
fi
packages=(
    ros-lyrical-ros-base ros-lyrical-demo-nodes-cpp
    ros-lyrical-ros-gz-sim ros-lyrical-ros-gz-bridge ros-lyrical-rviz2
    ros-lyrical-navigation2 ros-lyrical-nav2-bringup ros-lyrical-slam-toolbox
    ros-lyrical-turtlebot3-gazebo ros-lyrical-teleop-twist-keyboard
    ros-lyrical-robot-state-publisher ros-lyrical-tf2-ros
    ros-lyrical-rclpy ros-lyrical-rmw-fastrtps-cpp
    python3-colcon-common-extensions python3-rosdep
    python3-dev python3-numpy python3-matplotlib python3-pytest
    build-essential cmake git time
)
missing=()
for package in "${packages[@]}"; do
    status=$(dpkg-query -W -f='${Status} ${Version}' "$package" 2>/dev/null || true)
    if [[ $status == "install ok installed "* ]]; then
        printf 'Installed  %-42s %s\n' "$package" "${status#install ok installed }"
    else
        printf 'Missing    %s\n' "$package"
        missing+=("$package")
    fi
done
if (( ${#missing[@]} == 0 )); then
    echo "All selected packages are installed. No additional download or disk space required."
    exit 0
fi
if [[ $mode == --check ]]; then
    exit 1
fi

# Repository bootstrap is done separately using the official Lyrical instructions.
unavailable=()
for package in "${missing[@]}"; do
    candidate=$(LC_ALL=C apt-cache policy "$package" | awk '$1 == "Candidate:" { print $2 }')
    if [[ -z $candidate || $candidate == '(none)' ]]; then
        unavailable+=("$package")
    fi
done
if (( ${#unavailable[@]} > 0 )); then
    printf 'No apt candidate for %s\n' "${unavailable[@]}" >&2
    echo 'Check the Resolute apt sources, enable Universe and the official ROS 2 source, then update apt. See docs/SETUP.md.' >&2
    exit 1
fi
script_dir=$(cd -- "$(dirname -- "$0")" && pwd)
LC_ALL=C /usr/bin/python3 "$script_dir/apt-size.py" "${missing[@]}"
if [[ $mode == --install ]]; then
    sudo apt-get --no-install-recommends --no-remove install "${missing[@]}"
fi
