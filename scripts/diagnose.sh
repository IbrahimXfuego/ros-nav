#!/usr/bin/env bash
set -u

printf '\n== OS and execution context ==\n'
cat /etc/os-release
uname -srmo
if command -v systemd-detect-virt >/dev/null; then systemd-detect-virt; fi
printf 'WSL=%s SSH=%s\n' "${WSL_DISTRO_NAME:-unset}" "${SSH_CONNECTION:+set}"
printf '\n== CPU and memory ==\n'
lscpu | awk '/^Architecture:|^CPU\(s\):|^Model name:|^Core\(s\) per socket:|^Socket\(s\):/'
printf 'Usable logical CPUs: '
nproc
free -h
for limit in /sys/fs/cgroup/cpu.max /sys/fs/cgroup/memory.max; do
    if [[ -r $limit ]]; then printf '%s: %s\n' "$limit" "$(cat "$limit")"; fi
done

printf '\n== Swap and memory pressure ==\n'
swapon --show
if [[ -r /proc/pressure/memory ]]; then cat /proc/pressure/memory; fi
if command -v vmstat >/dev/null; then
    echo 'Live one-second intervals (si/so show swap activity):'
    vmstat -y 1 3
fi
if command -v zramctl >/dev/null; then zramctl; fi

printf '\n== SSD, HDD and filesystems ==\n'
lsblk -e 7 -o NAME,TYPE,SIZE,ROTA,TRAN,MODEL,FSTYPE,FSAVAIL,MOUNTPOINTS
df -hT -- / /var/cache/apt/archives "$(dirname -- "$0")"
bulk_mount=${1:-}
if [[ -n $bulk_mount ]]; then
    if findmnt --noheadings --mountpoint "$bulk_mount" >/dev/null; then
        df -hT -- "$bulk_mount"
    else
        printf 'Bulk-storage mount not visible: %s\n' "$bulk_mount"
    fi
fi

printf '\n== Graphics and display ==\n'
if command -v lspci >/dev/null; then lspci -nn | awk '/VGA|3D controller|Display controller/'; fi
ls -ld /dev/dri /dev/dxg 2>/dev/null || true
printf 'DISPLAY=%s WAYLAND_DISPLAY=%s\n' "${DISPLAY:-unset}" "${WAYLAND_DISPLAY:-unset}"
if command -v glxinfo >/dev/null && [[ -n ${DISPLAY:-} ]]; then timeout 5s glxinfo -B; fi

printf '\n== Tools and versions ==\n'
for tool in git python3 cmake ros2 gz rviz2 colcon rosdep; do
    command -v "$tool" || printf '%s: unavailable on PATH\n' "$tool"
done
git --version
python3 --version
python3 -m pytest --version
if command -v rosdep >/dev/null; then rosdep --version; fi
if command -v gz >/dev/null; then timeout 8s gz sim --versions; fi
printf 'ROS_DISTRO=%s\n' "${ROS_DISTRO:-unset}"
if [[ -d /opt/ros ]]; then ls -1 /opt/ros; else echo '/opt/ros absent'; fi
dpkg-query -W -f='${Package} ${Status} ${Version}\n' ros-lyrical-ros-base \
    ros-lyrical-gz-sim-vendor ros-lyrical-ros-gz-bridge ros-lyrical-navigation2 \
    ros-lyrical-nav2-bringup ros-lyrical-slam-toolbox ros-lyrical-rviz2 \
    ros-lyrical-turtlebot3-gazebo ros-lyrical-rclpy ros-lyrical-tf2-ros \
    python3-colcon-common-extensions python3-rosdep 2>&1

