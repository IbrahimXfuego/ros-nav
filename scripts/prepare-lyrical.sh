#!/usr/bin/env bash
# Native Ubuntu bootstrap. APT asks for confirmation after showing the transaction.
set -eo pipefail
cd -- "$(dirname -- "$0")/.."
source /etc/os-release
if [[ $ID != ubuntu || $VERSION_CODENAME != resolute || ${ROS_DISTRO:-lyrical} != lyrical ]]; then
    echo 'Use a fresh Ubuntu 26.04 shell without another ROS distribution sourced.' >&2
    exit 2
fi
if ! dpkg-query -W -f='${Status}\n' ros2-apt-source 2>/dev/null | grep -qx 'install ok installed'; then
    deb=$(mktemp --suffix=.deb)
    trap 'rm -f -- "$deb"' EXIT
    curl -fsSL -o "$deb" https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.resolute_all.deb
    printf '%s  %s\n' e70bc980395f4a3b366b9c5e7f8f9b4d63a4064fb115f6ff3bc52f7faa02ef69 "$deb" | sha256sum -c -
    sudo dpkg -i "$deb"
fi
sudo apt-get --error-on=any update
bash scripts/setup-lyrical.sh --install
bash scripts/setup-lyrical.sh --check
source /opt/ros/lyrical/setup.bash
if ! compgen -G '/etc/ros/rosdep/sources.list.d/*.list' >/dev/null; then
    sudo rosdep init
fi
rosdep update --rosdistro lyrical
rosdep check --from-paths src --ignore-src --rosdistro lyrical
/usr/bin/time -v bash scripts/smoke-phase0.sh
