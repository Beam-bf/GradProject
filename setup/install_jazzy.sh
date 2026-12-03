#!/usr/bin/env bash
# HazardScout shared setup: Ubuntu 24.04 -> ROS 2 Jazzy, Gazebo Harmonic, Nav2, SLAM Toolbox.
# Run inside Ubuntu 24.04 (VM or PC), not on macOS or Windows:   bash setup/install_jazzy.sh
# It asks for your Ubuntu password (sudo). Download is a few GB; allow 20-40 minutes.
set -euo pipefail
. /etc/os-release
if [ "${VERSION_ID:-}" != "24.04" ]; then
  echo "This needs Ubuntu 24.04. Found: ${PRETTY_NAME:-unknown}"; exit 1
fi
CODENAME="${UBUNTU_CODENAME:-${VERSION_CODENAME}}"

if [ -f /etc/apt/sources.list.d/ubuntu.sources ] && ! grep -q "noble-updates" /etc/apt/sources.list.d/ubuntu.sources; then
  echo "Your Ubuntu apt sources lack noble-updates; ROS tools will conflict. Fix: Software & Updates, tick Updates."; exit 1
fi
sudo apt-get update
sudo apt-get install -y software-properties-common curl git
sudo add-apt-repository -y universe

# Official ROS 2 apt source (docs.ros.org, Jazzy installation page)
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  V=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
  [ -n "$V" ] || { echo "Could not reach GitHub to find the ROS apt source version. Check the internet."; exit 1; }
  curl -fL -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.${CODENAME}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
fi
# an older ROS install's apt source clashes with the new one (Open Robotics key migration guide)
sudo rm -f /etc/apt/sources.list.d/ros2.list /usr/share/keyrings/ros-archive-keyring.gpg

sudo apt-get update
sudo apt-get upgrade -y
sudo apt-get install -y \
  ros-jazzy-desktop \
  ros-jazzy-ros-gz \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim \
  ros-jazzy-slam-toolbox \
  ros-jazzy-teleop-twist-keyboard \
  python3-colcon-common-extensions python3-rosdep python3-numpy python3-pytest

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then sudo rosdep init; fi
rosdep update
grep -qxF 'source /opt/ros/jazzy/setup.bash' ~/.bashrc || echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
echo
echo "Installed. Open a NEW terminal, then run:  bash setup/check_setup.sh"
