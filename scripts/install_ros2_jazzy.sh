#!/usr/bin/env bash
# Installe ROS 2 Jazzy + Gazebo Harmonic + dépendances du projet (Ubuntu 24.04).
# Suit la procédure officielle : https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
set -euo pipefail

. /etc/os-release
if [ "${VERSION_CODENAME}" != "noble" ]; then
  echo "Ce script vise Ubuntu 24.04 (noble) ; détecté : ${VERSION_CODENAME}" >&2
  exit 1
fi

sudo apt update
sudo apt install -y software-properties-common curl locales
sudo add-apt-repository -y universe
sudo locale-gen en_US en_US.UTF-8

# Dépôt ROS 2 (paquet ros2-apt-source : clé + sources)
VER=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
      | grep -F '"tag_name"' | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${VER}/ros2-apt-source_${VER}.${VERSION_CODENAME}_all.deb"
sudo apt install -y /tmp/ros2-apt-source.deb

sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-teleop-twist-keyboard \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-pytest

sudo rosdep init 2>/dev/null || true
rosdep update

grep -qxF 'source /opt/ros/jazzy/setup.bash' ~/.bashrc \
  || echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc

echo "Installation terminée. Ouvrez un nouveau terminal puis : ros2 --help ; gz sim --version"
