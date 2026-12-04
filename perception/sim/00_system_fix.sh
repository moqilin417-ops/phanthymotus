#!/usr/bin/env bash
# Run once with sudo:  sudo bash perception/sim/00_system_fix.sh
# 1. Restores the Ubuntu OpenCV 4.5 files that dpkg still lists as installed
#    but that were deleted from disk (likely an OpenCV 4.13 `make uninstall`).
#    Without them /opt/ros/humble/lib/libcv_bridge.so cannot load.
# 2. Installs build/run dependencies of the pinned native RTAB-Map build.
# Does not touch ~/.bashrc, /usr/local, or any ROS overlay.
set -euo pipefail
[ "$(id -u)" -eq 0 ] || { echo "run with sudo" >&2; exit 1; }
apt-get update
mapfile -t ocv < <(dpkg-query -W -f='${db:Status-Abbrev} ${Package}\n' 'libopencv*' 'opencv-data' 2>/dev/null | awk '$1=="ii"{print $2}')
echo "[fix] reinstalling ${#ocv[@]} OpenCV packages"
apt-get install -y --reinstall "${ocv[@]}"
apt-get install -y --no-install-recommends \
  git cmake ccache build-essential python3-dev python3-colcon-common-extensions \
  libpcl-dev libeigen3-dev libsqlite3-dev zlib1g-dev libssl-dev \
  libboost-system-dev libboost-filesystem-dev libboost-thread-dev libboost-python-dev \
  ros-humble-cv-bridge ros-humble-image-geometry ros-humble-image-transport \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-diagnostic-updater \
  ros-humble-laser-geometry ros-humble-message-filters ros-humble-tf2-ros \
  ros-humble-tf2-eigen ros-humble-tf2-geometry-msgs ros-humble-rosbag2-storage-default-plugins
echo "[fix] check:"
env -i PATH=/usr/bin:/bin ldd /opt/ros/humble/lib/libcv_bridge.so | grep -E "opencv_core|not found" || true
