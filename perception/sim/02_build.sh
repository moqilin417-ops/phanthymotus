#!/usr/bin/env bash
# Build the pinned, patched RTAB-Map core + Humble wrapper on x86 (no root).
# Mirrors perception/Dockerfile.jetson: same commits, same patches in the
# same order, same CMake feature set, same colcon package groups. Installs to
# $SIM_ROOT only; nothing is written under /opt or /usr.
#   bash perception/sim/02_build.sh [core|ros|all]   (default all)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; . "$here/env.sh"; . "$here/pins.sh"
native="$SIM_REPO/perception/native/rtabmap"
what="${1:-all}"
jobs="${SIM_JOBS:-$(( $(nproc) > 2 ? $(nproc) - 2 : 1 ))}"
command -v ccache >/dev/null && launcher=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache) || launcher=()
export CCACHE_DIR="$SIM_ROOT/ccache"

preflight() {
  local miss
  miss=$(ldd /opt/ros/humble/lib/libcv_bridge.so | grep 'not found' || true)
  if [ -n "$miss" ]; then
    echo "[build] system cv_bridge cannot load OpenCV:"; echo "$miss"
    echo "[build] run: sudo bash $here/00_system_fix.sh"; exit 1
  fi
  test -f "$OpenCV_DIR/OpenCVConfig.cmake" || { echo "[build] missing $OpenCV_DIR"; exit 1; }
  { [ "$(git -C "$SIM_SRC/rtabmap" rev-parse HEAD 2>/dev/null)" = "$RTABMAP_CORE_COMMIT" ] ||
    [ "$(cat "$SIM_SRC/rtabmap/.motus_core_commit" 2>/dev/null)" = "$RTABMAP_CORE_COMMIT" ]; } ||
    { echo "[build] pinned core source missing; run 01_fetch.sh"; exit 1; }
  test -d "$SIM_SRC/ws/src/rtabmap_ros/rtabmap_odom" || { echo "[build] run 01_fetch.sh"; exit 1; }
}

build_core() {
  local work="$SIM_ROOT/work/rtabmap"
  rm -rf "$work"; mkdir -p "$SIM_ROOT/work"
  cp -a "$SIM_SRC/rtabmap" "$work"   # patch a copy, never the fetched checkout
  # A tarball checkout has no .git; `git apply` needs a repository to anchor paths.
  [ -d "$work/.git" ] || git -C "$work" init -q
  for p in rotation_hint_core flow_pyramid_core last_parameters_core verified_leaf_core \
           sqlite_busy_core toro_edge_order_core vertical_odometry_core; do
    git -C "$work" apply --check "$native/$p.patch"
    git -C "$work" apply "$native/$p.patch"
    echo "[build] applied $p"
  done
  cmake -S "$work" -B "$SIM_ROOT/work/core-build" "${launcher[@]}" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17 -DCMAKE_INSTALL_PREFIX="$SIM_CORE" \
    -DCMAKE_INSTALL_RPATH="$SIM_CORE/lib" -DOpenCV_DIR="$OpenCV_DIR" \
    -DBUILD_APP=OFF -DBUILD_TOOLS=OFF -DBUILD_EXAMPLES=OFF -DWITH_QT=OFF \
    -DWITH_GTSAM=OFF -DWITH_OPEN3D=OFF -DWITH_G2O=OFF -DWITH_TORO=ON \
    -DWITH_CERES=OFF -DWITH_PYTHON=OFF -DWITH_TORCH=OFF -DWITH_POINTMATCHER=OFF \
    -DWITH_PDAL=OFF -DWITH_OCTOMAP=OFF -DWITH_OPENNI=OFF -DWITH_OPENNI2=OFF \
    -DWITH_FREENECT=OFF -DWITH_FREENECT2=OFF -DWITH_K4A=OFF \
    -DWITH_REALSENSE=OFF -DWITH_REALSENSE2=OFF -DWITH_ZED=OFF -DWITH_ZEDOC=OFF \
    -DWITH_FLYCAPTURE2=OFF -DWITH_DC1394=OFF -DWITH_MYNTEYE=OFF \
    -DWITH_OPENGV=OFF -DWITH_MRPT=OFF -DWITH_VERTIGO=OFF -DWITH_FASTCV=OFF
  cmake --build "$SIM_ROOT/work/core-build" --target install --parallel "$jobs"
}

colcon_group() { # packages...
  local ws="$SIM_ROOT/work/ws"
  ( cd "$ws" && MAKEFLAGS="-j$jobs" colcon build --event-handlers console_cohesion+ \
      --merge-install --install-base "$SIM_ROS" --packages-select "$@" --cmake-args \
      -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17 -DBUILD_TESTING=OFF "${launcher[@]}" \
      -DOpenCV_DIR="$OpenCV_DIR" -DRTABMap_DIR="$SIM_CORE/lib/rtabmap-0.22" \
      -DPython3_EXECUTABLE=/usr/bin/python3 \
      "-DCMAKE_INSTALL_RPATH=$SIM_ROS/lib;$SIM_CORE/lib;/opt/ros/humble/lib" \
      -DCMAKE_DISABLE_FIND_PACKAGE_octomap_msgs=TRUE \
      -DCMAKE_DISABLE_FIND_PACKAGE_grid_map_ros=TRUE )
  # Later groups must see what earlier ones installed.
  set +u; . "$SIM_ROS/setup.bash"; set -u
}

build_ros() {
  local ws="$SIM_ROOT/work/ws"
  rm -rf "$ws"; mkdir -p "$ws"; cp -a "$SIM_SRC/ws/src" "$ws/src"
  # Same groups and patch points as the Dockerfile. pcl_ros, cv_bridge,
  # image_transport, diagnostics and laser_geometry come from apt here,
  # exactly as the Dockerfile skips them when `ros2 pkg prefix` finds them.
  colcon_group tf2 tf2_ros tf2_py tf2_ros_py tf2_eigen tf2_geometry_msgs message_filters
  colcon_group rtabmap_msgs rtabmap_conversions rtabmap_sync
  git -C "$ws/src/rtabmap_ros" init -q 2>/dev/null || true
  git -C "$ws/src/rtabmap_ros" apply "$native/bounded_preview_util_ros.patch"
  colcon_group rtabmap_util
  git -C "$ws/src/rtabmap_ros" apply --check "$native/rotation_hint_ros.patch"
  git -C "$ws/src/rtabmap_ros" apply "$native/rotation_hint_ros.patch"
  cp "$native/RotationHintBuffer.h" "$ws/src/rtabmap_ros/rtabmap_odom/include/rtabmap_odom/"
  colcon_group rtabmap_odom
  git -C "$ws/src/rtabmap_ros" apply --check "$native/visual_recovery_ros.patch"
  git -C "$ws/src/rtabmap_ros" apply "$native/visual_recovery_ros.patch"
  git -C "$ws/src/rtabmap_ros" apply "$native/bounded_preview_ros.patch"
  cp "$native"/VisualRecovery.h "$native"/WallAlignment.h "$native"/GroundHeight.h \
     "$ws/src/rtabmap_ros/rtabmap_slam/include/rtabmap_slam/"
  colcon_group rtabmap_slam
  # Capability markers the runtime probes (Dockerfile.jetson, same text).
  mkdir -p "$SIM_ROS/share/rtabmap_odom" "$SIM_ROS/share/rtabmap_slam"
  printf '%s\n' 'motus_rotation_hint/1' > "$SIM_ROS/share/rtabmap_odom/motus_rotation_hint_v1"
  for m in visual_recovery scan_origin_recovery chassis_origin_recovery temporal_ground_height; do
    printf '%s\n' "motus_$m/1" > "$SIM_ROS/share/rtabmap_slam/motus_${m}_v1"
  done
}

preflight
case "$what" in
  core) build_core ;;
  ros)  build_ros ;;
  all)  build_core; build_ros ;;
  *) echo "usage: $0 [core|ros|all]"; exit 2 ;;
esac
echo "[build] $what done. Next: bash $here/03_verify.sh"
