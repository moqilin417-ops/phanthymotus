# Source me:  . perception/sim/env.sh
# A clean shell for the x86 native RTAB-Map build and replay. ~/.bashrc on
# this host sources unrelated overlays (Radar workspaces, a vision_opencv
# build linked against a deleted OpenCV 4.13) and prepends /usr/local/lib;
# any of those leaking into the build links the wrong cv_bridge/OpenCV.
_sim_here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export SIM_ROOT="${SIM_ROOT:-$HOME/work/native_x86}"
export SIM_CORE="$SIM_ROOT/core"          # rtabmap core install prefix
export SIM_ROS="$SIM_ROOT/rtabmap_ros"    # colcon merge-install base
export SIM_SRC="$SIM_ROOT/src"
export SIM_REPO="$(cd "$_sim_here/../.." && pwd)"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH ROS_PACKAGE_PATH
export LD_LIBRARY_PATH=""
export PATH="/usr/local/bin:/usr/bin:/bin:/usr/sbin:/sbin"
# ROS setup scripts read unset variables; tolerate callers using `set -u`.
case $- in *u*) _sim_nounset=1; set +u;; *) _sim_nounset=;; esac
# shellcheck disable=SC1091
. /opt/ros/humble/setup.bash
if [ -f "$SIM_ROS/setup.bash" ]; then . "$SIM_ROS/setup.bash"; fi
[ -n "$_sim_nounset" ] && set -u
unset _sim_nounset
export CMAKE_PREFIX_PATH="$SIM_CORE:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$SIM_CORE/lib:${LD_LIBRARY_PATH:-}"
# /usr/local/lib/cmake/opencv4 is an orphaned 4.13 config with no libraries.
export OpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4
# Never talk to the robot or the user's other ROS graphs from a replay.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-77}"
export ROS_LOCALHOST_ONLY=1
unset _sim_here
