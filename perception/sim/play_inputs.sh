#!/usr/bin/env bash
# Play only the rgbd_odometry card inputs from a merged Bumi bag.
# Humble's `ros2 bag play` has no exclude/regex, so this is a whitelist: the
# recorded native outputs (/rgbd_*, /rgbd_odometry/*, /pointcloud_slam/*) are
# never republished and cannot mix with what the local build produces.
#   bash perception/sim/play_inputs.sh ~/data/bumi/bag [--rate 0.5] [extra ros2 bag play args]
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; . "$here/env.sh"
bag="${1:?usage: $0 <bag dir> [ros2 bag play args]}"; shift
topics=(/ubuntu/camera/color /ubuntu/camera/depth /ubuntu/state/imu_calibrated
        /ubuntu/camera/rgbd/body_mount /ubuntu/odometry_input/info /tf_static)
echo "[play] domain $ROS_DOMAIN_ID localhost-only; topics: ${topics[*]}"
exec ros2 bag play "$bag" --topics "${topics[@]}" "$@"
