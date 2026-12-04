#!/usr/bin/env bash
# Verify the x86 native build before any replay. Exits non-zero on the first
# failed check; prints one PASS/FAIL line per check.
set -uo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; . "$here/env.sh"; . "$here/pins.sh"
perception="$SIM_REPO/perception"; fail=0
# Checks are `producer | grep -q`: with pipefail an early grep exit SIGPIPEs the
# producer, failing a match and, under `!`, passing a real problem. Inside a
# check only grep's own verdict counts.
check() { if (set +o pipefail; eval "$2") >/tmp/sim_verify_last.log 2>&1; then echo "PASS  $1"; else echo "FAIL  $1"; sed 's/^/      /' /tmp/sim_verify_last.log | tail -15; fail=1; fi; }

check "Dockerfile pins unchanged" \
  "grep -q 'RTABMAP_CORE_COMMIT=$RTABMAP_CORE_COMMIT' $perception/Dockerfile.jetson && grep -q 'RTABMAP_ROS_COMMIT=$RTABMAP_ROS_COMMIT' $perception/Dockerfile.jetson"
check "system cv_bridge loads (OpenCV restored)" "! ldd /opt/ros/humble/lib/libcv_bridge.so | grep -q 'not found'"
check "no foreign overlay on AMENT_PREFIX_PATH" "! echo \"\$AMENT_PREFIX_PATH\" | tr ':' '\n' | grep -v -e '^/opt/ros/humble\$' -e '^$SIM_ROS\$' | grep -q ."
bin="$SIM_ROS/lib/rtabmap_odom/rgbd_odometry"
check "rgbd_odometry built in sim prefix" "test -x $bin"
check "rgbd_odometry resolves all libraries" "! ldd $bin | grep -q 'not found'"
check "rgbd_odometry links patched core, OpenCV 4.5" "ldd $bin | grep -q '$SIM_CORE/lib/librtabmap_core' && ldd $bin | grep -q 'libopencv_core.so.4.5d' && ! ldd $bin | grep -q 'opencv_core.so.4.1[0-9]'"
check "ament resolves rtabmap_odom to sim prefix" "test \"\$(ros2 pkg prefix rtabmap_odom)\" = '$SIM_ROS'"
check "runtime require_runtime() finds it" "cd $perception && python3 -c 'from plugins.rgbd_odometry_runtime import require_runtime; print(require_runtime())'"
for m in rtabmap_odom/motus_rotation_hint_v1 rtabmap_slam/motus_visual_recovery_v1 rtabmap_slam/motus_scan_origin_recovery_v1 \
         rtabmap_slam/motus_chassis_origin_recovery_v1 rtabmap_slam/motus_temporal_ground_height_v1; do
  check "marker $m" "test -s $SIM_ROS/share/$m"
done
has_string() { strings "$1" | grep -q "$2"; }
check "patched parameter motus_rotation_hint in librtabmap_odom" "has_string '$SIM_ROS/lib/librtabmap_odom.so' motus_rotation_hint"
check "patched flow pyramid parameter in core" "has_string '$SIM_CORE/lib/librtabmap_core.so.0.22.1' CorFlowPyramidWithGuess"

# Native C++ unit tests shipped with the patches.
out="$SIM_ROOT/work/native-tests"; mkdir -p "$out"
inc=(-I "$perception/native/rtabmap" -I "$SIM_CORE/include/rtabmap-0.22" $(pkg-config --cflags opencv4 eigen3 2>/dev/null) -I /usr/include/pcl-1.12)
libs=(-L "$SIM_CORE/lib" -Wl,-rpath,"$SIM_CORE/lib" -lrtabmap_core -lrtabmap_utilite $(pkg-config --libs opencv4) -lsqlite3 -lz)
check "native test rotation_hint" "g++ -std=c++17 -Wall -Wextra -Werror -pedantic -I $perception/native/rtabmap $perception/tests/native/test_rotation_hint.cpp -o $out/rotation_hint && for c in exact_stamp missing_late dropped_failed clear_anchor invalid stale rotation bounded reset; do $out/rotation_hint \$c || exit 1; done"
# Self-contained tests run here. Some take an argument (a scratch database).
# verified_leaf, wall_alignment and visual_recovery replay recorded map
# databases (same.db, different.db, a source map and node id) that are not in
# this repository; they are compiled to prove the patched headers build, then
# reported as SKIP rather than run without their inputs.
native_test() { # name [args...]
  local t="$1"; shift
  g++ -std=c++17 -O1 "${inc[@]}" "$perception/tests/native/test_$t.cpp" -o "$out/$t" "${libs[@]}" || return 1
  local d; d="$(mktemp -d)"; (cd "$d" && "$out/$t" "$@")
}
check "native test last_parameters" "native_test last_parameters"
check "native test ground_height" "native_test ground_height"
check "native test sqlite_busy" "native_test sqlite_busy \"\$(mktemp -d)/busy.db\""
for t in verified_leaf wall_alignment visual_recovery; do
  check "native test $t compiles" "g++ -std=c++17 -O1 ${inc[*]} $perception/tests/native/test_$t.cpp -o $out/$t ${libs[*]}"
  echo "SKIP  native test $t run: needs recorded map databases not in the repo"
done

# Data side: playable merged bags with the topics the card consumes.
for b in bag bag-main bag-resumed; do
  check "bag $b playable with camera+IMU topics" "ros2 bag info $HOME/data/bumi/$b | grep -q '/ubuntu/camera/color ' && ros2 bag info $HOME/data/bumi/$b | grep -q '/ubuntu/camera/depth ' && ros2 bag info $HOME/data/bumi/$b | grep -q '/ubuntu/state/imu_calibrated '"
done
[ "$fail" = 0 ] && echo "ALL CHECKS PASSED" || { echo "SOME CHECKS FAILED"; exit 1; }
