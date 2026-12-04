#!/usr/bin/env bash
# Fetch the pinned sources once (no root). Resumable; verifies sha256.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; . "$here/env.sh"; . "$here/pins.sh"
mkdir -p "$SIM_SRC/ws/src" "$SIM_ROOT/cache"
core="$SIM_SRC/rtabmap"
stamp="$core/.motus_core_commit"
core_ok() { [ "$(git -C "$core" rev-parse HEAD 2>/dev/null)" = "$RTABMAP_CORE_COMMIT" ] ||
            [ "$(cat "$stamp" 2>/dev/null)" = "$RTABMAP_CORE_COMMIT" ]; }
core_git() { # Dockerfile method: shallow, blob-filtered, sparse.
  mkdir -p "$core"; git -C "$core" init -q
  git -C "$core" remote add origin https://github.com/introlab/rtabmap.git 2>/dev/null || true
  git -C "$core" config http.lowSpeedLimit 1024; git -C "$core" config http.lowSpeedTime 60
  for i in 1 2; do
    git -C "$core" fetch --depth=1 --filter=blob:none origin "$RTABMAP_CORE_COMMIT" && break
    [ "$i" = 2 ] && return 1; sleep 5
  done
  git -C "$core" sparse-checkout init --cone
  git -C "$core" sparse-checkout set cmake_modules corelib utilite
  git -C "$core" checkout -q --detach "$RTABMAP_CORE_COMMIT"
  [ "$(git -C "$core" rev-parse HEAD)" = "$RTABMAP_CORE_COMMIT" ]
}
core_tarball() { # Fallback for flaky links: one resumable HTTP download.
  local tgz="$SIM_ROOT/cache/rtabmap-$RTABMAP_CORE_COMMIT.tar.gz" sum="$SIM_ROOT/cache/rtabmap-$RTABMAP_CORE_COMMIT.sha256"
  for i in 1 2 3 4 5; do
    [ -f "$tgz" ] && gzip -t "$tgz" 2>/dev/null && break   # cached and intact
    curl -fL --http1.1 -C - --connect-timeout 30 --speed-limit 1024 --speed-time 60 \
      "https://codeload.github.com/introlab/rtabmap/tar.gz/$RTABMAP_CORE_COMMIT" -o "$tgz.part" \
      && gzip -t "$tgz.part" && mv "$tgz.part" "$tgz" && break
    [ "$i" = 5 ] && return 1; sleep 5
  done
  # No upstream hash is pinned for this archive: record it on first use and
  # refuse a later download whose bytes differ.
  if [ -f "$sum" ]; then sha256sum -c "$sum"; else sha256sum "$tgz" > "$sum"; fi
  # List once into a file: `tar | head` dies of SIGPIPE under pipefail.
  local list="$SIM_ROOT/cache/rtabmap-$RTABMAP_CORE_COMMIT.list" top
  tar -tzf "$tgz" > "$list"
  top="$(sed -n '1s|/.*||p' "$list")"
  [ "$top" = "rtabmap-$RTABMAP_CORE_COMMIT" ] || { echo "[fetch] archive is $top"; return 1; }
  rm -rf "$core"; mkdir -p "$core"
  tar -xzf "$tgz" --strip-components=1 -C "$core" "$top/cmake_modules" "$top/corelib" "$top/utilite" \
    $(grep -E "^$top/[^/]+$" "$list" | grep -v -E '\.(png|jpg|db)$' || true)
  echo "$RTABMAP_CORE_COMMIT" > "$stamp"
}
if ! core_ok; then
  # SIM_CORE_VIA=tarball skips git entirely on links where partial clone stalls.
  if [ "${SIM_CORE_VIA:-git}" = tarball ]; then core_tarball
  else core_git || { echo "[fetch] git fetch failed; using codeload tarball"; rm -rf "$core"; core_tarball; }
  fi
fi
core_ok
echo "[fetch] core $RTABMAP_CORE_COMMIT ok"
fetch() { # name repo commit sha256
  local tgz="$SIM_ROOT/cache/$1-$3.tar.gz" dst="$SIM_SRC/ws/src/$1"
  if ! printf '%s  %s\n' "$4" "$tgz" | sha256sum -c --status - 2>/dev/null; then
    for i in 1 2 3; do
      curl -fL --http1.1 --connect-timeout 30 --max-time 1800 --speed-limit 1024 --speed-time 60 \
        "https://codeload.github.com/$2/tar.gz/$3" -o "$tgz.part" && mv "$tgz.part" "$tgz" && break
      [ "$i" = 3 ] && exit 1; sleep 5
    done
  fi
  printf '%s  %s\n' "$4" "$tgz" | sha256sum -c -
  rm -rf "$dst"; mkdir -p "$dst"; tar -xzf "$tgz" --strip-components=1 -C "$dst"
}
fetch rtabmap_ros introlab/rtabmap_ros "$RTABMAP_ROS_COMMIT" "$RTABMAP_ROS_SHA256"
fetch message_filters ros2/message_filters "$MESSAGE_FILTERS_COMMIT" "$MESSAGE_FILTERS_SHA256"
fetch geometry2 ros2/geometry2 "$GEOMETRY2_COMMIT" "$GEOMETRY2_SHA256"
echo "[fetch] done -> $SIM_SRC"
