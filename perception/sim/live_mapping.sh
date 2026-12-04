#!/usr/bin/env bash
# Map Bumi bags with the robot's three cards and watch it live in rviz2.
#   bash perception/sim/live_mapping.sh <map name> [map_bags.py args]
#   bash perception/sim/live_mapping.sh bumi_live
#   bash perception/sim/live_mapping.sh test --bags ~/data/bumi/bag-main --duration 60
# Default bags: all three. Close rviz2 or Ctrl-C to stop (the map is saved first).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; . "$here/env.sh"
name="${1:?usage: $0 <map name> [map_bags.py args]}"; shift
args=("$@")
[[ " ${args[*]-} " == *" --bags "* ]] || args+=(--bags "$HOME/data/bumi/bag" "$HOME/data/bumi/bag-main" "$HOME/data/bumi/bag-resumed")
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done; wait 2>/dev/null || true; }
trap cleanup EXIT INT TERM
start="$HOME/data/bumi/bag.start-leg.json"
[ -f "$start" ] || python3 "$here/make_start_args.py" --bag "$HOME/data/bumi/bag" --out "$start" --leg
view_args=(--start "$start")
for ((i=0; i<${#args[@]}; i++)); do
    if [ "${args[i]}" = "--mount-rotation" ] && [ $((i+1)) -lt ${#args[@]} ]; then
        view_args+=(--mount "${args[i+1]}")
    fi
done
python3 "$here/view_mapping.py" "${view_args[@]}" & pids+=($!)
rviz2 -d "$here/mapping.rviz" >/tmp/sim_rviz_mapping.log 2>&1 & pids+=($!)
python3 "$here/map_bags.py" --name "$name" "${args[@]}"
echo "[live] map '$name' saved under ~/data/bumi/maps; close rviz2 to exit"
wait "${pids[1]}" || true
