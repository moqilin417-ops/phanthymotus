#!/usr/bin/env bash
# One command: card + native RTAB-Map + rviz2, then replay a bag through them.
#   bash perception/sim/live.sh ~/data/bumi/bag [replay_now.py args, e.g. --rate 0.5 --start 10]
# Writes ~/data/bumi/<bag>.live.jsonl (+ .estimator.log). Close rviz2 or Ctrl-C to end.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; . "$here/env.sh"
bag="$(cd "${1:?usage: $0 <bag dir> [replay args]}" && pwd)"; shift
name="$(basename "$bag")"; start="$(dirname "$bag")/$name.start.json"
[ -f "$start" ] || python3 "$here/make_start_args.py" --bag "$bag" --out "$start"
out="$(dirname "$bag")/$name.live.jsonl"
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done; wait 2>/dev/null || true; }
trap cleanup EXIT INT TERM
python3 "$here/run_card.py" --start "$start" --out "$out" --idle 3600 & pids+=($!)
python3 "$here/view_live.py" --start "$start" & pids+=($!)
rviz2 -d "$here/replay.rviz" >/tmp/sim_rviz.log 2>&1 & rviz=$!; pids+=($rviz)
sleep 4
python3 "$here/replay_now.py" --bag "$bag" "$@" || true
echo "[live] replay finished; close rviz2 (or Ctrl-C) to stop the card and save $out"
wait "$rviz" || true
