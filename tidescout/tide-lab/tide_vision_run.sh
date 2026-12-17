#!/usr/bin/env bash
# Run from the Ubuntu tide-lab directory, using the shared CONTROL folder.
set -e
share=$(cd "$(dirname "$0")" && pwd)
case "${1:-}" in
  mission|burst|gray|all) ;;
  *) echo "usage: bash tide_vision_run.sh mission|burst|gray|all"; exit 2 ;;
esac
test -f "$share/tide_export.py"
cmp "$share/tide_vision_v2.py" ./tide_vision_v2.py
source /opt/ros/humble/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1 ROS_DOMAIN_ID=95 IGN_PARTITION=tidescout95 ROS_LOCALHOST_ONLY=1
export TIDE_MODE=vision TIDE_FAULT="$1" TIDE_SPEED=0 TIDE_ORDER=0 TIDE_VISION=1 TIDE_PLANNER=nav2
if [[ "$1" == all ]]; then
    export TIDE_MODE=all TIDE_FAULT=mission TIDE_SPEED=1 TIDE_ORDER=1 TIDE_PLANNER=astar
fi
log=$(mktemp)
trap 'rm -f "$log"' EXIT
python3 -u - "$1" <<'PY' | tee "$log"
import os
import sys, mission, tide_vision_v2
mission.Confidence = tide_vision_v2.Confidence
mission.aim = tide_vision_v2.aim
print("VISION V2", sys.argv[1])
raise SystemExit(mission.main(os.environ['TIDE_FAULT']))
PY
status=${PIPESTATUS[0]}
batch=$(sed -n 's/^RESULTS //p' "$log")
if [[ -z "$batch" || ! -f "$batch/experiment.json" ]]; then
    echo "No experiment record; check launch output."
    exit 1
fi
sha256sum tide_vision_v2.py > "$batch/vision_v2.sha256"
if [[ "$TIDE_MODE" == all && "${PWD##*/}" == margin140-* ]]; then
    cp search.py "$batch/search_used.py"
    echo 'enhanced global cost < 140' > "$batch/planner_variant.txt"
fi
python3 "$share/tide_export.py" "${batch##*/}" "$TIDE_MODE"
exit "$status"
