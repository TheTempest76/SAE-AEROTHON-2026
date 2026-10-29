#!/usr/bin/env bash
# Fly the demo mission in the sim (stand-in autopilot, isolated ROS domain), record the camera and
# measure search coverage. Leaves nothing running.
#
#   tools/coverage/run_search.sh <out_dir> [arena.yaml] [readable_fraction]
#
# Tip: for a coverage test give Target A a code that is not in the field (data: "SKYSCAN TARGET:T9"
# in a copy of arena.yaml) so the whole pattern is flown instead of stopping at the target.
OUT=$1; ARENA=${2:-}; FRAC=${3:-0.5}
WS="$(cd "$(dirname "$0")/../.." && pwd)"; HERE="$WS/tools/coverage"
mkdir -p "$OUT"; cd "$WS"
source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_TEST:-73}
ARG=""; [ -n "$ARENA" ] && ARG="arena_config:=$ARENA"
setsid ros2 launch skyscan_mission demo.launch.py headless:=true autopilot:=internal $ARG > "$OUT/run.log" 2>&1 &
LP=$!
setsid python3 "$HERE/record.py" "$OUT/run.jsonl" > /dev/null 2>&1 &
RP=$!
t0=$(date +%s)
until grep -qE "mission complete|demo_mission-6\]: process has died|Traceback" "$OUT/run.log" || [ $(( $(date +%s) - t0 )) -gt 900 ]; do sleep 3; done
kill -INT -- -$LP -$RP 2>/dev/null; sleep 5; kill -9 -- -$LP -$RP 2>/dev/null
grep -E "demo_mission|EVENT" "$OUT/run.log" | sed 's/.*\]: //; s/\x1b\[[0-9;]*m//g' | grep -v "^sim event"
echo "red-zone / collision events: $(grep -c "'type': 'red_zone'\|'type': 'collision'" "$OUT/run.log")"
python3 "$HERE/analyse.py" "$OUT/run.jsonl" "${ARENA:-$WS/src/skyscan_sim/config/arena.yaml}" "$OUT/coverage.png" "$FRAC"
