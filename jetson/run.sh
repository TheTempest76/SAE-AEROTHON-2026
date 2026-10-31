#!/usr/bin/env bash
# Mission 2 on the Jetson. From the repo root after git pull:
#   ./jetson/run.sh              pilot takes off in LOITER over Target A, switching to GUIDED starts it
#   ./jetson/run.sh --auto       the script arms and takes off (drone on Target A)
#   ./jetson/run.sh --bench      no flying: check the camera and markers
#   ./jetson/run.sh --servo      no flying: move servo 9 high, then low, to check the drop
# Anything else is passed to demo_mission.py (e.g. --camera /dev/video1, --connection /dev/ttyACM0).
set -e
cd "$(dirname "$0")"

# run inside tmux, so a dropped SSH session doesn't touch the mission: after a drop, ssh back in and
# run ./jetson/run.sh again (or tmux attach -t mission) to see it. Ctrl-b then d leaves it running.
if [ -z "$TMUX" ] && command -v tmux >/dev/null; then
  exec tmux new-session -A -s mission "$(printf '%q ' "$PWD/run.sh" "$@"); echo; read -p 'finished - Enter to close'"
fi
command -v tmux >/dev/null || echo "tip: sudo apt install tmux (keeps the screen after an SSH drop; the mission keeps flying anyway)"

python3 -c "import pymavlink, cv2; cv2.aruco" 2>/dev/null || {
  echo "installing pymavlink + opencv-contrib..."
  python3 -m pip install --user pymavlink opencv-contrib-python-headless numpy
}

args=()
for a in "$@"; do
  case "$a" in
    --auto) args+=(--auto-takeoff) ;;
    *) args+=("$a") ;;
  esac
done
exec python3 demo_mission.py "${args[@]}"
