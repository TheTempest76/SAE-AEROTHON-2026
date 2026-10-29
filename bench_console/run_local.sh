#!/usr/bin/env bash
# Start the bench console agent on this machine (laptop with the sim, or the Jetson) and keep it
# running after the terminal closes. UI: http://localhost:8765 here, http://<this-ip>:8765 elsewhere.
#
#   bench_console/run_local.sh            # start (no-op if already running)
#   bench_console/run_local.sh stop
#   bench_console/run_local.sh status
# Env: PORT (8765), BIND (0.0.0.0), LOG_DIR (~/skyscan_test_logs)
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$(dirname "$HERE")"
PORT="${PORT:-8765}"; BIND="${BIND:-0.0.0.0}"; LOG_DIR="${LOG_DIR:-$HOME/skyscan_test_logs}"
PIDFILE="$LOG_DIR/bench_console.pid"; OUT="$LOG_DIR/bench_console.out"
mkdir -p "$LOG_DIR"

running() { [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; }

case "${1:-start}" in
  stop)
    if running; then kill -INT "$(cat "$PIDFILE")"; rm -f "$PIDFILE"; echo "stopped"; else echo "not running"; fi ;;
  status)
    if running; then echo "running (pid $(cat "$PIDFILE")) on $BIND:$PORT, log $OUT"; else echo "not running"; exit 1; fi ;;
  start)
    if running; then echo "already running (pid $(cat "$PIDFILE"))"; exit 0; fi
    set +u
    source /opt/ros/humble/setup.bash
    source "$WS/install/setup.bash"
    set -u
    setsid nohup python3 "$HERE/jetson_agent.py" --port "$PORT" --bind "$BIND" --log-dir "$LOG_DIR" >"$OUT" 2>&1 &
    echo $! >"$PIDFILE"
    sleep 2
    if running; then echo "bench console running (pid $(cat "$PIDFILE")): http://localhost:$PORT  log $OUT"
    else echo "failed to start, see $OUT"; cat "$OUT"; exit 1; fi ;;
  *) echo "usage: $0 [start|stop|status]"; exit 2 ;;
esac
