#!/usr/bin/env bash
# robust_zenohd.sh - runs the Zenoh router with auto-restart and crash logging.
# Diagnosed 2026-09-29: intermittent Nav2 lifecycle "Failed to change state" errors
# on random nodes were traced to the router itself dying silently (not a Zenoh
# discovery race as first suspected) - whichever node was mid-service-call when
# the router died would fail, looking random. This script makes that failure
# mode visible (timestamped log) and self-healing (auto-restart).

source /opt/ros/humble/setup.bash
WS="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"   # the ros2_fleet workspace (any folder)
source "$WS/install/setup.bash"
unset ZENOH_CONFIG_OVERRIDE
# 2026-09-30: cap how long the router blocks on ONE congested link (default 5 s).
# On 2026-09-29 hiwonder2's Wi-Fi link clogged, every 5 s block stalled this router
# for ALL robots and the adapters' heartbeat missed the robots' 3 s watchdog -> the
# whole fleet halted. At 1 s the bad link is dropped (and reconnects) well inside 3 s.
export ZENOH_CONFIG_OVERRIDE='transport/link/tx/queue/congestion_control/block/wait_before_close=1000000'
export RUST_LOG=info,zenoh::net::routing::dispatcher::pubsub=off

# 2026-10-12: run the router binary directly. Through `ros2 run` (a Python wrapper) a
# killed wrapper left the real rmw_zenohd running as an orphan; this loop then relaunched
# into "Address already in use" every 2 s (20 000+ times on 2026-10-11).
ZENOHD="$WS/install/rmw_zenoh_cpp/lib/rmw_zenoh_cpp/rmw_zenohd"
LOG="$HOME/robust_zenohd.log"
MAX_LOG=$((50 * 1024 * 1024))
echo "=== robust_zenohd starting at $(date -Is) ===" >> "$LOG"

while true; do
    # A router that is still running (orphan from an earlier instance) keeps serving: wait
    # for it to exit instead of fighting it for port 7447.
    if pgrep -x rmw_zenohd >/dev/null; then
        echo "--- rmw_zenohd already running (pid $(pgrep -x rmw_zenohd | tr '\n' ' ')) - supervising it until it exits ---" >> "$LOG"
        while pgrep -x rmw_zenohd >/dev/null; do sleep 2; done
        echo "--- running rmw_zenohd exited at $(date -Is) ---" >> "$LOG"
    fi
    if [ "$(stat -c %s "$LOG" 2>/dev/null || echo 0)" -gt "$MAX_LOG" ]; then
        mv -f "$LOG" "$LOG.1"
        echo "=== log rotated at $(date -Is) (previous: $LOG.1) ===" >> "$LOG"
    fi
    echo "--- (re)launching rmw_zenohd at $(date -Is) ---" >> "$LOG"
    "$ZENOHD" >> "$LOG" 2>&1
    rc=$?
    echo "--- rmw_zenohd EXITED with code $rc at $(date -Is) - restarting in 2s ---" >> "$LOG"
    sleep 2
done
