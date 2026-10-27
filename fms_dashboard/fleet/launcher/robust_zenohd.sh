#!/usr/bin/env bash
# robust_zenohd.sh - runs the Zenoh router with auto-restart and crash logging.
# Diagnosed 2026-09-29: intermittent Nav2 lifecycle "Failed to change state" errors
# on random nodes were traced to the router itself dying silently (not a Zenoh
# discovery race as first suspected) - whichever node was mid-service-call when
# the router died would fail, looking random. This script makes that failure
# mode visible (timestamped log) and self-healing (auto-restart).

source /opt/ros/humble/setup.bash
source "$HOME/ws_rmw_zenoh/install/setup.bash"
unset ZENOH_CONFIG_OVERRIDE
# 2026-09-30: cap how long the router blocks on ONE congested link (default 5 s).
# On 2026-09-29 hiwonder2's Wi-Fi link clogged, every 5 s block stalled this router
# for ALL robots and the adapters' heartbeat missed the robots' 3 s watchdog -> the
# whole fleet halted. At 1 s the bad link is dropped (and reconnects) well inside 3 s.
export ZENOH_CONFIG_OVERRIDE='transport/link/tx/queue/congestion_control/block/wait_before_close=1000000'
export RUST_LOG=info,zenoh::net::routing::dispatcher::pubsub=off

LOG="$HOME/robust_zenohd.log"
echo "=== robust_zenohd starting at $(date -Is) ===" >> "$LOG"

while true; do
    echo "--- (re)launching rmw_zenohd at $(date -Is) ---" >> "$LOG"
    ros2 run rmw_zenoh_cpp rmw_zenohd >> "$LOG" 2>&1
    rc=$?
    echo "--- rmw_zenohd EXITED with code $rc at $(date -Is) - restarting in 2s ---" >> "$LOG"
    sleep 2
done
