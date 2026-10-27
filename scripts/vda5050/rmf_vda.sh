#!/usr/bin/env bash
# rmf_vda.sh - the laptop FMS for the VDA 5050 setup: VDA 5050 bridge + Open-RMF, on CycloneDDS localhost (no zenoh).
# Same commands as ~/Desktop/cmds_fleet / FMS_STARTUP_FOR_DASHBOARD.md, only the environment differs
# (dds/env_localhost.sh), so RMF shares the laptop's local ROS graph with the VDA 5050 bridge.
#
#   ./rmf_vda.sh start [limo1 limo2 hiwonder turtlebot]   # bridge (if not running) + schedule + dispatcher + adapters
#   ./rmf_vda.sh add hiwonder                             # one more adapter while RMF is running
#   ./rmf_vda.sh stop                                     # RMF and the bridge (robot watchdogs then hold the robots)
#   ./rmf_vda.sh status
# Default adapters: limo1 hiwonder.  Logs: <workspace>/log/vda_rmf/<name>.log
# Needs: Mosquitto on the laptop and the robots started in VDA mode (Fleet_VDA.sh start).
set -u
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"   # readlink: also works through a symlink
VDA_ROOT="$(cd "$HERE/../../src/vda5050_connector" && pwd)"   # scripts moved to scripts/vda5050 on 2026-10-27
ENV="source $VDA_ROOT/dds/env_localhost.sh >/dev/null"
WS="$(cd "$HERE/../.." && pwd)"   # the ros2_fleet workspace (any folder)
SRC=$WS/src
LOG=$WS/log/vda_rmf
declare -A ADAPTER=(
  [limo1]="limo1_fleet_adapter fleet_adapter -c $SRC/limo1_fleet/config/limo1_fleet_config.yaml -n $SRC/limo1_fleet/nav_graph/0.yaml"
  [limo2]="limo2_fleet_adapter fleet_adapter -c $SRC/limo2_fleet/config/limo2_fleet_config.yaml -n $SRC/limo2_fleet/nav_graph/0.yaml"
  [hiwonder]="hiwonder_fleet_adapter fleet_adapter -c $SRC/hiwonder_rmf_fleet/config/hiwonder_fleet_config.yaml -n $SRC/hiwonder_rmf_fleet/nav_graph/0.yaml"
  [turtlebot]="turtlebot_fleet_adapter fleet_adapter -c $SRC/turtlebot_rmf_fleet/config/turtlebot_fleet_config.yaml -n $SRC/turtlebot_rmf_fleet/nav_graph/0.yaml"
)
PATTERN='rmf_traffic_schedule|rmf_task_dispatcher|_fleet_adapter/fleet_adapter'
BRIDGE='fleet_vda5050_bridge/(talker|listener)|fleet_vda5050_bridge bridge.launch.py'

start_bridge() {
  if pgrep -f "fleet_vda5050_bridge/talker" >/dev/null; then echo "  bridge already running"; return; fi
  echo "  starting VDA 5050 bridge (talker + listener)"
  ( cd "$LOG" && setsid nohup bash -c "$ENV; exec ros2 launch fleet_vda5050_bridge bridge.launch.py" \
      </dev/null >"$LOG/bridge.log" 2>&1 & )
  for i in $(seq 1 20); do grep -q 'subscription(s)' "$LOG/bridge.log" 2>/dev/null && break; sleep 1; done
  sleep 3
  echo "  robots online: $(sed -E 's/\x1b\[[0-9;]*m//g' "$LOG/bridge.log" | grep -oE '\[[a-z0-9]+\] ONLINE' | sort -u | tr -d '[]' | awk '{print $1}' | tr '\n' ' ')"
}

running() { pgrep -f "$PATTERN" | while read -r p; do tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null | grep -qE "^/usr/bin/python3 /opt/ros|^python3|lib/rmf_|install/.*fleet_adapter" && echo "$p"; done; }

start_one() {   # name "cmd"
  echo "  starting $1"
  # run inside $LOG: rmf_traffic_schedule writes its .rmf_schedule_node.yaml into the current directory
  ( cd "$LOG" && setsid nohup bash -c "$ENV; exec ros2 run $2" </dev/null >"$LOG/$1.log" 2>&1 & )
}

case "${1:-}" in
  start|add)
    cmd=$1; shift; sel=("$@"); ((${#sel[@]})) || sel=(limo1 hiwonder)
    mkdir -p "$LOG"
    if [[ $cmd == start ]]; then
      [[ -n "$(running)" ]] && { echo "RMF already running (./rmf_vda.sh status / add / stop)"; exit 1; }
      start_bridge
      start_one schedule "rmf_traffic_ros2 rmf_traffic_schedule"; sleep 3
      start_one dispatcher "rmf_task_ros2 rmf_task_dispatcher"; sleep 3
    else
      for a in "${sel[@]}"; do pgrep -f "${a}_fleet_adapter/fleet_adapter" >/dev/null && { echo "$a adapter already running"; exit 1; }; done
    fi
    for a in "${sel[@]}"; do [[ -v ADAPTER[$a] ]] || { echo "unknown adapter $a"; continue; }; start_one "${a}_adapter" "${ADAPTER[$a]}"; done
    echo "  waiting for the adapters to register their robots (<= 90 s)..."
    for a in "${sel[@]}"; do
      for i in $(seq 1 90); do grep -q 'Registered' "$LOG/${a}_adapter.log" 2>/dev/null && break; grep -q 'Traceback' "$LOG/${a}_adapter.log" 2>/dev/null && break; sleep 1; done
      echo "  [$a] $(grep -hE 'Registered|SKIPPING|Traceback' "$LOG/${a}_adapter.log" | tail -1 | sed 's/^.*\]: //')"
    done ;;
  stop)
    p=$(running)
    if [[ -n "$p" ]]; then
      kill -INT $p 2>/dev/null; sleep 4; p=$(running); [[ -n "$p" ]] && kill -9 $p 2>/dev/null; echo "RMF stopped"
    else echo "RMF: nothing running"; fi
    b=$(pgrep -f "$BRIDGE")
    if [[ -n "$b" ]]; then
      kill -INT $b 2>/dev/null; sleep 3; b=$(pgrep -f "$BRIDGE"); [[ -n "$b" ]] && kill -9 $b 2>/dev/null; echo "bridge stopped"
    fi ;;
  status)
    pgrep -f "fleet_vda5050_bridge/talker" >/dev/null && echo "  bridge: running" || echo "  bridge: STOPPED"
    for n in schedule dispatcher limo1_adapter limo2_adapter hiwonder_adapter turtlebot_adapter; do
      [[ -f "$LOG/$n.log" ]] || continue
      case $n in schedule) pat=rmf_traffic_schedule ;; dispatcher) pat=rmf_task_dispatcher ;; *) pat="${n%_adapter}_fleet_adapter/fleet_adapter" ;; esac
      pgrep -f "$pat" >/dev/null && st=running || st=STOPPED
      echo "  $n: $st"
    done ;;
  *) sed -n '2,12p' "$0" ;;
esac
