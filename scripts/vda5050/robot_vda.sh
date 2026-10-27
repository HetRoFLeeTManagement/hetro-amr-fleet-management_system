#!/bin/bash
# robot_vda.sh start|stop|status|restart-vda|bringup|nav|watchdog|payload|vda|stop-own
#   (runs ON the robot; deployed by Fleet_VDA.sh from the laptop)
#   restart-vda = only the VDA 5050 node (after a code deploy) - bringup, Nav2/AMCL and watchdog keep running
#   bringup|nav|watchdog|payload|vda = one step on its own; stop-own = stop only what these steps started
#   (use those two on a robot someone else is working on: `stop` kills every ROS / jack process on it)
#
# VDA 5050 layout (2026-10-14): the robot's ROS stays on the robot - CycloneDDS restricted to 127.0.0.1
# (cyclonedds_localhost.xml, domain 0, no Zenoh router). The ONLY link to the laptop is the VDA 5050 robot
# node (fleet_vda5050_robot) talking MQTT to the broker on the laptop.
# Same steps / same robot launch files as robot_zenoh.sh (which stays as the Zenoh fallback):
#   1/4 bringup -> 2/4 Nav2 -> 3/4 RMF watchdog (+ payload server on limo2) -> 4/4 VDA 5050 robot node
# Nothing in the robot's ROS / Nav2 configuration is changed: the middleware is chosen by environment only.
# Config comes from env vars set by Fleet_VDA.sh.

NS="${ROBOT_NS:-limo1}"
WS="${WS_DIR:-/workspace}"
VWS="${VDA_WS:-/root/vda5050_ws}"
BRINGUP_PKG="${BRINGUP_PKG:-limo_bringup}"
BRINGUP_LAUNCH="${BRINGUP_LAUNCH:-limo_start.launch.py}"
NAV_PKG="${NAV_PKG:-limo_bringup}"
NAV_LAUNCH="${NAV_LAUNCH:-${NS}_navigation.launch.py}"
WATCHDOG="${WATCHDOG:-}"
PAYLOAD_SERVER="${PAYLOAD_SERVER:-}"
FLEET="${FLEET_NAME:-limo1_fleet}"
NAV_READY="${NAV_READY:-1}"
EXTRA_ENV="${EXTRA_ENV:-}"
LOGDIR="$WS/vda_logs"
# every process of a robot stack (Zenoh or VDA mode) - so a switch from one mode to the other leaves nothing behind
MATCH='rmw_zenohd|ros2 launch|component_container|ekf_node|nav2_|amcl|controller_server|planner_server|bt_navigator|behavior_server|waypoint_follower|velocity_smoother|lifecycle_manager|map_server|costmap_filter_info_server|ydlidar_ros2_driver_node|ldlidar|limo_base|hiwonder_driver|odom_publisher|robot_state_publisher|joint_state_publisher|rmf_watchdog|turtlebot3_ros|ld08_driver|jack_server|fleet_vda5050_robot/robot'

env_setup() {
  source /opt/ros/humble/setup.bash
  source "$WS/install/setup.bash"
  source "$VWS/install/setup.bash"
  unset ZENOH_CONFIG_OVERRIDE ZENOH_SESSION_CONFIG_URI ZENOH_ROUTER_CONFIG_URI ROS_LOCALHOST_ONLY
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0
  export CYCLONEDDS_URI="file://$VWS/cyclonedds_localhost.xml"
  [ -n "$EXTRA_ENV" ] && export $EXTRA_ENV
}

pids() { ps -eo pid=,stat=,cmd= | awk '$2 !~ /^Z/' | grep -E "$MATCH" | grep -vE 'grep|robot_vda.sh|robot_zenoh.sh' | awk '{print $1}'; }

stop() {
  local p; p=$(pids)
  [ -z "$p" ] && { echo "[$NS] stop: nothing running"; return 0; }
  kill -INT $p 2>/dev/null           # SIGINT first: drivers (lidar motor) and the VDA node (OFFLINE) shut down cleanly
  for i in $(seq 1 20); do sleep 0.5; [ -z "$(pids)" ] && break; done
  p=$(pids); [ -n "$p" ] && kill -KILL $p 2>/dev/null && sleep 1
  if [ -z "$(pids)" ]; then echo "[$NS] stop: all stopped"; else
    echo "[$NS] stop: SURVIVORS"; ps -eo pid,cmd | grep -E "$MATCH" | grep -v grep; return 1; fi
}

active_count() { local n; n=$(grep -cs 'Managed nodes are active' "$LOGDIR/nav.log"); echo "${n:-0}"; }
wait_for() { for i in $(seq 1 "$3"); do grep -qE "$2" "$1" 2>/dev/null && return 0; sleep 1; done; return 1; }

preflight() {
  [ -f "$VWS/cyclonedds_localhost.xml" ] || { echo "[$NS] RESULT: FAIL $VWS/cyclonedds_localhost.xml missing"; exit 1; }
  [ -f "$VWS/install/setup.bash" ] || { echo "[$NS] RESULT: FAIL $VWS not built (fleet_vda5050_robot)"; exit 1; }
  env_setup
  ros2 pkg prefix rmw_cyclonedds_cpp >/dev/null 2>&1 || { echo "[$NS] RESULT: FAIL rmw_cyclonedds_cpp not installed"; exit 1; }
  mkdir -p "$LOGDIR"
}

# Every step runs in its own process group (setsid) whose id is kept in $LOGDIR/<step>.pgid, so `stop-own` stops
# exactly what this script started - on a shared robot (limo2: someone else's jack / AprilTag work) the pattern-based
# `stop` would also kill other people's ROS and jack processes.
launch() {   # step-name log-file command...
  local name=$1 log=$2; shift 2
  setsid nohup "$@" </dev/null >"$log" 2>&1 &
  echo $! > "$LOGDIR/$name.pgid"
}

step_bringup() {
  echo "[$NS] 1/4 bringup ($BRINGUP_PKG $BRINGUP_LAUNCH)"
  launch bringup "$LOGDIR/hw.log" ros2 launch "$BRINGUP_PKG" "$BRINGUP_LAUNCH"
  sleep 15
  if grep -qE 'process has died' "$LOGDIR/hw.log"; then
    echo "[$NS] RESULT: FAIL bringup"; grep -E 'Error|died' "$LOGDIR/hw.log" | head -3; exit 1; fi
}

step_nav() {
  echo "[$NS] 2/4 navigation ($NAV_PKG $NAV_LAUNCH)"
  launch nav "$LOGDIR/nav.log" ros2 launch "$NAV_PKG" "$NAV_LAUNCH"
  for i in $(seq 1 120); do
    (( $(active_count) >= NAV_READY )) && break
    grep -qE 'Aborting bringup|process has died' "$LOGDIR/nav.log" 2>/dev/null && break; sleep 1; done
  if (( $(active_count) < NAV_READY )); then
    echo "[$NS] RESULT: FAIL navigation"; grep -E 'Failed to change state|Aborting|process has died' "$LOGDIR/nav.log" | head -3; exit 2; fi
}

step_watchdog() {
  if [ -z "$WATCHDOG" ]; then echo "[$NS] 3/4 watchdog skipped"; return; fi
  echo "[$NS] 3/4 RMF watchdog ($WATCHDOG --ns $NS --fleet $FLEET)"
  launch watchdog "$LOGDIR/watchdog.log" python3 -u "$WATCHDOG" --ns "$NS" --fleet "$FLEET"
  sleep 3
  pgrep -f "rmf_watchdog.py --ns $NS" >/dev/null || { echo "[$NS] RESULT: FAIL watchdog died"; tail -3 "$LOGDIR/watchdog.log"; exit 3; }
}

step_payload() {
  [ -z "$PAYLOAD_SERVER" ] && return
  echo "[$NS] +   payload server ($PAYLOAD_SERVER --ns $NS)"
  launch payload "$LOGDIR/payload.log" python3 -u "$PAYLOAD_SERVER" --ns "$NS"
  wait_for "$LOGDIR/payload.log" "jack server up" 12 || echo "[$NS]     WARNING: payload server not up - see $LOGDIR/payload.log"
}

start() {
  stop || exit 1
  preflight
  rm -f "$LOGDIR"/*.log "$LOGDIR"/*.pgid
  echo "[$NS] middleware: CycloneDDS on 127.0.0.1 only, domain 0"
  step_bringup
  step_nav
  step_watchdog
  step_payload
  start_vda
  echo "[$NS] RESULT: OK"
}

start_vda() {
  echo "[$NS] 4/4 VDA 5050 robot node (fleet_vda5050_robot, MQTT -> laptop broker)"
  launch vda "$LOGDIR/vda5050.log" ros2 run fleet_vda5050_robot robot --ros-args \
    -p config:="$VWS/src/fleet_vda5050_robot/config/$NS.yaml"
  if wait_for "$LOGDIR/vda5050.log" 'MQTT: connected' 15; then
    echo "[$NS]     MQTT connected to the laptop broker"
  else
    echo "[$NS] RESULT: FAIL VDA 5050 node not connected"; tail -3 "$LOGDIR/vda5050.log"; exit 4; fi
}

stop_own() {   # only the process groups this script started (pgid files), newest step first
  local f g any=0
  for f in vda payload watchdog nav bringup; do
    [ -f "$LOGDIR/$f.pgid" ] || continue
    g=$(cat "$LOGDIR/$f.pgid")
    if kill -0 -- "-$g" 2>/dev/null; then
      any=1; kill -INT -- "-$g" 2>/dev/null
      for i in $(seq 1 20); do sleep 0.5; kill -0 -- "-$g" 2>/dev/null || break; done
      kill -0 -- "-$g" 2>/dev/null && kill -KILL -- "-$g" 2>/dev/null
      echo "[$NS] stop-own: $f stopped"
    fi
    rm -f "$LOGDIR/$f.pgid"
  done
  [ $any = 0 ] && echo "[$NS] stop-own: nothing of ours running"
}

stop_vda() {   # only the VDA 5050 node: clean stop = OFFLINE + any running Nav2 goal cancelled
  local p; p=$(pgrep -f "fleet_vda5050_robot/robot")
  if [ -n "$p" ]; then
    kill -INT $p
    for i in $(seq 1 20); do sleep 0.5; pgrep -f "fleet_vda5050_robot/robot" >/dev/null || break; done
    p=$(pgrep -f "fleet_vda5050_robot/robot"); [ -n "$p" ] && kill -KILL $p
  fi
  rm -f "$LOGDIR/vda.pgid"
  echo "[$NS] stop-vda: VDA 5050 node stopped (rest of the stack untouched)"
}

restart_vda() {
  stop_vda
  env_setup
  mv -f "$LOGDIR/vda5050.log" "$LOGDIR/vda5050.prev.log" 2>/dev/null
  start_vda
  echo "[$NS] RESULT: OK (VDA 5050 node restarted, rest of the stack untouched)"
}

status() {
  echo "[$NS] processes: $(pids | wc -l)  (middleware: $(ps -eo cmd | grep -c '[r]mw_zenohd') zenoh routers)"
  (( $(active_count) >= NAV_READY )) && echo "[$NS] nav: ACTIVE" || echo "[$NS] nav: not active"
  grep -hsE 'CRITICAL FAILURE|Aborting|process has died' "$LOGDIR/nav.log" | tail -2
  pgrep -f "rmf_watchdog.py --ns $NS" >/dev/null && echo "[$NS] watchdog: running" || echo "[$NS] watchdog: not running"
  if pgrep -f "fleet_vda5050_robot/robot" >/dev/null; then
    local drops; drops=$(grep -c 'MQTT: connection lost' "$LOGDIR/vda5050.log" 2>/dev/null); echo "[$NS] vda5050 node: running (${drops:-0} MQTT drops)"
  else echo "[$NS] vda5050 node: NOT running"; fi
}

case "$1" in start) start ;; stop) stop ;; status) status ;; restart-vda) restart_vda ;; stop-vda) stop_vda ;; stop-own) stop_own ;;
  bringup|nav|watchdog|payload|vda)   # one step on its own (shared robot / step-by-step tests); no stop before
    preflight
    if [ "$1" = vda ]; then start_vda; else "step_$1"; fi
    echo "[$NS] RESULT: OK ($1)" ;;
  *) echo "usage: $0 start|stop|status|restart-vda|stop-vda|bringup|nav|watchdog|payload|vda|stop-own"; exit 1 ;; esac
