#!/bin/bash
# robot_zenoh.sh start|stop|status  (runs ON the robot; deployed by Fleet_Zenoh.sh from the laptop)
#
# Per-host Zenoh topology (official rmw_zenoh layout):
#   * this robot runs its OWN rmw_zenohd, which connects out to the laptop's router;
#   * every ROS node here uses the DEFAULT session config (peer -> tcp/localhost:7447),
#     so intra-robot traffic (lifecycle/bond services, TF, scan, cmd_vel) never leaves the robot;
#   * only robot<->laptop traffic crosses Wi-Fi, over the router-to-router link, which
#     reconnects by itself after any drop.
# Config comes from env vars set by Fleet_Zenoh.sh (defaults = limo1 in its container).

NS="${ROBOT_NS:-limo1}"
WS="${WS_DIR:-/workspace}"
ZWS="${ZENOH_WS:-/root/ws_rmw_zenoh_0111}"
BRINGUP_PKG="${BRINGUP_PKG:-limo_bringup}"
BRINGUP_LAUNCH="${BRINGUP_LAUNCH:-limo_start.launch.py}"
NAV_PKG="${NAV_PKG:-limo_bringup}"
NAV_LAUNCH="${NAV_LAUNCH:-${NS}_navigation.launch.py}"
WATCHDOG="${WATCHDOG:-}"              # empty = don't start a watchdog
PAYLOAD_SERVER="${PAYLOAD_SERVER:-}"  # empty = none; limo2: ~/esp32_jack/jack_server.py (screw jack)
FLEET="${FLEET_NAME:-limo_fleet}"
LAPTOP="${LAPTOP_ROUTER:-tcp/192.168.0.140:7447}"
NAV_READY="${NAV_READY:-1}"            # how many lifecycle managers must report active
EXTRA_ENV="${EXTRA_ENV:-}"            # e.g. "MACHINE_TYPE=MentorPi_Mecanum LIDAR_TYPE=LD19 need_compile=True"
LOGDIR="$WS/zenoh_logs"
MATCH='rmw_zenohd|ros2 launch|component_container|ekf_node|nav2_|amcl|controller_server|planner_server|bt_navigator|behavior_server|waypoint_follower|velocity_smoother|lifecycle_manager|map_server|costmap_filter_info_server|ydlidar_ros2_driver_node|ldlidar|limo_base|hiwonder_driver|odom_publisher|robot_state_publisher|joint_state_publisher|rmf_watchdog|turtlebot3_ros|ld08_driver|jack_server'

env_setup() {
  source /opt/ros/humble/setup.bash
  source "$ZWS/install/setup.bash"
  source "$WS/install/setup.bash"
  unset ZENOH_SESSION_CONFIG_URI ZENOH_ROUTER_CONFIG_URI
  # Nodes are CLIENTS of this robot's own router (localhost), not a peer mesh: the default
  # peer mode gossips between all ~20 nodes and deadlocked a node at startup on limo2
  # (rx threads stuck in Gossip::link_states / Face::send_declare). The router below
  # sets its own override inline, so this only applies to the ROS nodes.
  export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/localhost:7447"];scouting/multicast/enabled=false'
  export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0
  [ -n "$EXTRA_ENV" ] && export $EXTRA_ENV
}

# All ROS/zenoh pids of this robot's stack, never this script itself.
# Zombies (<defunct>, stat Z) are already dead - some containers' PID 1 never reaps them.
pids() { ps -eo pid=,stat=,cmd= | awk '$2 !~ /^Z/' | grep -E "$MATCH" | grep -vE 'grep|robot_zenoh.sh' | awk '{print $1}'; }

stop() {
  local p; p=$(pids)
  [ -z "$p" ] && { echo "[$NS] stop: nothing running"; return 0; }
  kill -INT $p 2>/dev/null           # SIGINT first so drivers (lidar motor) shut down cleanly
  for i in $(seq 1 20); do sleep 0.5; [ -z "$(pids)" ] && break; done
  p=$(pids); [ -n "$p" ] && kill -KILL $p 2>/dev/null && sleep 1
  if [ -z "$(pids)" ]; then echo "[$NS] stop: all stopped"; else
    echo "[$NS] stop: SURVIVORS"; ps -eo pid,cmd | grep -E "$MATCH" | grep -v grep; return 1; fi
}

active_count() { local n; n=$(grep -cs 'Managed nodes are active' "$LOGDIR/nav.log"); echo "${n:-0}"; }
wait_for() { for i in $(seq 1 "$3"); do grep -qE "$2" "$1" 2>/dev/null && return 0; sleep 1; done; return 1; }

start() {
  stop || exit 1
  env_setup
  mkdir -p "$LOGDIR"; rm -f "$LOGDIR"/*.log

  echo "[$NS] 1/4 router -> $LAPTOP  (link block cap 1 s)"
  ZENOH_CONFIG_OVERRIDE="listen/endpoints=[\"tcp/0.0.0.0:7447\"];connect/endpoints=[\"$LAPTOP\"];transport/link/tx/queue/congestion_control/block/wait_before_close=1000000" \
  RUST_LOG=info,zenoh::net::routing::dispatcher::pubsub=off \
    setsid nohup ros2 run rmw_zenoh_cpp rmw_zenohd </dev/null >"$LOGDIR/router.log" 2>&1 &
  wait_for "$LOGDIR/router.log" 'Started Zenoh router' 20 || { echo "[$NS] RESULT: FAIL router did not start"; tail -3 "$LOGDIR/router.log"; exit 1; }

  echo "[$NS] 2/4 bringup ($BRINGUP_PKG $BRINGUP_LAUNCH)"
  setsid nohup ros2 launch "$BRINGUP_PKG" "$BRINGUP_LAUNCH" </dev/null >"$LOGDIR/hw.log" 2>&1 &
  sleep 15
  if grep -qE 'Error setting up zenoh session|Error opening session|process has died' "$LOGDIR/hw.log"; then
    echo "[$NS] RESULT: FAIL bringup"; grep -E 'Error|died' "$LOGDIR/hw.log" | head -3; exit 1; fi

  echo "[$NS] 3/4 navigation ($NAV_PKG $NAV_LAUNCH)"
  setsid nohup ros2 launch "$NAV_PKG" "$NAV_LAUNCH" </dev/null >"$LOGDIR/nav.log" 2>&1 &
  for i in $(seq 1 120); do
    (( $(active_count) >= NAV_READY )) && break
    grep -qE 'Aborting bringup|process has died' "$LOGDIR/nav.log" 2>/dev/null && break; sleep 1; done
  if (( $(active_count) < NAV_READY )); then
    echo "[$NS] RESULT: FAIL navigation"; grep -E 'Failed to change state|Aborting|process has died' "$LOGDIR/nav.log" | head -3; exit 2; fi

  if [ -n "$WATCHDOG" ]; then
    echo "[$NS] 4/4 RMF watchdog ($WATCHDOG --ns $NS --fleet $FLEET)"
    setsid nohup python3 "$WATCHDOG" --ns "$NS" --fleet "$FLEET" </dev/null >"$LOGDIR/watchdog.log" 2>&1 &
    sleep 3
    pgrep -f "rmf_watchdog.py --ns $NS" >/dev/null || { echo "[$NS] RESULT: FAIL watchdog died"; tail -3 "$LOGDIR/watchdog.log"; exit 3; }
  else
    echo "[$NS] 4/4 watchdog skipped"
  fi

  # Optional payload mechanism (limo2 jack). Its failure does NOT fail the robot: navigation
  # and patrols still work; the fleet adapter just will not bid for deliveries (jack_state).
  if [ -n "$PAYLOAD_SERVER" ]; then
    echo "[$NS] +  payload server ($PAYLOAD_SERVER --ns $NS)"
    setsid nohup python3 "$PAYLOAD_SERVER" --ns "$NS" </dev/null >"$LOGDIR/payload.log" 2>&1 &
    if wait_for "$LOGDIR/payload.log" "jack server up" 12; then
      grep -m1 "jack server up" "$LOGDIR/payload.log" | sed "s/^.*jack server up/[$NS]    jack server up/"
    else
      echo "[$NS]    WARNING: payload server not up (no deliveries) - see $LOGDIR/payload.log"; tail -3 "$LOGDIR/payload.log"
    fi
  fi
  echo "[$NS] RESULT: OK"
}

status() {
  echo "[$NS] processes: $(pids | wc -l)"
  (( $(active_count) >= NAV_READY )) && echo "[$NS] nav: ACTIVE" || echo "[$NS] nav: not active"
  grep -hsE 'CRITICAL FAILURE|Aborting|process has died' "$LOGDIR/nav.log" | tail -2
  local n; n=$(grep -cs "Closing transport" "$LOGDIR/router.log")
  echo "[$NS] router transport closes: ${n:-0}"
  pgrep -f "rmf_watchdog.py --ns $NS" >/dev/null && echo "[$NS] watchdog: running" || echo "[$NS] watchdog: not running"
  if [ -n "$PAYLOAD_SERVER" ]; then
    pgrep -f "jack_server.py --ns $NS" >/dev/null && echo "[$NS] payload server: running" || echo "[$NS] payload server: not running"
  fi
}

case "$1" in start) start ;; stop) stop ;; status) status ;; *) echo "usage: $0 start|stop|status"; exit 1 ;; esac
