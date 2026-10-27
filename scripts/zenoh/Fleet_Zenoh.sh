#!/usr/bin/env bash
# Fleet_Zenoh.sh - run the fleet on rmw_zenoh (per-host router topology).
#
#   ./Fleet_Zenoh.sh start                    # laptop router + all robots in ZROBOTS
#   ./Fleet_Zenoh.sh start --robots limo1     # subset
#   ./Fleet_Zenoh.sh stop  [--robots ...]     # stop robot stacks (laptop router left up)
#   ./Fleet_Zenoh.sh status
#   ./Fleet_Zenoh.sh router-stop              # also stop the laptop router
#
# Layout: laptop runs rmw_zenohd (robust_zenohd.sh: auto-restart); each robot runs its
# OWN rmw_zenohd that connects to the laptop; robot nodes stay local (see robot_zenoh.sh).
# Per robot: router -> bringup -> Nav2 -> RMF watchdog. Laptop tools (RViz, RMF adapters):
# use `zenoh0` (client of the laptop router) and run `ros2 daemon stop` once first.
#
# The robot script is copied fresh from ./robot_zenoh.sh on every start,
# so the laptop copy is the single source of truth.

set -uo pipefail
cd "$(dirname "$(readlink -f "$0")")"   # readlink: also works through a symlink
source ../fleet_common.sh
load_credentials
declare -A CACHED_IP=()
[[ -f "$HOME/.limo_ips" ]] && source "$HOME/.limo_ips"
for r in "${ROBOTS[@]}"; do v="IP_${r}"; CACHED_IP[$r]="${!v:-}"; done

ROBOT_SCRIPT="$PWD/robot_zenoh.sh"
LAPTOP_ROUTER_IP=192.168.0.140
MAX_OFFSET_MS=400          # Zenoh rejects/flags data >500 ms ahead; stay well below

# --- per-robot Zenoh config (only robots migrated to the new stack are listed) ---
ZROBOTS=(limo1 limo2 hiwonder1 hiwonder2 turtlebot1)
declare -A ZWS=(       [limo1]=/workspace           [limo2]=/home/agilex/agilex_ws    [hiwonder1]=/home/ros2_hiwonder [hiwonder2]=/home/ros2_hiwonder [turtlebot1]=/root/turtlebot3_ws )
declare -A ZZENOH=(    [limo1]=/root/ws_rmw_zenoh_0111   [limo2]=/home/agilex/ws_rmw_zenoh_0111 [hiwonder1]=/root/ws_rmw_zenoh_0111 [hiwonder2]=/root/ws_rmw_zenoh_0111 [turtlebot1]=/root/ws_rmw_zenoh_0111 )
declare -A ZWATCHDOG=( [limo1]=/workspace/rmf_watchdog.py [limo2]=/home/agilex/agilex_ws/rmf_watchdog.py [hiwonder1]=/home/ros2_hiwonder/rmf_watchdog.py [hiwonder2]=/home/ros2_hiwonder/rmf_watchdog.py [turtlebot1]=/root/turtlebot3_ws/rmf_watchdog.py )
# 2026-10-07: limo1/limo2 split into their own fleets (src/limo1_fleet, src/limo2_fleet)
declare -A ZFLEET=(    [limo1]=limo1_fleet [limo2]=limo2_fleet [hiwonder1]=hiwonder_fleet [hiwonder2]=hiwonder_fleet [turtlebot1]=turtlebot_fleet )
declare -A ZEXTRA=(    [limo1]="" [limo2]="" [hiwonder1]="MACHINE_TYPE=MentorPi_Mecanum LIDAR_TYPE=LD19 need_compile=True" [hiwonder2]="MACHINE_TYPE=MentorPi_Mecanum LIDAR_TYPE=LD19 need_compile=True" [turtlebot1]="TURTLEBOT3_MODEL=burger LDS_MODEL=LDS-02" )
# "package launchfile"; unset = robot_zenoh.sh defaults (limo_bringup limo_start / <ns>_navigation)
declare -A ZBRINGUP=(  [hiwonder1]="hiwonder_controller hiwonder1_start.launch.py" [hiwonder2]="hiwonder_controller mecanum_bringup.launch.py" [turtlebot1]="turtlebot3_bringup turtlebot1_start.launch.py" )
declare -A ZNAVREADY=( [hiwonder1]=2 [hiwonder2]=2 [turtlebot1]=2 )   # lifecycle managers in the nav launch
# optional payload server started after the watchdog (2026-10-07: limo2 screw jack, ESP32 over USB)
declare -A ZPAYLOAD=( [limo2]=/home/agilex/esp32_jack/jack_server.py )
declare -A ZNAV=(      [hiwonder1]="hiwonder_navigation navigation.launch.py" [hiwonder2]="hiwonder_navigation navigation_mecanum.launch.py" [turtlebot1]="turtlebot3_navigation2 turtlebot1_navigation.launch.py" )

CMD="${1:-}"; shift || true
SEL=()
while (($#)); do case "$1" in --robots) IFS=, read -r -a SEL <<< "$2"; shift 2 ;; *) err "unknown arg $1"; exit 1 ;; esac; done
((${#SEL[@]})) || SEL=("${ZROBOTS[@]}")
for r in "${SEL[@]}"; do [[ -v ZWS[$r] ]] || { err "$r is not set up for Zenoh yet"; exit 1; }; done

laptop_router_up() { timeout 2 bash -c "echo > /dev/tcp/$LAPTOP_ROUTER_IP/7447" 2>/dev/null; }

start_laptop_router() {
  if laptop_router_up; then ok "laptop router already up"; return 0; fi
  info "starting laptop router (robust_zenohd.sh, auto-restart)"
  setsid nohup "$PWD/robust_zenohd.sh" >/dev/null 2>&1 &
  for i in $(seq 1 15); do laptop_router_up && { ok "laptop router up"; return 0; }; sleep 1; done
  err "laptop router did not come up - see ~/robust_zenohd.log"; return 1
}

# robot command, inside its container if it has one
rexec() {  # robot ip "cmd"
  local r=$1 ip=$2; shift 2
  if [[ "${CTR[$r]}" == native ]]; then rsh "$r" "$ip" "$*"
  else rsh "$r" "$ip" "docker exec ${CTR[$r]} bash -c '$*'"; fi
}

robot_env() {  # env prefix for robot_zenoh.sh
  local r=$1 e b n
  e="ROBOT_NS=$r WS_DIR=${ZWS[$r]} ZENOH_WS=${ZZENOH[$r]} WATCHDOG=${ZWATCHDOG[$r]} FLEET_NAME=${ZFLEET[$r]} LAPTOP_ROUTER=tcp/$LAPTOP_ROUTER_IP:7447 EXTRA_ENV=\"${ZEXTRA[$r]}\""
  if [[ -v ZBRINGUP[$r] ]]; then read -r b n <<< "${ZBRINGUP[$r]}"; e+=" BRINGUP_PKG=$b BRINGUP_LAUNCH=$n"; fi
  [[ -v ZNAVREADY[$r] ]] && e+=" NAV_READY=${ZNAVREADY[$r]}"
  if [[ -v ZNAV[$r] ]];     then read -r b n <<< "${ZNAV[$r]}";     e+=" NAV_PKG=$b NAV_LAUNCH=$n"; fi
  [[ -v ZPAYLOAD[$r] ]] && e+=" PAYLOAD_SERVER=${ZPAYLOAD[$r]}"
  echo "$e"
}

deploy() {  # copy robot_zenoh.sh into the robot's workspace
  local r=$1 ip=$2 pv="PASS_$1"
  SSHPASS="${!pv}" sshpass -e scp "${SSH_OPTS[@]}" "$ROBOT_SCRIPT" "${USER[$r]}@$ip:/tmp/robot_zenoh.sh" || return 1
  if [[ "${CTR[$r]}" == native ]]; then rsh "$r" "$ip" "mv /tmp/robot_zenoh.sh ${ZWS[$r]}/robot_zenoh.sh && chmod +x ${ZWS[$r]}/robot_zenoh.sh"
  else rsh "$r" "$ip" "docker start ${CTR[$r]} >/dev/null && docker cp /tmp/robot_zenoh.sh ${CTR[$r]}:${ZWS[$r]}/robot_zenoh.sh && docker exec ${CTR[$r]} chmod +x ${ZWS[$r]}/robot_zenoh.sh && rm /tmp/robot_zenoh.sh"; fi
}

clock_ok() {  # NTP offset from the robot's own timesyncd (not an ssh round-trip guess)
  local r=$1 ip=$2 off
  off=$(rsh "$r" "$ip" "timedatectl timesync-status 2>/dev/null | awk '/Offset/{print \$2}'")
  [[ -z "$off" ]] && { warn "[$r] no NTP offset available (is timesyncd pointed at the laptop?)"; return 0; }
  local ms; ms=$(python3 -c "s='$off'; v=float(s.rstrip('mus')); print(abs(v/1000 if s.endswith('us') else v*1000 if s.endswith('s') and not s.endswith('ms') else v))")
  if (( ${ms%.*} > MAX_OFFSET_MS )); then err "[$r] clock offset $off - too far off for Zenoh, not starting"; return 1; fi
  ok "[$r] clock offset $off"
}

per_robot() {  # action robot
  local a=$1 r=$2 ip
  ip=$(discover_ip "$r"); [[ -z "$ip" ]] && { err "[$r] not reachable"; return 1; }
  case "$a" in
    start) clock_ok "$r" "$ip" && deploy "$r" "$ip" && rexec "$r" "$ip" "$(robot_env "$r") bash ${ZWS[$r]}/robot_zenoh.sh start" ;;
    stop)   # a stopped container has nothing running - report that instead of a docker error
            if [[ "${CTR[$r]}" != native ]] && [[ "$(rsh "$r" "$ip" "docker inspect -f '{{.State.Running}}' ${CTR[$r]} 2>/dev/null")" != true ]]; then
              echo "[$r] stop: nothing running (container ${CTR[$r]} is off)"
            else rexec "$r" "$ip" "$(robot_env "$r") bash ${ZWS[$r]}/robot_zenoh.sh stop"; fi ;;
    status) deploy "$r" "$ip" && rexec "$r" "$ip" "$(robot_env "$r") bash ${ZWS[$r]}/robot_zenoh.sh status" ;;
  esac
}

run_all() {  # action - robots in parallel, output prefixed by robot
  local a=$1 pids=() rc=0
  for r in "${SEL[@]}"; do per_robot "$a" "$r" 2>&1 | sed -u "s/^/  /" & pids+=($!); done
  for p in "${pids[@]}"; do wait "$p" || rc=1; done
  return $rc
}

case "$CMD" in
  start)
    start_laptop_router || exit 1
    info "starting: ${SEL[*]}"
    run_all start
    echo; info "summary"; run_all status
    cat <<EOF

On the laptop (RViz / RMF / ros2 CLI):  zenoh0 ; ros2 daemon stop
RViz tools: 2D Pose Estimate -> /<robot>/initialpose, Nav2 Goal -> /<robot>/goal_pose
Robot logs: <workspace>/zenoh_logs/{router,hw,nav,watchdog,payload}.log
EOF
    ;;
  stop)        run_all stop ;;
  status)      laptop_router_up && ok "laptop router up" || err "laptop router DOWN"; run_all status ;;
  router-stop) pkill -f robust_zenohd.sh; pgrep -x rmw_zenohd | xargs -r kill; ok "laptop router stopped" ;;
  *) sed -n '2,15p' "$0"; exit 1 ;;
esac
