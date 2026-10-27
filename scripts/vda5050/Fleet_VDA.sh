#!/usr/bin/env bash
# Fleet_VDA.sh - run the robots in VDA 5050 mode: ROS on each robot = CycloneDDS on localhost only,
# robot <-> laptop = VDA 5050 JSON over MQTT (broker: Mosquitto on the laptop, 192.168.0.140:1883).
#
#   ./Fleet_VDA.sh deploy [--robots a,b]   # copy + build fleet_vda5050_robot, robot_vda.sh, DDS xml into each robot
#   ./Fleet_VDA.sh start  [--robots a,b]   # (re)start each robot stack: bringup -> Nav2 -> watchdog -> VDA 5050 node
#   ./Fleet_VDA.sh stop   [--robots a,b]   # stop everything of the robot stack (Zenoh or VDA mode)
#   ./Fleet_VDA.sh status [--robots a,b]
#   ./Fleet_VDA.sh logs   --robots a       # last lines of the VDA 5050 node + watchdog logs
#   ./Fleet_VDA.sh restart-vda [--robots a,b]   # after `deploy`: restart only the VDA 5050 node (Nav2/AMCL keep running)
#   ./Fleet_VDA.sh bringup|nav|watchdog|payload|vda --robots a   # one step on its own (shared robot, step-by-step test)
#   ./Fleet_VDA.sh clock --robots a        # only the clock check (NTP offset vs the laptop) - step mode does it first
#   ./Fleet_VDA.sh stop-own --robots a     # stop only what those steps started (never other people's processes)
#   ./Fleet_VDA.sh stop-vda [--robots a,b] # stop only the VDA 5050 node (e.g. before laptop e2e tests: same MQTT ids)
# Default robots: limo1 hiwonder1 hiwonder2 turtlebot1 (limo2 only when named explicitly).
# The robot launch files / Nav2 params are the same as Fleet_Zenoh.sh (kept as the Zenoh fallback); only the
# middleware environment differs. Laptop side (bridge + Open-RMF): ./rmf_vda.sh start.

set -uo pipefail
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"   # readlink: also works through a symlink
VDA_ROOT="$(cd "$HERE/../../src/vda5050_connector" && pwd)"   # code, dds/ and install/ of the VDA 5050 packages (scripts moved to scripts/vda5050 on 2026-10-27)
source "$HERE/../fleet_common.sh"
load_credentials
[[ -f "$HOME/.limo_ips" ]] && source "$HOME/.limo_ips"
# fleet_common.sh's discover_ip() reads CACHED_IP[<robot>] (Fleet_Zenoh.sh declares it the same way); without it an
# unreachable robot gave "unbound variable" instead of "not reachable"
declare -A CACHED_IP=()
for r in "${ROBOTS[@]}"; do v="IP_${r}"; CACHED_IP[$r]="${!v:-}"; done

ROBOT_SCRIPT="$HERE/robot_vda.sh"
DDS_XML="$VDA_ROOT/dds/cyclonedds_localhost.xml"
PKG_DIR="$VDA_ROOT/amr_side/fleet_vda5050_robot"
MAX_OFFSET_MS=400
DEFAULT_ROBOTS=(limo1 hiwonder1 hiwonder2 turtlebot1)

# --- per-robot settings (identical to Fleet_Zenoh.sh) ---
declare -A VWS_DIR=(  [limo1]=/workspace [limo2]=/home/agilex/agilex_ws [hiwonder1]=/home/ros2_hiwonder [hiwonder2]=/home/ros2_hiwonder [turtlebot1]=/root/turtlebot3_ws )
declare -A VDA_WS=(   [limo1]=/root/vda5050_ws [limo2]=/home/agilex/vda5050_ws [hiwonder1]=/root/vda5050_ws [hiwonder2]=/root/vda5050_ws [turtlebot1]=/root/vda5050_ws )
declare -A VWATCHDOG=([limo1]=/workspace/rmf_watchdog.py [limo2]=/home/agilex/agilex_ws/rmf_watchdog.py [hiwonder1]=/home/ros2_hiwonder/rmf_watchdog.py [hiwonder2]=/home/ros2_hiwonder/rmf_watchdog.py [turtlebot1]=/root/turtlebot3_ws/rmf_watchdog.py )
declare -A VFLEET=(   [limo1]=limo1_fleet [limo2]=limo2_fleet [hiwonder1]=hiwonder_fleet [hiwonder2]=hiwonder_fleet [turtlebot1]=turtlebot_fleet )
declare -A VEXTRA=(   [limo1]="" [limo2]="" [hiwonder1]="MACHINE_TYPE=MentorPi_Mecanum LIDAR_TYPE=LD19 need_compile=True" [hiwonder2]="MACHINE_TYPE=MentorPi_Mecanum LIDAR_TYPE=LD19 need_compile=True" [turtlebot1]="TURTLEBOT3_MODEL=burger LDS_MODEL=LDS-02" )
declare -A VBRINGUP=( [hiwonder1]="hiwonder_controller hiwonder1_start.launch.py" [hiwonder2]="hiwonder_controller mecanum_bringup.launch.py" [turtlebot1]="turtlebot3_bringup turtlebot1_start.launch.py" )
declare -A VNAV=(     [hiwonder1]="hiwonder_navigation navigation.launch.py" [hiwonder2]="hiwonder_navigation navigation_mecanum.launch.py" [turtlebot1]="turtlebot3_navigation2 turtlebot1_navigation.launch.py" )
declare -A VNAVREADY=([hiwonder1]=2 [hiwonder2]=2 [turtlebot1]=2)
declare -A VPAYLOAD=( [limo2]=/home/agilex/esp32_jack/jack_server.py )

CMD="${1:-}"; shift || true
SEL=()
while (($#)); do case "$1" in --robots) IFS=, read -r -a SEL <<< "$2"; shift 2 ;; *) err "unknown arg $1"; exit 1 ;; esac; done
((${#SEL[@]})) || SEL=("${DEFAULT_ROBOTS[@]}")
for r in "${SEL[@]}"; do [[ -v VWS_DIR[$r] ]] || { err "unknown robot $r"; exit 1; }; done

rexec() {   # robot ip "cmd" - inside the robot's container if it has one
  local r=$1 ip=$2; shift 2
  if [[ "${CTR[$r]}" == native ]]; then rsh "$r" "$ip" "$*"; else rsh "$r" "$ip" "docker exec ${CTR[$r]} bash -c '$*'"; fi
}

robot_env() {
  local r=$1 e b n
  e="ROBOT_NS=$r WS_DIR=${VWS_DIR[$r]} VDA_WS=${VDA_WS[$r]} WATCHDOG=${VWATCHDOG[$r]} FLEET_NAME=${VFLEET[$r]} EXTRA_ENV=\"${VEXTRA[$r]}\""
  if [[ -v VBRINGUP[$r] ]]; then read -r b n <<< "${VBRINGUP[$r]}"; e+=" BRINGUP_PKG=$b BRINGUP_LAUNCH=$n"; fi
  if [[ -v VNAV[$r] ]];     then read -r b n <<< "${VNAV[$r]}";     e+=" NAV_PKG=$b NAV_LAUNCH=$n"; fi
  [[ -v VNAVREADY[$r] ]] && e+=" NAV_READY=${VNAVREADY[$r]}"
  [[ -v VPAYLOAD[$r] ]] && e+=" PAYLOAD_SERVER=${VPAYLOAD[$r]}"
  echo "$e"
}

robot_ip() { local v="IP_$1" ip; ip="${!v:-}"; if [[ -n "$ip" ]] && ping -c1 -W1 "$ip" >/dev/null 2>&1; then echo "$ip"; else discover_ip "$1"; fi; }

copy_to() {   # robot ip local_file remote_path
  local r=$1 ip=$2 f=$3 dst=$4 pv="PASS_$1" base; base=$(basename "$f")
  SSHPASS="${!pv}" sshpass -e scp "${SSH_OPTS[@]}" -q "$f" "${USER[$r]}@$ip:/tmp/$base" || return 1
  if [[ "${CTR[$r]}" == native ]]; then rsh "$r" "$ip" "mkdir -p $(dirname "$dst") && mv /tmp/$base $dst"
  else rsh "$r" "$ip" "docker start ${CTR[$r]} >/dev/null && docker exec ${CTR[$r]} mkdir -p $(dirname "$dst") && docker cp /tmp/$base ${CTR[$r]}:$dst && rm /tmp/$base"; fi
}

push_files() {   # launcher script + DDS xml (every start: the laptop copies are the source of truth)
  local r=$1 ip=$2
  copy_to "$r" "$ip" "$ROBOT_SCRIPT" "${VWS_DIR[$r]}/robot_vda.sh" && copy_to "$r" "$ip" "$DDS_XML" "${VDA_WS[$r]}/cyclonedds_localhost.xml"
}

deploy() {   # + the fleet_vda5050_robot package, built in its own workspace
  local r=$1 ip=$2 tgz; tgz=$(mktemp --suffix=.tgz)
  tar czf "$tgz" -C "$(dirname "$PKG_DIR")" --exclude=__pycache__ --exclude=.pytest_cache "$(basename "$PKG_DIR")"
  push_files "$r" "$ip" && copy_to "$r" "$ip" "$tgz" "${VDA_WS[$r]}/src/fleet_vda5050_robot.tgz" || { rm -f "$tgz"; return 1; }
  rm -f "$tgz"
  rexec "$r" "$ip" "cd ${VDA_WS[$r]}/src && rm -rf fleet_vda5050_robot && tar xzf fleet_vda5050_robot.tgz && rm fleet_vda5050_robot.tgz && cd ${VDA_WS[$r]} && source /opt/ros/humble/setup.bash && colcon build --symlink-install 2>&1 | tail -1 && python3 -c \"import paho.mqtt\" && echo \"[$r] deploy: fleet_vda5050_robot built, paho-mqtt present\""
}

clock_ok() {
  local r=$1 ip=$2 off
  off=$(rsh "$r" "$ip" "timedatectl timesync-status 2>/dev/null | awk '/Offset/{print \$2}'")
  [[ -z "$off" ]] && { warn "[$r] no NTP offset available"; return 0; }
  local ms; ms=$(python3 -c "s='$off'; v=float(s.rstrip('mus')); print(abs(v/1000 if s.endswith('us') else v*1000 if s.endswith('s') and not s.endswith('ms') else v))")
  if (( ${ms%.*} > MAX_OFFSET_MS )); then warn "[$r] clock offset $off (VDA 5050 timestamps and TF freshness need sync)"; else ok "[$r] clock offset $off"; fi
}

per_robot() {
  local a=$1 r=$2 ip; ip=$(robot_ip "$r"); [[ -z "$ip" ]] && { err "[$r] not reachable"; return 1; }
  case "$a" in
    deploy) deploy "$r" "$ip" ;;
    start)  clock_ok "$r" "$ip"; push_files "$r" "$ip" && rexec "$r" "$ip" "$(robot_env "$r") bash ${VWS_DIR[$r]}/robot_vda.sh start" ;;
    stop)   if [[ "${CTR[$r]}" != native ]] && [[ "$(rsh "$r" "$ip" "docker inspect -f '{{.State.Running}}' ${CTR[$r]} 2>/dev/null")" != true ]]; then
              echo "[$r] stop: nothing running (container ${CTR[$r]} is off)"
            else push_files "$r" "$ip" && rexec "$r" "$ip" "$(robot_env "$r") bash ${VWS_DIR[$r]}/robot_vda.sh stop"; fi ;;
    status) push_files "$r" "$ip" && rexec "$r" "$ip" "$(robot_env "$r") bash ${VWS_DIR[$r]}/robot_vda.sh status" ;;
    clock)  clock_ok "$r" "$ip" ;;
    bringup|nav|watchdog|payload|vda|stop-own|stop-vda)
            push_files "$r" "$ip" && rexec "$r" "$ip" "$(robot_env "$r") bash ${VWS_DIR[$r]}/robot_vda.sh $a" ;;
    restart-vda) push_files "$r" "$ip" && rexec "$r" "$ip" "$(robot_env "$r") bash ${VWS_DIR[$r]}/robot_vda.sh restart-vda" ;;
    logs)   rexec "$r" "$ip" "tail -n 8 ${VWS_DIR[$r]}/vda_logs/vda5050.log; echo ---; tail -n 6 ${VWS_DIR[$r]}/vda_logs/watchdog.log" ;;
  esac
}

run_all() {
  local a=$1 pids=() rc=0
  for r in "${SEL[@]}"; do per_robot "$a" "$r" 2>&1 | grep -v '^Warning' | sed -u "s/^/  /" & pids+=($!); done
  for p in "${pids[@]}"; do wait "$p" || rc=1; done
  return $rc
}

case "$CMD" in
  deploy) info "deploying fleet_vda5050_robot to: ${SEL[*]}"; run_all deploy ;;
  start)  timeout 3 bash -c 'echo > /dev/tcp/127.0.0.1/1883' 2>/dev/null && ok "MQTT broker up (localhost:1883)" || { err "MQTT broker not running on the laptop"; exit 1; }
          info "starting (VDA 5050 mode, CycloneDDS localhost): ${SEL[*]}"; run_all start; echo; info "summary"; run_all status ;;
  stop)   run_all stop ;;
  status) run_all status ;;
  logs)   run_all logs ;;
  restart-vda) info "restarting only the VDA 5050 node on: ${SEL[*]}"; run_all restart-vda ;;
  clock)  run_all clock ;;
  bringup|nav|watchdog|payload|vda|stop-own|stop-vda) info "step $CMD on: ${SEL[*]}"; run_all "$CMD" ;;
  *) sed -n '2,15p' "$0"; exit 1 ;;
esac
