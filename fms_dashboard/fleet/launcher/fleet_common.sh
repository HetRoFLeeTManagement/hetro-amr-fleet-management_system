#!/usr/bin/env bash
# fleet_common.sh - shared inventory + helpers for Launch_Fleet.sh / Stop_Fleet.sh
# Sourced by both; not meant to be run directly.
#
# Covers all FOUR AMRs across two fleets:
#     limo1, limo2          AgileX Limo Pro   (Jetson Orin Nano, Ubuntu 20.04 host)
#     hiwonder1, hiwonder2  Hiwonder MentorPi (Raspberry Pi 5, Ubuntu 24.04 host)
#
# The two fleets differ in almost everything operational - SSH user, password,
# container name, workspace path, DDS config path, launch files, and the extra
# environment the Hiwonder launch files require - so every one of those is a
# per-robot entry below rather than a global.
#
# GROUND TRUTH THIS ENCODES (verified live 2026-09-13):
#   * ROS_DOMAIN_ID is 0 for ALL FOUR robots and the laptop.
#   * Every robot's cyclonedds XML binds by INTERFACE NAME (wlan0), not by IP.
#     Do NOT sed-rewrite them per boot; the old Launch_Fleet.sh did and it
#     downgraded the config to a deprecated element every time.
#   * The robots DROP ICMP. ping fails even when healthy; probe TCP/22.
#   * IPs move (DHCP). Identify by MAC - it is tied to the hardware.
#   * Hiwonder launch files need need_compile / MACHINE_TYPE / LIDAR_TYPE, which
#     live in the container's .bashrc and are therefore ABSENT from a
#     non-interactive `bash -c`. Missing MACHINE_TYPE aborts bringup with
#     "environment variable 'MACHINE_TYPE' is not set".
#   * Both Hiwonders use the SAME container name (hiwonder_1) and the same SSH
#     user (hiwonder1) - hiwonder2's hostname is hiwonder2 but its login is not.

FLEET_SUBNET="${FLEET_SUBNET:-192.168.0}"

# --- robot inventory: identify by MAC, never by IP -------------------------
ROBOTS=(limo1 limo2 hiwonder1 hiwonder2 turtlebot1)
declare -A FLEETOF=( [limo1]=limo  [limo2]=limo  [hiwonder1]=hiwonder  [hiwonder2]=hiwonder  [turtlebot1]=turtlebot )

declare -A MAC=(
    [limo1]="54:ef:33:9f:e8:7a"   [limo2]="54:ef:33:9f:e7:84"
    [hiwonder1]="88:a2:9e:c8:69:fd" [hiwonder2]="88:a2:9e:d9:98:06"
    [turtlebot1]="88:a2:9e:05:eb:f8" )
declare -A USER=(
    [limo1]="agilex"              [limo2]="agilex"
    [hiwonder1]="hiwonder1"       [hiwonder2]="hiwonder1"   # yes, both hiwonder1
    [turtlebot1]="rohith" )
declare -A CTR=(
    [limo1]="limo1_humble"        [limo2]="native"
    [hiwonder1]="hiwonder_1"      [hiwonder2]="hiwonder_1"
    [turtlebot1]="turtlebot3_core" )
declare -A DEXEC=(
    [limo1]="docker exec limo1_humble"  [limo2]=" "
    [hiwonder1]="docker exec hiwonder_1" [hiwonder2]="docker exec hiwonder_1"
    [turtlebot1]="docker exec turtlebot3_core" )
declare -A WS=(
    [limo1]="/workspace"          [limo2]="/home/agilex/agilex_ws"
    [hiwonder1]="/home/ros2_hiwonder" [hiwonder2]="/home/ros2_hiwonder"
    [turtlebot1]="/root/turtlebot3_ws" )
declare -A DDSXML=(
    [limo1]="/workspace/cyclonedds_ip.xml"
    [limo2]="/home/agilex/agilex_ws/cyclonedds_ip.xml"
    [hiwonder1]="/home/ros2_hiwonder/cyclonedds_hiwonder.xml"
    [hiwonder2]="/home/ros2_hiwonder/cyclonedds_hiwonder.xml" )

# STAGE 1 - hardware bringup
declare -A HWLAUNCH=(
    [limo1]="limo_bringup limo_start.launch.py"
    [limo2]="limo_bringup limo_start.launch.py"
    [hiwonder1]="hiwonder_controller hiwonder1_start.launch.py"
    [hiwonder2]="hiwonder_controller hiwonder2_start.launch.py"
    [turtlebot1]="turtlebot3_bringup turtlebot1_start.launch.py" )
# STAGE 2 - navigation
declare -A NAVLAUNCH=(
    [limo1]="limo_bringup limo1_navigation.launch.py"
    [limo2]="limo_bringup limo2_navigation.launch.py"
    [hiwonder1]="hiwonder_navigation navigation.launch.py"
    [hiwonder2]="hiwonder_navigation navigation.launch.py"
    [turtlebot1]="turtlebot3_navigation2 turtlebot1_navigation.launch.py" )
# STAGE 2 alternative - SLAM (mapping)
declare -A SLAMLAUNCH=(
    [limo1]="limo_bringup slam_toolbox.launch.py"
    [limo2]="limo_bringup slam_toolbox.launch.py"
    [hiwonder1]="hiwonder_slam slam.launch.py"
    [hiwonder2]="hiwonder_slam slam.launch.py" )

# Robot-side RMF watchdog (robot_side/rmf_watchdog.py in each fleet package).
# It cancels the Nav2 goal and pins cmd_vel to zero if the fleet adapter's
# /rmf_fleet_heartbeat (2 Hz, frame_id = fleet name) stops for --timeout s.
# Launch_Fleet.sh starts it as STAGE 3 in nav mode; a robot whose copy is
# missing gets a WARN, not a failure - it is a safety net, not a dependency.
declare -A WATCHDOG=(
    [limo1]="/workspace/rmf_watchdog.py"        [limo2]="/home/agilex/agilex_ws/rmf_watchdog.py"
    [hiwonder1]="/home/ros2_hiwonder/rmf_watchdog.py" [hiwonder2]="/home/ros2_hiwonder/rmf_watchdog.py"
    [turtlebot1]="/root/turtlebot3_ws/rmf_watchdog.py" )
declare -A FLEETNAME=( [limo]=limo_fleet [hiwonder]=hiwonder_fleet [turtlebot]=turtlebot_fleet )   # rmf_fleet.name in each config

# Extra environment the Hiwonder launch files require (absent in a
# non-interactive shell because it lives in the container's .bashrc).
declare -A EXTRAENV=(
    [limo1]=""  [limo2]=""
    [hiwonder1]="export need_compile=True; export MACHINE_TYPE=MentorPi_Mecanum; export LIDAR_TYPE=LD19;"
    [hiwonder2]="export need_compile=True; export MACHINE_TYPE=MentorPi_Mecanum; export LIDAR_TYPE=LD19;"
    [turtlebot1]="export TURTLEBOT3_MODEL=burger; export LDS_MODEL=LDS-02;" )

# --- laptop DDS ------------------------------------------------------------
LAPTOP_IFACE="${LAPTOP_IFACE:-wlp6s0}"
DDS_XML="${DDS_XML:-$HOME/cyclonedds_dynamic.xml}"
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$DDS_XML"

# --- credentials -----------------------------------------------------------
CRED_FILE="${CRED_FILE:-$HOME/.limo_fleet_credentials}"
load_credentials() {
    if [[ ! -f "$CRED_FILE" ]]; then
        cat > "$CRED_FILE" <<'CRED'
# Per-robot SSH passwords. chmod 600. (Repo copy: placeholders - never commit real passwords.)
# Better: run `Launch_Fleet.sh --setup-keys` once to install SSH keys,
# after which sshpass is not used at all.
PASS_limo1="CHANGE_ME"
PASS_limo2="CHANGE_ME"
PASS_hiwonder1="CHANGE_ME"
PASS_hiwonder2="CHANGE_ME"
CRED
        chmod 600 "$CRED_FILE"
        warn "created $CRED_FILE (0600) with placeholder passwords - put the real robot passwords in it"
    fi
    # shellcheck disable=SC1090
    source "$CRED_FILE"
    # Older credential files predate the Hiwonders - fill in the gaps.
    : "${PASS_hiwonder1:=CHANGE_ME}" ; : "${PASS_hiwonder2:=CHANGE_ME}"
    : "${PASS_limo1:=CHANGE_ME}"    ; : "${PASS_limo2:=CHANGE_ME}"
    : "${PASS_turtlebot1:=CHANGE_ME}"
}

# --- pretty output ---------------------------------------------------------
if [[ -t 1 ]]; then
    C_R=$'\e[31m'; C_G=$'\e[32m'; C_Y=$'\e[33m'; C_B=$'\e[36m'; C_0=$'\e[0m'
else
    C_R=''; C_G=''; C_Y=''; C_B=''; C_0=''
fi
info() { printf '%s\n' "${C_B}==>${C_0} $*"; }
ok()   { printf '%s\n' "${C_G} OK ${C_0} $*"; }
warn() { printf '%s\n' "${C_Y}WARN${C_0} $*" >&2; }
err()  { printf '%s\n' "${C_R}FAIL${C_0} $*" >&2; }

require_tools() {
    local missing=()
    for t in ssh timeout ip; do command -v "$t" >/dev/null || missing+=("$t"); done
    [[ ${USE_KEYS:-0} -eq 0 ]] && { command -v sshpass >/dev/null || missing+=("sshpass"); }
    ((${#missing[@]})) && { err "missing required tools: ${missing[*]}"; exit 1; }
}

# --- reachability: TCP/22, because the robots drop ICMP --------------------
tcp_open() { timeout "${2:-2}" bash -c "echo > /dev/tcp/$1/22" 2>/dev/null; }

# One ARP-populating sweep serves every robot; doing it per robot was the
# slowest part of the old script.
SWEPT=0
sweep_once() {
    ((SWEPT)) && return
    local i
    for i in $(seq 1 254); do tcp_open "$FLEET_SUBNET.$i" 1 & done >/dev/null 2>&1
    wait 2>/dev/null
    SWEPT=1
}
discover_ip() {   # $1 = robot key -> echoes IP, or empty
    local want="${MAC[$1]}" ip
    if [[ -n "${CACHED_IP[$1]:-}" ]] && tcp_open "${CACHED_IP[$1]}" 1; then
        if ip neigh show "${CACHED_IP[$1]}" 2>/dev/null | grep -qi "$want"; then
            echo "${CACHED_IP[$1]}"; return 0
        fi
    fi
    sweep_once
    ip=$(ip neigh show | grep -i "$want" | awk '{print $1}' | head -1)
    [[ -n "$ip" ]] && echo "$ip"
}

# --- remote exec -----------------------------------------------------------
SSH_OPTS=(-o StrictHostKeyChecking=accept-new -o ConnectTimeout=10
          -o LogLevel=ERROR -o BatchMode="${SSH_BATCH:-no}")
rsh() {   # $1 robot, $2 ip, rest = command
    local r="$1" ip="$2"; shift 2
    if [[ ${USE_KEYS:-0} -eq 1 ]]; then
        ssh "${SSH_OPTS[@]}" -o BatchMode=yes "${USER[$r]}@$ip" "$@"
    else
        local pv="PASS_$r"
        SSHPASS="${!pv}" sshpass -e ssh "${SSH_OPTS[@]}" "${USER[$r]}@$ip" "$@"
    fi
}

# Per-robot ROS environment. Deliberately re-exported rather than relying on
# the container's .bashrc, which only runs for INTERACTIVE shells.
ros_env() {
    local r="$1"
    printf 'source /opt/ros/humble/setup.bash; source %s/install/setup.bash; %s export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; export CYCLONEDDS_URI=file://%s; export ROS_DOMAIN_ID=0;' \
        "${WS[$r]}" "${EXTRAENV[$r]}" "${DDSXML[$r]}"
}
rin()  { local r="$1" ip="$2"; shift 2; rsh "$r" "$ip" "${DEXEC[$r]} bash -c '$(ros_env "$r") $*'"; }
# Detached launch. setsid + nohup matter: `docker exec -d` alone leaves the
# process in the exec session's process group, so when that session is reaped
# the stack can receive SIGINT and shut down "cleanly" minutes later. setsid
# puts it in its own session and nohup ignores SIGHUP.
rind() {
    local r="$1" ip="$2" log="$3"; shift 3
    if [[ "${CTR[$r]}" == "native" ]]; then
        rsh "$r" "$ip" "bash -c 'setsid nohup bash -c \"$(ros_env "$r") $*\" </dev/null >$log 2>&1 &'"
    else
        rsh "$r" "$ip" "docker exec -d ${CTR[$r]} bash -c 'setsid nohup bash -c \"$(ros_env "$r") $*\" </dev/null >$log 2>&1 &'"
    fi
}

# --- process matching for shutdown -----------------------------------------
# Matched against `ps -eo pid,cmd` INSIDE the container and killed BY PID.
# We deliberately do NOT use `pkill -f` remotely: the pattern list ends up in
# the wrapping `bash -c` command line, so pkill matches its own wrapper, kills
# it, and the rest of the kill list never runs. That silently left half a stack
# alive more than once.
PROC_MATCH='ros2 launch|ros2 run|component_container|async_slam_toolbox|slam_toolbox|ekf_node|robot_localization|nav2_|amcl|controller_server|planner_server|bt_navigator|behavior_server|waypoint_follower|velocity_smoother|lifecycle_manager|map_server|costmap|ydlidar_ros2_driver_node|ldlidar|limo_base|hiwonder_driver|odom_publisher|robot_state_publisher|joint_state_publisher|relay\.py|rmf_watchdog|rviz2'
# ros2-daemon is the CLI helper, not part of the robot stack - never counted.
# <defunct> entries are ZOMBIES: already dead, unkillable, holding only a PID
# slot until reaped. Counting them made Stop_Fleet report a phantom survivor.
# They accumulate because these containers run `sleep infinity` as PID 1, which
# does not reap orphans - `docker run --init` (tini as PID 1) prevents it.
PROC_EXCLUDE='grep|ros2cli\.daemon|ros2-daemon|<defunct>'
