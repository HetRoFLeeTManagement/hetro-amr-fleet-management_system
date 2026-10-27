#!/usr/bin/env bash
# Monitor_Network.sh [minutes] - live network/link reliability of all robots (Ctrl-C to stop).
#   ./Monitor_Network.sh          # run until Ctrl-C
#   ./Monitor_Network.sh 30       # run 30 min, then write summary
# Logs: ~/ros2_fleet/log/netmon_<time>/{events.csv,samples.csv,summary.txt}
# Read-only: it pings, reads Wi-Fi stats / logs over SSH and listens to /<robot>/odom.
# Safe to run alongside Fleet_Zenoh.sh, RMF and RViz.
set -uo pipefail
cd "$(dirname "$(readlink -f "$0")")"   # readlink: also works through a symlink
source ../fleet_common.sh
load_credentials
[[ -f "$HOME/.limo_ips" ]] && source "$HOME/.limo_ips"

# workspace holding zenoh_logs/ for each robot (same as Fleet_Zenoh.sh ZWS)
declare -A NWS=( [limo1]=/workspace [limo2]=/home/agilex/agilex_ws [hiwonder1]=/home/ros2_hiwonder [hiwonder2]=/home/ros2_hiwonder [turtlebot1]=/root/turtlebot3_ws )

json="["
for r in "${ROBOTS[@]}"; do
  ipv="IP_$r"; pv="PASS_$r"
  json+="{\"name\":\"$r\",\"ip\":\"${!ipv:-}\",\"user\":\"${USER[$r]}\",\"pw\":\"${!pv}\",\"ctr\":\"${CTR[$r]}\",\"ws\":\"${NWS[$r]}\"},"
done
export NETMON_ROBOTS="${json%,}]"

# Zenoh client of the laptop router (same as zenoh0) for the DATA layer
set +u; source /opt/ros/humble/setup.bash
source "$PWD/../../install/setup.bash"; set -u   # $PWD = scripts/zenoh of the workspace
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/192.168.0.140:7447"]'

exec python3 -u "$PWD/fleet_net_monitor.py" "${1:-0}" 2> >(grep -v -E 'WARN|Warn' >&2)
