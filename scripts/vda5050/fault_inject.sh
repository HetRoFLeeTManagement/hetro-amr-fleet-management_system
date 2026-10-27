#!/bin/bash
# fault_inject.sh - deliberately break the link while the fleet runs, to check the robots stay safe and recover.
# ONLY run it on purpose, with the robots in a safe area and someone watching. Laptop side; logs to
# ~/ros2_fleet/log/vda_rmf/faults.log. Expected for every fault (verified 2026-10-14, runs 2-4):
#   rmf_watchdog on every affected robot holds it after 3.0-3.1 s (Nav2 goal cancelled, zero cmd_vel),
#   releases it when the heartbeat is back, and RMF's tasks resume by themselves (adapter fixes L1 / L2).
#
#   ./fault_inject.sh freeze [seconds=8]            # VDA 5050 bridge frozen (SIGSTOP) -> all robots lose the FMS
#   ./fault_inject.sh crash  [seconds=15]           # bridge killed (-9) and restarted after <seconds>
#   ./fault_inject.sh wifi-drop <robot> [seconds=12]  # robot's wlan0 off, then on + NetworkManager reconnect (sudo)
set -u
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"; WS="$(cd "$HERE/../.." && pwd)"   # the ros2_fleet workspace
L=$WS/log/vda_rmf/faults.log
mkdir -p "$(dirname "$L")"
log() { echo "$(date +%T.%3N) $*" | tee -a "$L"; }
BRIDGE='fleet_vda5050_bridge/(talker|listener)'

case "${1:-}" in
  freeze)
    s=${2:-8}; P=$(pgrep -f "$BRIDGE" | tr '\n' ' ')
    [ -z "$P" ] && { echo "bridge not running"; exit 1; }
    log "freeze: bridge (pids $P) stopped for $s s"; kill -STOP $P; sleep "$s"; kill -CONT $P; log "freeze: bridge resumed" ;;
  crash)
    s=${2:-15}; P=$(pgrep -f "$BRIDGE|fleet_vda5050_bridge bridge.launch.py" | tr '\n' ' ')
    [ -z "$P" ] && { echo "bridge not running"; exit 1; }
    log "crash: bridge killed (pids $P), restart in $s s"; kill -9 $P; sleep "$s"
    ( cd "$WS/log/vda_rmf" && setsid nohup bash -c "source $WS/src/vda5050_connector/dds/env_localhost.sh \
        >/dev/null; exec ros2 launch fleet_vda5050_bridge bridge.launch.py" </dev/null >>"$WS/log/vda_rmf/bridge.log" 2>&1 & )
    sleep 8; log "crash: bridge restarted ($(pgrep -f "$BRIDGE" | wc -l) processes)" ;;
  wifi-drop)
    r=${2:?robot}; s=${3:-12}
    source "$HERE/../fleet_common.sh" >/dev/null 2>&1; load_credentials >/dev/null 2>&1
    [[ -f "$HOME/.limo_ips" ]] && source "$HOME/.limo_ips"
    v="IP_$r"; ip=${!v:?unknown robot $r}; pv="PASS_$r"
    log "wifi-drop: $r ($ip) wlan0 off for $s s"
    rsh "$r" "$ip" "echo '${!pv}' | sudo -S -p '' sh -c 'nohup sh -c \"ip link set wlan0 down; sleep $s; ip link set wlan0 up; sleep 3; nmcli device connect wlan0\" >/tmp/wifi_drop_test.log 2>&1 &'"
    sleep $((s + 2))
    for i in $(seq 1 90); do ping -c1 -W1 "$ip" >/dev/null 2>&1 && { log "wifi-drop: $r reachable again"; exit 0; }; sleep 1; done
    log "wifi-drop: $r NOT reachable 90 s after - check it by hand" ;;
  *) sed -n '2,12p' "$0"; exit 1 ;;
esac
