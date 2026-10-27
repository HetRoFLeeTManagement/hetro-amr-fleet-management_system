#!/usr/bin/env bash
# Link-loss test of the laptop talker (no sudo needed): uses a PRIVATE Mosquitto on port 1884 that the
# test can kill and restart, so the system broker on 1883 is not touched.
#   1. normal goal                          -> SUCCEEDED
#   2. broker killed (= Wi-Fi/broker loss)  -> new goal REJECTED at once (nothing sent blindly)
#   3. broker back                          -> talker + robot reconnect by themselves -> goal SUCCEEDED
#   4. robot process killed hard            -> broker publishes its Last Will CONNECTIONBROKEN -> goal REJECTED
# Usage:  source ~/ros2_fleet/src/vda5050_connector/dds/env_localhost.sh
#         bash test/integration/test_link_loss.sh [out_dir]
set -u
PKG=fleet_vda5050_bridge
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${1:-$(mktemp -d /tmp/vda5050_linkloss_XXXX)}"; mkdir -p "$OUT"
PORT=1884
CFG="$OUT/bridge_1884.yaml"
sed -e "s/port: 1883/port: $PORT/" -e 's/client_id: "fms_vda5050_talker_test"/client_id: "fms_vda5050_talker_linkloss"/' \
    "$HERE/../config/bridge_test.yaml" > "$CFG"
PASS=0; FAIL=0
check() { if [ "$2" = "$3" ]; then echo "  PASS  $1 ($3)"; PASS=$((PASS+1)); else echo "  FAIL  $1 (expected $2, got $3)"; FAIL=$((FAIL+1)); fi; }
nav() { timeout 40 ros2 run $PKG mock_rmf navigate limo1 "$1" "$2" 0 --timeout 20 2>/dev/null | grep -E "^(result|goal REJECTED)" | sed 's/result: //'; }
broker() { mosquitto -p $PORT >> "$OUT/broker.log" 2>&1 & echo $!; }
cleanup() { for p in ${AGV:-} ${TALK:-} ${BRK:-}; do kill -INT -- -$p 2>/dev/null || kill -INT $p 2>/dev/null; done; sleep 1
            for p in ${AGV:-} ${TALK:-} ${BRK:-}; do kill -9 -- -$p 2>/dev/null || kill -9 $p 2>/dev/null; done; }
trap cleanup EXIT

echo "== link-loss test | private broker :$PORT | logs $OUT"
BRK=$(broker); sleep 0.5
setsid ros2 run $PKG mock_agv --config "$CFG" --robots limo1 > "$OUT/agv.log" 2>&1 & AGV=$!
setsid ros2 run $PKG talker --ros-args -p config:="$CFG" > "$OUT/talker.log" 2>&1 & TALK=$!
sleep 4

check "1 normal goal" "SUCCEEDED" "$(nav 1.0 2.9)"

kill -9 $BRK; wait $BRK 2>/dev/null; sleep 1.5
check "2 broker down -> goal rejected" "goal REJECTED" "$(nav 0.5 2.9)"
grep -q "MQTT: connection lost" "$OUT/talker.log" && r=yes || r=no; check "2b talker noticed the lost connection" yes $r

BRK=$(broker); sleep 7                                   # paho back-off is 1..5 s
grep -c "MQTT: connected" "$OUT/talker.log" | { read n; [ "$n" -ge 2 ] && echo yes || echo no; } | { read r; check "3a talker reconnected by itself" yes $r; }
check "3 broker back -> goal" "SUCCEEDED" "$(nav 0.0 2.9)"

kill -9 -- -$AGV 2>/dev/null; sleep 1.5                  # robot dies without saying goodbye
check "4 robot killed -> goal rejected" "goal REJECTED" "$(nav 1.0 2.9)"
grep -q "limo1 connection is CONNECTIONBROKEN" "$OUT/talker.log" && r=yes || r=no
check "4b rejected because of the robot's Last Will (CONNECTIONBROKEN)" yes $r
grep -q Traceback "$OUT/talker.log" && r=yes || r=no; check "talker log has no traceback" no $r

echo "== link-loss: $PASS passed, $FAIL failed"
[ $FAIL -eq 0 ]
