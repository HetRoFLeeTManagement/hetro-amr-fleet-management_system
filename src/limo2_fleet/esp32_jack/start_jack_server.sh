#!/bin/bash
# start_jack_server.sh - (re)start limo2's jack server by hand, same env as robot_zenoh.sh.
# Normally Fleet_Zenoh.sh starts it; use this after updating jack_server.py without
# restarting the whole robot stack. Log: ~/agilex_ws/zenoh_logs/payload.log
NS="${1:-limo2}"
for p in $(pgrep -f "python3 /home/agilex/esp32_jack/jack_server.py --ns $NS"); do kill -INT "$p"; done
for i in $(seq 1 10); do pgrep -f "python3 /home/agilex/esp32_jack/jack_server.py --ns $NS" >/dev/null || break; sleep 1; done
source /opt/ros/humble/setup.bash
source ~/ws_rmw_zenoh_0111/install/setup.bash
source ~/agilex_ws/install/setup.bash
export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/localhost:7447"];scouting/multicast/enabled=false'
export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0
mkdir -p ~/agilex_ws/zenoh_logs
setsid nohup python3 /home/agilex/esp32_jack/jack_server.py --ns "$NS" </dev/null >~/agilex_ws/zenoh_logs/payload.log 2>&1 &
for i in $(seq 1 15); do grep -q "jack server up" ~/agilex_ws/zenoh_logs/payload.log 2>/dev/null && break; sleep 1; done
grep -m1 "jack server up" ~/agilex_ws/zenoh_logs/payload.log || { echo "jack server did NOT come up:"; tail -5 ~/agilex_ws/zenoh_logs/payload.log; exit 1; }
