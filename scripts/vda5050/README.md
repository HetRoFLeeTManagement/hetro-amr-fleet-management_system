> Full documentation: `~/Desktop/Knowledge_Transfer_Claude_Chat/VDA5050_bridge/VDA5050_FLEET_COMPLETE_GUIDE.md`

# scripts/vda5050 — run the fleet in VDA 5050 mode (CycloneDDS localhost + MQTT)

| File | Runs on | Role |
|---|---|---|
| `Fleet_VDA.sh` | laptop | `deploy / start / stop / status / logs / restart-vda / stop-vda / bringup / nav / watchdog / payload / vda / stop-own [--robots a,b]` for the robots, in parallel (default: limo1 hiwonder1 hiwonder2 turtlebot1; limo2 only when named) |
| `robot_vda.sh` | robot (copied in on every call) | `start / stop / status / restart-vda / <step> / stop-own`: 1/4 bringup → 2/4 Nav2 → 3/4 `rmf_watchdog.py` (+ limo2 jack server) → 4/4 `fleet_vda5050_robot` |
| `rmf_vda.sh` | laptop | the FMS: `start [limo1 limo2 hiwonder turtlebot]` = VDA 5050 bridge (if not running) + RMF schedule + dispatcher + the named adapters (default limo1 hiwonder); `add <adapter>`, `status`, `stop` (RMF and bridge). Same `ros2 run` commands as before, CycloneDDS localhost instead of zenoh0. Logs `~/ros2_fleet/log/vda_rmf/` |
| `rmf_task_watch.py` | laptop | read-only: every RMF task from dispatch to end (`/dispatch_states`, `/fleet_states`) |
| `wifi_watch.py` | laptop | read-only: ping internet / router / robots (loss, round trip), laptop Wi-Fi retries, each robot's Wi-Fi signal, MQTT load |
| `fault_inject.sh` | laptop | **only on purpose**: `freeze [s]` (bridge stopped), `crash [s]` (bridge killed + restarted), `wifi-drop <robot> [s]` (robot wlan0 off, sudo) — robots must be held by their watchdogs within 3 s and resume |

* Same robot launch files, Nav2 params, watchdog and extra env (`MACHINE_TYPE`, `LDS_MODEL`, …) as `~/ros2_fleet/scripts/zenoh/Fleet_Zenoh.sh`
  / `robot_zenoh.sh`, which stay untouched as the **Zenoh fallback**. Only the middleware environment differs:
  `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `ROS_DOMAIN_ID=0`, `CYCLONEDDS_URI=<vda5050_ws>/cyclonedds_localhost.xml`
  (loopback only), no Zenoh router. `stop` kills the processes of either mode, so switching modes leaves nothing behind.
* Logs on the robot: `<workspace>/vda_logs/{hw,nav,watchdog,payload,vda5050}.log`.
* Laptop: Mosquitto must listen on the Fleet LAN (`/etc/mosquitto/conf.d/fleet.conf`: `listener 1883 0.0.0.0`,
  `allow_anonymous true`).

```bash
./Fleet_VDA.sh deploy --robots hiwonder1        # once, and after code changes
./Fleet_VDA.sh start  --robots limo1,hiwonder1,hiwonder2,turtlebot1
./rmf_vda.sh start limo1 hiwonder turtlebot     # bridge + RMF -> "Registered 1/1", "2/2", "1/1"
cd ~/ros2_fleet && source src/vda5050_connector/dds/env_localhost.sh && python3 scripts/tasks/wms_v2.py   # tasks
python3 wifi_watch.py --log ~/ros2_fleet/log/vda_rmf/wifi_watch.log                       # optional, any time
./Fleet_VDA.sh status | logs --robots limo1
./rmf_vda.sh stop ; ./Fleet_VDA.sh stop
```
* **After a code deploy while the robots are running**: `./Fleet_VDA.sh restart-vda` restarts only the VDA 5050 node;
  AMCL keeps the pose.
* A full `start` initialises AMCL at the dock pose (heading 180°, hiwonder2 −90°). RMF brings robots back onto the dock
  facing ≈ 0° (heading of the last lane), so turn them around — or send their real pose with
  `ros2 run fleet_vda5050_bridge mock_rmf initialpose <robot> x y yaw_deg` (VDA 5050 initPosition) — before a full start.

**Shared robot (someone else working on it, e.g. limo2's jack):** never `start` / `stop` there — `stop` kills every ROS
and jack process on the robot. Run the steps one by one and stop only what they started:
```bash
./Fleet_VDA.sh bringup --robots limo2     # then: nav, vda (watchdog, payload only when wanted)
./Fleet_VDA.sh stop-own --robots limo2    # each step runs in its own process group (vda_logs/<step>.pgid)
```
