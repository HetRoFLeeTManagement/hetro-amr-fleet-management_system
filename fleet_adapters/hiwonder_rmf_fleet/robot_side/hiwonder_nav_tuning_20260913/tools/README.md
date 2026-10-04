# Robot-side test tools (run INSIDE the robot container, e.g. `docker cp x.py hiwonder_1:/tmp/`)
| tool | what | motion |
|---|---|---|
| `navtest2.py <ns> [dx] [dock\|1]` | Guarded Nav2 test: goal dx m west of the dock, then back (`dock` = return leg only, `1` = out only). Cancels + zeroes cmd_vel on heading/direction/reverse faults or 45 s. Logs odom/AMCL/cmd_vel_nav to `/tmp/navtest2_<ns>.csv`. | yes, <= dx |
| `mppi_bisect.py <ns>` | Disables MPPI critics one at a time (vx 0.1, wz 0.3) and prints the first commands + MPPI's transformed plan. Found the Omni/vy_std NaN bug. | ~10 x 0.6 s probes |
| `planprobe.py <ns> [dx]` | NO motion: asks planner_server for the path and dumps local/global costmap costs around the robot. | none |
| `dirtest.py` / `rottest.py` / `strafetest.py <ns>` | LiDAR-differential kinematics checks (forward / CCW / strafe sign vs odometry). | ~1.5 s each |
| `verify_hw.sh` (laptop) | Live param + rate dump for both Hiwonders via fleet_common.sh. | none |
