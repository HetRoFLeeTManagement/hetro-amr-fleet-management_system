# Hiwonder navigation + localization tuning (2026-09-13)

Applied to BOTH hiwonder1 (192.168.0.106) and hiwonder2 (192.168.0.197).
Robot-side originals are in `/home/ros2_hiwonder/backups_mppi_20260913/` on each
robot (moved OUT of `src/` because `hiwonder_navigation/setup.py` globs
`config/*` and `launch/**` and was installing the .bak files as data).

## Trigger
hiwonder1 clipped a docked limo2 while leaving its dock. Causal chain found:
1. Nav graph routes every dock exit along a feeder at x~-0.5, i.e. 0.51 m from
   each docked robot's centre -> 0.13 m body clearance past a docked neighbour.
   (NOT changed here - graph edit is the user's call; a parallel lane at x~-1.08
   already exists.)
2. limo2's AMCL cov was 1.94 > adapter COV_GATE 0.5, so its state was withheld
   and RMF had no limo2 to negotiate against.
3. Nav2 local avoidance was weak: DWB, costmap 5 Hz vs controller 10 Hz,
   accel 2.5/3.2, obstacle_max_range 2.5 m.

## Changes (per file)
| file | change |
|---|---|
| `config/nav2_controller_mppi.yaml` | NEW. MPPI ported from the Limo tuning: Omni model, vy DISABLED (vy_max 0, vy_std 0, min_y_velocity_threshold 0.5), vx 0.30/-0.15, wz 0.8, time_steps 30 x 0.1 s, CostCritic collision_cost 1e6 with **consider_footprint: False** (True hard-fails on nav2 1.1.20 when the costmap uses robot_radius instead of a footprint polygon - it killed controller_server on first try). Nav2 xy tol 0.20. |
| `launch/navigation.launch.py` (**PER ROBOT** - it hardcodes the namespace default; hiwonder1/ and hiwonder2/ dirs), `launch/include/bringup.launch.py`, `launch/include/navigation_base.launch.py` | new `controller:=mppi|dwb|teb` arg (default **mppi**). Legacy `use_teb:=true` still forces TEB. Rollback = `controller:=dwb`. |
| `config/nav2_params.yaml` | AMCL OmniMotionModel (hw1 parity); local costmap update 5->10 Hz; obstacle_max_range 2.5->6.0, raytrace 3.0->8.0; expected_planner_frequency 1->10; velocity_smoother max_velocity [0.30,0,0.8], min [-0.15,0,-0.8], max_accel/decel +-[0.5,0,0.5]; behavior_server rotational_acc_lim 3.2->0.8, max_rotational_vel 1.0->0.8. initial_pose kept per robot (hw1 y=5, hw2 y=6). |
| `hiwonder_controller/config/ekf.yaml` | sensor_timeout 2.0 -> 0.1 |
| `hiwonder_controller/hiwonder_controller/odom_publisher_node.py` | hw2's version (linear_x_direction param + sideways odom integration) + NEW `cmd_vel_timeout` (0.5 s -> motors zeroed). The chassis driver has no timeout of its own. |
| `hiwonder_controller/config/calibrate_params.yaml` | hw1: explicit `linear_x_direction: -1.0`; both: `cmd_vel_timeout: 0.5` |
| laptop `hiwonder_fleet_config.yaml` | limits linear [0.30,0.4] angular [0.8,0.5] to track MPPI |

Tolerance stack unchanged: Nav2 xy 0.20 < RMF merge 0.30 < adapter GATE_M 0.40.

## Lessons from the first deploy attempt
- `.bak` files inside `src/hiwonder_navigation/{config,launch}` get installed by setup.py's glob -> keep backups OUTSIDE src (now in `/home/ros2_hiwonder/backups_mppi_20260913/`).
- `navigation.launch.py` is per-robot. Pushing hw1's copy to hw2 made hw2 launch as `hiwonder1` and collide with the real one on the network.

## Still open
- Graph feeder lane geometry (root cause of the 13 cm clearance).
- robot_radius 0.16 is UNVERIFIED (URDF is mesh-only). Measure the chassis.
- AMCL bond-timeout crash ~300 s after start on both Hiwonders; MPPI adds CPU,
  watch it. Drop batch_size 2000 -> 1500 if the nav2 container saturates a Pi 5.
- Strafe under Nav2 is disabled until proven; enable via vy_max/vy_min/vy_std.

## 2026-09-14 follow-up fixes (both robots)
| file | change |
|---|---|
| `launch/include/navigation_base.launch.py` | TF remap `('/tf','tf')` -> `('tf','/tf')` (same direction as localization/bringup). bt_navigator was the only Nav2 node whose TF listener honoured the old remap; it sat on `/hiwonderN/tf` (0 publishers) and never saw `map`: 600+ `No Transform available` errors per goal, `Begin navigating from (0.00, 0.00)`, BT tick blocking 0.1 s/cycle. Pre-existing (in logs from 2026-09-05). |
| robot `src/` | 20+ stray `*.bak*` files moved to `/home/ros2_hiwonder/backups_mppi_20260913/h1fix/`; stale installed copies deleted from `install/hiwonder_navigation/share`. |
| laptop master graph `mapy/caar_lab hall/rmf_map/0.yaml` (+ both fleet `nav_graph/0.yaml`) | added return lane `8 -> 7` (hiwonder2_dock had only an exit lane -> RMF could never send hiwonder2 back to its charger); `is_charger`/`is_parking_spot` on both Hiwonder docks (parity with Limo docks). validate_graph: every dock reachable from every dock. Backup `0.yaml.bak_docks_20260914`. |

Finding from the first MPPI test (hiwonder1, 0.5 m west of dock, 2026-09-13): MPPI turned ~100 deg CW and reversed ~1.1 m (odometry-confirmed, IMU agrees on the rotation) and ran into the neighbour; AMCL lost (31 %). Not a kinematic inversion. Under investigation with `navtest2.py` (guarded, CSV-logging).

## 2026-09-14 ROOT CAUSE FOUND: MPPI `motion_model: Omni` + `vy_std: 0.0` = NaN costs
Guarded tests (`navtest2.py`, `mppi_bisect.py`) on hiwonder2 at its dock: for a goal
0.4 m straight ahead MPPI's FIRST command was already vx = vx_max AND wz = wz_max, held
constant. Disabling each critic in turn changed nothing; the output scales exactly with
the limits (wz/vx = wz_max/vx_max). In Humble MPPI 1.1.20 the holonomic branch adds
`gamma / vy_std^2 * sum(vy_ctrl * noise_vy)` = inf * 0 = NaN to every trajectory cost, the
softmax collapses and the clipped control sequence sits on the bounds. Same mechanism
drove hiwonder1 into limo2 on 2026-09-13 (turned ~100 deg and ran into the neighbour).
Fix: `motion_model: "DiffDrive"` (strafing was disabled anyway). `motion_model` is NOT
runtime-reconfigurable - restart the nav stack. Backup on each robot:
`backups_mppi_20260913/nav2_controller_mppi.yaml.bak_omni_nan_20260914`.
Rotation calibration check from the same run: odom +33.4 deg vs AMCL +32.5 deg (hiwonder2)
-> `angular_correction_factor 0.70` is right for this chassis.

## 2026-09-14 post-fix verification and `vx_min: 0.0`
With DiffDrive both robots drive a 0.4-0.7 m forward goal dead straight (peak wz 0.04-0.15,
yaw drift 1-3 deg, cmd_vel_nav 10-11 Hz, nav2 container 50-80 % of the Pi 5's 400 %).
A goal BEHIND the robot with `vx_min -0.15` made hiwonder2 reverse and stall 0.21 m short
(lateral offset it cannot fix in reverse) -> `Failed to make progress`. Set `vx_min: 0.0`
(RMF has `reversible: false`); a FAR goal behind then works (hiwonder2 dock return
from (-0.45,5.87,107 deg) -> (-0.01,5.96,174 deg) in 13 s.
Note: `xy_goal_tolerance 0.20` means the robot stops up to 20 cm short of an RViz arrow;
RMF's GATE_M 0.40 > merge 0.30 > 0.20 stack is unchanged.
`progress_checker`: 0.5 m/10 s -> 0.25 m/15 s (rotation is not progress; a U-turn + short hop
tripped it once during an otherwise successful dock return).
BUT with `vx_min 0.0` a goal 0.28 m directly behind (hiwonder1) stalled for 45 s: inside
GoalAngleCritic's 0.4 m zone the U-turn is penalised and forward-only cannot reach it.
FINAL: `vx_min: -0.15` restored (short reversing allowed, RMF never asks for it) and
`xy_goal_tolerance: 0.20 -> 0.25` (the reverse case had stopped 0.215 m short). Tolerance
stack now Nav2 0.25 < RMF merge 0.30 < adapter GATE_M 0.40.
