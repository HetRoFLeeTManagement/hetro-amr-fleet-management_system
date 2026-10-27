#!/bin/bash
source "${FLEET_COMMON:-$(cd "$(dirname "$(readlink -f "$0")")/../../../../.." && pwd)/scripts/fleet_common.sh}"
load_credentials

for r in hiwonder1 hiwonder2; do
  ip=$(discover_ip "$r"); [[ -z "$ip" ]] && { echo "$r: not found"; continue; }
  echo "=============== $r ($ip) ==============="
  rin "$r" "$ip" 'R=/'"$r"';
g(){ printf "  %-46s " "$1 $2"; timeout 12 ros2 param get $1 $2 2>&1 | grep -oE "is: .*|not set|Node not found" | head -1; };
g $R/controller_server FollowPath.plugin;
g $R/controller_server FollowPath.motion_model;
g $R/controller_server FollowPath.batch_size;
g $R/controller_server FollowPath.vx_max;
g $R/controller_server FollowPath.vy_max;
g $R/controller_server FollowPath.wz_max;
g $R/controller_server FollowPath.CostCritic.consider_footprint;
g $R/controller_server general_goal_checker.xy_goal_tolerance;
g $R/local_costmap/local_costmap update_frequency;
g $R/local_costmap/local_costmap robot_radius;
g $R/velocity_smoother max_accel;
g $R/velocity_smoother max_velocity;
g $R/planner_server expected_planner_frequency;
g $R/behavior_server rotational_acc_lim;
g $R/amcl robot_model_type;
g $R/ekf_filter_node sensor_timeout;
g $R/odom_publisher cmd_vel_timeout;
g $R/odom_publisher linear_x_direction;
echo "  --- rates ---";
for t in local_costmap/costmap_updates cmd_vel scan odom; do printf "  %-34s " $R/$t; timeout 8 ros2 topic hz $R/$t 2>/dev/null | grep -m1 -oE "rate: [0-9.]+" || echo "(no msgs / silent)"; done;
echo "  --- CPU (idle nav stack) ---";
top -bn2 -d1 | awk "/^top/{n++} n==2 && NR>0 && \$9>2 {printf \"  %5.1f%% %s\n\",\$9,\$12}" | sort -rn | head -5;
top -bn2 -d1 | grep -m2 "Cpu(s)" | tail -1 | sed "s/^/  /"'
done
