#!/usr/bin/env bash
# convert_to_hiwonder2.sh
#
# Run this INSIDE the container on hiwonder2 AFTER `docker load`-ing the image
# exported from hiwonder1. The image is a clone of hiwonder1, so every
# namespace, frame prefix, topic and the AMCL initial pose still say
# "hiwonder1". This rewrites them.
#
#   docker load < hiwonder1_export_2026-09-13.tar.gz
#   docker run -d --name hiwonder_1 --network host --privileged \
#       -v /dev:/dev hiwonder1_export:2026-09-13 sleep infinity
#   docker cp /mnt/pendrive/convert_to_hiwonder2.sh hiwonder_1:/home/ros2_hiwonder/
#   docker exec -it hiwonder_1 bash /home/ros2_hiwonder/convert_to_hiwonder2.sh
#
# WHAT IT CHANGES (verified list, from grep on the hiwonder1 image):
#   navigation.launch.py            namespace default
#   nav2_params.yaml                initial_pose  (0,5) -> (0,6)  = hiwonder2_dock
#   robot_description.launch.py     frame_prefix default
#   hiwonder1_start.launch.py       -> renamed hiwonder2_start.launch.py
#   odom_publisher.launch.py        namespace + odom/base/imu frame defaults
#   ld19.launch.py                  namespace, topic_name, frame_id
#   mapper_params_online_async.yaml odom/base frame, scan_topic
#   controller.launch.py, ekf.yaml  comments only (frames come from the
#                                   "namespace/" ReplaceString substitution)
# NOTE: no `set -u`. ROS's /opt/ros/humble/setup.bash references unset
# variables (AMENT_TRACE_SETUP_FILES), so `set -u` aborts the build step.
set -eo pipefail
WS=/home/ros2_hiwonder
SRC=$WS/src
STAMP=$(date +%Y%m%d)

echo "== backing up src/ =="
tar -C $WS -czf $WS/src_hiwonder1_backup_$STAMP.tar.gz src
echo "   $WS/src_hiwonder1_backup_$STAMP.tar.gz"

echo "== rewriting hiwonder1 -> hiwonder2 =="
grep -rl "hiwonder1" $SRC --include="*.py" --include="*.yaml" --include="*.xml" 2>/dev/null \
  | while read -r f; do
      sed -i 's/hiwonder1/hiwonder2/g' "$f"
      echo "   $f"
    done

echo "== renaming the bringup launch file =="
if [ -f "$SRC/base_bringup/hiwonder_controller/launch/hiwonder1_start.launch.py" ]; then
  mv "$SRC/base_bringup/hiwonder_controller/launch/hiwonder1_start.launch.py" \
     "$SRC/base_bringup/hiwonder_controller/launch/hiwonder2_start.launch.py"
  echo "   -> hiwonder2_start.launch.py"
fi

echo "== initial_pose -> hiwonder2_dock (0.0, 6.0) =="
# hiwonder1_dock is (0,5); hiwonder2_dock is (0,6). The sed above only changed
# the NAME in the comment, not the numeric y value - fix that explicitly.
python3 - "$SRC/hiwonder_navigation/config/nav2_params.yaml" <<'PY'
import re, sys
p = sys.argv[1]
s = open(p).read()
new, n = re.subn(r"(initial_pose:\s*\n\s*x:\s*0\.0\s*\n\s*)y:\s*5\.0",
                 r"\g<1>y: 6.0", s)
if n == 0:
    print("   WARNING: initial_pose y: 5.0 not found - set it to 6.0 by hand")
else:
    open(p, "w").write(new)
    print(f"   initial_pose y: 5.0 -> 6.0 ({n} occurrence)")
PY

echo "== stale build artifacts must go, or colcon reuses hiwonder1 paths =="
rm -rf $WS/build $WS/install $WS/log

echo "== rebuild =="
cd $WS
set +u
source /opt/ros/humble/setup.bash
set -u 2>/dev/null || true
colcon build --symlink-install

echo
echo "== verify: nothing should say hiwonder1 =="
if grep -rn "hiwonder1" $SRC --include="*.py" --include="*.yaml" 2>/dev/null | grep -v Binary; then
  echo "   ^^ leftovers above - review them"
else
  echo "   clean"
fi
echo
echo "DONE. Remaining MANUAL steps:"
echo "  1. cyclonedds_hiwonder.xml still binds wlan0 - correct, no change needed,"
echo "     but update its header comment which names hiwonder1/192.168.0.106."
echo "  2. Re-enable hiwonder2 in the workstation fleet config:"
echo "       ros2_fleet/src/hiwonder_rmf_fleet/config/hiwonder_fleet_config.yaml"
echo "     (uncomment the hiwonder2 block under rmf_fleet.robots)"
echo "  3. Launch:  ros2 launch hiwonder_controller hiwonder2_start.launch.py"
echo "              ros2 launch hiwonder_navigation navigation.launch.py"
echo "  4. Place the robot at hiwonder2_dock = (0.0, 6.0), 1 m past hiwonder1,"
echo "     same heading, then verify with scan_match_check.py (target >=85%)."
