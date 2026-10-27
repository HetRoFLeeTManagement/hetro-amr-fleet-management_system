# Source me (do not execute):   source ~/ros2_fleet/src/vda5050_connector/dds/env_localhost.sh
#
# ROS 2 Humble + CycloneDDS restricted to 127.0.0.1, domain 0, plus the VDA 5050 bridge install space.
# Overrides whatever ~/.bashrc set (it selects CycloneDDS on wlp6s0 with multicast, and the zenoh0 alias
# selects rmw_zenoh) - in this shell ROS traffic cannot leave the machine.

_VDA_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

source /opt/ros/humble/setup.bash
# limo_msgs etc. (the fleet workspace) - needed later by the listener side for LimoStatus
_WS_DIR="$(cd "$_VDA_DIR/../.." && pwd)"   # the ros2_fleet workspace (any folder)
[ -f "$_WS_DIR/install/setup.bash" ] && source "$_WS_DIR/install/setup.bash"
# this bridge (built into vda5050_connector/install, never into the fleet's own install space)
[ -f "$_VDA_DIR/install/setup.bash" ] && source "$_VDA_DIR/install/setup.bash"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI="file://$_VDA_DIR/dds/cyclonedds_localhost.xml"
unset ROS_LOCALHOST_ONLY ZENOH_CONFIG_OVERRIDE ZENOH_ROUTER_CHECK_ATTEMPTS

# A ros2 CLI daemon started under another RMW/config would show stale or foreign topics.
ros2 daemon stop >/dev/null 2>&1 || true

echo "[vda5050] ROS 2 humble | RMW=$RMW_IMPLEMENTATION | ROS_DOMAIN_ID=$ROS_DOMAIN_ID | DDS on loopback only"
unset _VDA_DIR _WS_DIR
