#!/usr/bin/env bash
# View a .pcd map (and optionally the LIO path from a bag) in RViz.
# Usage: scripts/view_map.sh MAP.pcd [BAG_DIR]
set -u
MAP=$(realpath "$1"); BAG=${2:-}
source /opt/ros/humble/setup.bash; source ~/colcon_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY CYCLONEDDS_URI
DIR=$(dirname "$(realpath "$0")")
ros2 run pcl_ros pcd_to_pointcloud --ros-args -p file_name:="$MAP" -p tf_frame:=camera_init -p publishing_period_ms:=2000 &
PIDS=$!
if [ -n "$BAG" ]; then python3 "$DIR/publish_bag_path.py" "$(realpath "$BAG")" & PIDS="$PIDS $!"; fi
rviz2 -d "$DIR/view_map.rviz"
kill $PIDS 2>/dev/null
