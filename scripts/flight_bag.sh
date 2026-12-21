#!/usr/bin/env bash
# Record a flight bag (terminal T4). Start on the ground before arming; Ctrl-C after disarm.
# Usage: scripts/flight_bag.sh NAME [--map]
#   NAME   bag name, e.g. gate4_2026-12-21_4  -> ~/flight_logs/NAME
#   --map  also record /cloud_registered (FAST-LIO's registered scans, ~70 MB/min) so a map can be
#          built afterwards:  PYTHONNOUSERSITE=1 python3 scripts/build_map_from_bag.py ~/flight_logs/NAME out.pcd
#          Never records raw /livox/lidar (too heavy in flight). Ground test 2026-12-21 and the
#          2026-12-18 map flight showed no effect on LIO with /cloud_registered recorded.
# Score a Gate 4 hover afterwards: python3 scripts/gate4_hold_check.py ~/flight_logs/NAME
if [ $# -lt 1 ] || [[ $1 == --* ]]; then sed -n 2,9p "$0"; exit 2; fi
NAME=$1; MAP=0
[ "${2:-}" = "--map" ] && MAP=1
source ~/colcon_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY CYCLONEDDS_URI
set -u
OUT=~/flight_logs/$NAME
[ -e "$OUT" ] && { echo "$OUT already exists; pick a new NAME"; exit 1; }
TOPICS="/Odometry /fmu/out/vehicle_odometry /fmu/out/vehicle_local_position \
/fmu/out/vehicle_status /fmu/out/vehicle_status_v1 /px4_odom_bridge/status /px4_odom_bridge/state"
[ $MAP = 1 ] && TOPICS="$TOPICS /cloud_registered"
echo "recording to $OUT (map cloud: $([ $MAP = 1 ] && echo yes || echo no))"
exec ros2 bag record -o "$OUT" $TOPICS
