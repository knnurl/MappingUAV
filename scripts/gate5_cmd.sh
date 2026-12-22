#!/usr/bin/env bash
# Gate 5 Part D commands (operator terminal T5). Every command assumes T1-T3 are running and,
# for takeoff/sortie, that the pilot has ALREADY put PX4 in Offboard on RC8 (rule E: AS2 never
# requests Offboard and may arm only in it). PX4 auto-disarms 10 s after arming without a takeoff,
# so `takeoff` arms and starts the takeoff in one go. Nothing here disarms: PX4 disarms by itself
# 2 s after a landing, and it refuses an unforced disarm in the air.
#
#   scripts/gate5_cmd.sh takeoff [height=0.8]               arm (AS2) + vertical takeoff
#   scripts/gate5_cmd.sh goto X Y Z [speed=0.3]             straight line to (X,Y,Z), earth frame:
#                                                           +x startup forward, +y startup left, z up
#   scripts/gate5_cmd.sh hover SECONDS                      send nothing; AS2 holds its last reference
#   scripts/gate5_cmd.sh land [speed=0.3]                   vertical landing (PX4 then disarms).
#                                                           Below ~0.23 m/s PX4's land detector never sees
#                                                           the landing (0.9 x LNDMC_Z_VEL_MAX): no disarm.
#   scripts/gate5_cmd.sh sortie X Y Z HOVER_S [speed=0.3]   one go: takeoff to Z, go to (X,Y,Z),
#                                                           hover, return above the takeoff point, land
#   scripts/gate5_cmd.sh state                              AS2 armed/offboard, geofence state
# Any failed step lands where the vehicle is. The pilot can take over at any time (RC8 off or
# sticks). After any landing, disarm or Offboard exit: restart T3 before the next flight (K2).
source ~/colcon_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY CYCLONEDDS_URI
set -u
NS=/drone0

say() { echo "$(date +%T) $*"; }
pose() {  # prints "x y z" of the AS2 estimate (earth frame)
  timeout 5 ros2 topic echo --once $NS/self_localization/pose 2>/dev/null \
    | awk '/position:/{p=1;next} p&&/x:/{x=$2} p&&/y:/{y=$2} p&&/z:/{z=$2;print x,y,z;exit}'
}
do_takeoff() {
  local h=$1 off
  off=$(timeout 5 ros2 topic echo --once $NS/platform/info 2>/dev/null | awk '/^offboard:/{print $2}')
  [ "$off" = "true" ] || { say "PX4 is not in Offboard: flip RC8 first"; return 1; }
  ros2 service call $NS/set_arming_state std_srvs/srv/SetBool "{data: true}" | grep -q "success=True" \
    || { say "arm refused (see T3 log)"; return 1; }
  say "armed; vertical takeoff to $h m"
  ros2 action send_goal $NS/TakeoffBehavior as2_msgs/action/Takeoff \
    "{takeoff_height: $h, takeoff_speed: 0.3}" | grep -q "takeoff_success: true" \
    || { say "takeoff FAILED"; return 1; }
  say "takeoff_success at $(pose)"
}
do_goto() {
  local x=$1 y=$2 z=$3 v=${4:-0.3}
  say "go_to ($x, $y, $z) at $v m/s"
  ros2 action send_goal $NS/GoToBehavior as2_msgs/action/GoToWaypoint \
    "{target_pose: {header: {frame_id: earth}, point: {x: $x, y: $y, z: $z}}, max_speed: $v, yaw: {mode: 0}}" \
    | grep -q "go_to_success: true" || { say "go_to FAILED"; return 1; }
  say "go_to_success at $(pose)"
}
do_land() {
  local v=${1:-0.3}
  say "landing at $v m/s"
  ros2 action send_goal $NS/LandBehavior as2_msgs/action/Land "{land_speed: $v}" \
    | grep -q "land_success: true" || { say "land FAILED: pilot takes over"; return 1; }
  say "land_success; PX4 disarms in ~2 s. Restart T3 before the next flight."
}

case "${1:-}" in
  takeoff) do_takeoff "${2:-0.8}" ;;
  goto)    do_goto "$2" "$3" "$4" "${5:-0.3}" ;;
  hover)   say "hover $2 s (sending nothing)"; sleep "$2"; say "hover done at $(pose)" ;;
  land)    do_land "${2:-0.3}" ;;
  sortie)
    X=$2; Y=$3; Z=$4; HOLD=$5; V=${6:-0.3}
    do_takeoff "$Z" || exit 1
    read -r X0 Y0 _ <<< "$(pose)"
    say "takeoff point recorded: ($X0, $Y0)"
    do_goto "$X" "$Y" "$Z" "$V" || { do_land; exit 1; }
    say "hover $HOLD s"; sleep "$HOLD"
    do_goto "$X0" "$Y0" "$Z" "$V" || { do_land; exit 1; }
    do_land
    ;;
  state)
    timeout 5 ros2 topic echo --once $NS/platform/info 2>/dev/null | grep -E "armed|offboard|state:"
    timeout 5 ros2 topic echo --once /geofence/state 2>/dev/null | grep data
    echo "pose: $(pose)"
    ;;
  *) sed -n 2,19p "$0"; exit 2 ;;
esac
