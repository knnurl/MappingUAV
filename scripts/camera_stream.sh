#!/usr/bin/env bash
# D435(i) colour stream: 640x480@30, browser view on :8080, optional RViz and recording.
# Usage: scripts/camera_stream.sh [--rviz] [--record]
#   browser: the server listens on 127.0.0.1 only. From the laptop:
#     ssh -N -L 8080:localhost:8080 neric@<jetson-ip>
#     then open http://localhost:8080/stream?topic=/camera/camera/color/image_raw
#   --record writes JPEG-compressed frames to ~/flight_logs/camera_<time> (needs
#   ros-humble-image-transport-plugins). Off by default. Never record raw images in flight.

RVIZ=0; RECORD=0
for a in "$@"; do case $a in --rviz) RVIZ=1;; --record) RECORD=1;; *) echo "unknown option $a"; exit 2;; esac; done
source /opt/ros/humble/setup.bash; source ~/colcon_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY CYCLONEDDS_URI
set -u
DIR=$(dirname "$(realpath "$0")"); PIDS=""
ros2 run realsense2_camera realsense2_camera_node --ros-args -r __ns:=/camera -r __node:=camera \
  -p enable_color:=true -p enable_depth:=false -p enable_infra1:=false -p enable_infra2:=false \
  -p enable_gyro:=false -p enable_accel:=false -p rgb_camera.color_profile:=640,480,30 &
PIDS="$PIDS $!"
ros2 run web_video_server web_video_server --ros-args -p port:=8080 -p address:=127.0.0.1 & PIDS="$PIDS $!"
if [ $RECORD = 1 ]; then
  if ros2 pkg list | grep -q compressed_image_transport; then
    ros2 bag record -o ~/flight_logs/camera_$(date +%Y%m%d_%H%M%S) /camera/camera/color/image_raw/compressed & PIDS="$PIDS $!"
  else
    echo "--record needs: sudo apt install ros-humble-image-transport-plugins (not recording)"
  fi
fi
trap 'kill -INT $PIDS 2>/dev/null; wait' INT TERM
if [ $RVIZ = 1 ]; then rviz2 -d "$DIR/camera_view.rviz"; kill -INT $PIDS 2>/dev/null; wait; else wait; fi
