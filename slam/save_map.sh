#!/usr/bin/env bash
# Save the current Cartographer map WITHOUT stopping SLAM. Run it in the container while
# run_cartographer.sh (P2) is up. Writes $MAP_DIR/NAME.pbstream (full SLAM state) and
# NAME.pgm + NAME.yaml (map_server map, the format finger_screen.py --map-yaml reads).
#
# Usage (in the container):  bash /root/dogcast/slam/save_map.sh NAME
# From the laptop:           ssh dogzilla 'docker exec vigilant_mclean bash /root/dogcast/slam/save_map.sh NAME'
set -euo pipefail

NAME="${1:?usage: save_map.sh NAME}"
DOGCAST_DIR="${DOGCAST_DIR:-/root/dogcast}"
MAP_DIR="${MAP_DIR:-$DOGCAST_DIR/maps}"
RESOLUTION="${RESOLUTION:-0.05}"
# docker exec does not read .bashrc, which is where the container sets the domain.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-12}"
set +u; source /opt/ros/humble/setup.bash; set -u

stem="$MAP_DIR/$NAME"
mkdir -p "$MAP_DIR"
echo "[save] ROS_DOMAIN_ID=$ROS_DOMAIN_ID, writing $stem.pbstream ..."
out=$(timeout 60 ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '$stem.pbstream', include_unfinished_submaps: true}" 2>&1) || true
if ! grep -q "code=0" <<<"$out"; then
  echo "[error] write_state failed (is run_cartographer.sh running?):"; echo "$out" | tail -2; exit 1
fi
timeout 60 ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
  -map_filestem="$stem" -pbstream_filename="$stem.pbstream" -resolution="$RESOLUTION" >/dev/null 2>&1 \
  || { echo "[error] pbstream_to_ros_map failed (the .pbstream is kept)"; exit 1; }
ls -l "$stem".*
echo "[ok] saved; SLAM keeps running"
