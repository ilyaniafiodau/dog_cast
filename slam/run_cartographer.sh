#!/usr/bin/env bash
# Start Cartographer 2D SLAM for Nav2 on the DOGZILLA. Run it INSIDE the ROS container,
# after the bringup (P1) is up: this is terminal P2 in RUNBOOK.md.
#
# Starts, with their output in this terminal:
#   - cartographer_node with slam/dogzilla_nav2.lua: TF map -> odom -> base_footprint
#   - cartographer_occupancy_grid_node: /map at RESOLUTION, every PUBLISH_PERIOD seconds
#
# Usage (in the container):
#   bash /root/dogcast/slam/run_cartographer.sh            # Ctrl+C stops, nothing is saved
#   bash /root/dogcast/slam/run_cartographer.sh lab1       # Ctrl+C saves the map first, to
#                                                          # $MAP_DIR/lab1.{pbstream,pgm,yaml}
# Settings (environment):
#   DOGCAST_DIR=/root/dogcast   folder that holds slam/
#   MAP_DIR=/root/dogcast/maps  where a named map is saved
#   RESOLUTION=0.05             must match lidar_map_publisher.py --resolution
#   PUBLISH_PERIOD=1.0          seconds between /map updates
set -euo pipefail
set -m   # each child gets its own process group, so it keeps a normal Ctrl+C handler

DOGCAST_DIR="${DOGCAST_DIR:-/root/dogcast}"
MAP_DIR="${MAP_DIR:-$DOGCAST_DIR/maps}"
RESOLUTION="${RESOLUTION:-0.05}"
PUBLISH_PERIOD="${PUBLISH_PERIOD:-1.0}"
CONFIG_DIR="$DOGCAST_DIR/slam"
CONFIG=dogzilla_nav2.lua
SAVE_NAME="${1:-}"

# docker exec does not read .bashrc, which is where the container sets the domain.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-12}"
set +u; source /opt/ros/humble/setup.bash; set -u
echo "[info] ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset}  config: $CONFIG_DIR/$CONFIG"

[[ -f "$CONFIG_DIR/$CONFIG" ]] || { echo "[error] $CONFIG_DIR/$CONFIG not found (copy the code, RUNBOOK one-time setup)"; exit 1; }
if pgrep -f "cartographer_(node|occupancy_grid_node)" >/dev/null; then
  echo "[error] Cartographer is already running (Ilya's run?). Stop it first:"
  pgrep -af "cartographer_(node|occupancy_grid_node)"
  exit 1
fi
for _ in $(seq 10); do ros2 topic list 2>/dev/null | grep -qx /scan && break; sleep 1; done
ros2 topic list 2>/dev/null | grep -qx /scan || echo "[warn] no /scan yet: is the bringup (P1) running?"

PIDS=()
start() { "$@" </dev/null & PIDS+=($!); }
start ros2 run cartographer_ros cartographer_node \
  -configuration_directory "$CONFIG_DIR" -configuration_basename "$CONFIG"
start ros2 run cartographer_ros cartographer_occupancy_grid_node \
  -resolution "$RESOLUTION" -publish_period_sec "$PUBLISH_PERIOD"

save_map() {
  mkdir -p "$MAP_DIR"
  local stem="$MAP_DIR/$SAVE_NAME"
  echo "[save] finishing the trajectory and writing $stem.pbstream ..."
  timeout 30 ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory \
    "{trajectory_id: 0}" >/dev/null || echo "[warn] finish_trajectory failed"
  timeout 60 ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
    "{filename: '$stem.pbstream', include_unfinished_submaps: true}" >/dev/null \
    || { echo "[error] write_state failed, map not saved"; return 0; }
  timeout 60 ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
    -map_filestem="$stem" -pbstream_filename="$stem.pbstream" -resolution="$RESOLUTION" \
    >/dev/null 2>&1 || echo "[warn] pbstream_to_ros_map failed (the .pbstream is kept)"
  ls -l "$stem".* 2>/dev/null || true
  return 0
}

stop_all() {
  trap '' INT TERM   # a second Ctrl+C must not cut the save short
  set +e             # inside a trap, a failed step must not skip stopping the nodes
  echo
  if [[ -n "$SAVE_NAME" ]]; then save_map; fi
  echo "[stop] stopping Cartographer ..."
  for pid in "${PIDS[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  for _ in $(seq 50); do
    alive=0; for pid in "${PIDS[@]}"; do kill -0 "$pid" 2>/dev/null && alive=1; done
    (( alive )) || break; sleep 0.1
  done
  for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  echo "[stop] done"
  exit 0
}
trap stop_all INT TERM

sleep 3
echo "[ok] Cartographer running. On the laptop: ros2 run tf2_tools view_frames"
[[ -n "$SAVE_NAME" ]] && echo "[ok] Ctrl+C saves the map as $MAP_DIR/$SAVE_NAME.* and then stops"
wait
