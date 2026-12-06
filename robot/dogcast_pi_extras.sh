#!/usr/bin/env bash
# DogCast helpers for the Pi, run INSIDE the ROS container, after the bringup (P1) and
# Cartographer (P2) are up. Starts, with logs in $LOG_DIR:
#   - lidar_map_publisher.py : /map -> /dogcast/map_image_fixed (fixed 20 x 15 m viewport)
#   - web_video_server       : HTTP on 127.0.0.1:8080, reached from the laptop via SSH tunnel
#   - cmd_vel_watchdog.py    : /dogcast/cmd_vel_nav (Nav2) -> /cmd_vel, stops on silence
# Ctrl+C stops all three; the watchdog sends a last stop to the dog.
#
# Usage (in the container): bash /root/dogcast/robot/dogcast_pi_extras.sh
#   DOGCAST_DIR=/root/dogcast  folder with lidar_map_publisher.py and robot/
#   MAP_ARGS="--bounds -10 -7.5 10 7.5 --resolution 0.05"  must match the laptop's
#                              --map-bounds / --map-resolution (these are the defaults)
set -euo pipefail
set -m   # each child gets its own process group, so it keeps a normal Ctrl+C handler

DOGCAST_DIR="${DOGCAST_DIR:-/root/dogcast}"
LOG_DIR="${LOG_DIR:-/tmp/dogcast_logs}"
MAP_ARGS="${MAP_ARGS:-}"
mkdir -p "$LOG_DIR"
# docker exec does not read .bashrc, which is where the container sets the domain.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-12}"
set +u; source /opt/ros/humble/setup.bash; set -u
echo "[info] ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset}  logs: $LOG_DIR"

PIDS=()
cleanup() {
  trap '' INT TERM
  set +e
  echo; echo "[stop] stopping DogCast helpers (the watchdog sends a last stop)..."
  for pid in "${PIDS[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
  for _ in $(seq 50); do
    alive=0; for pid in "${PIDS[@]}"; do kill -0 "$pid" 2>/dev/null && alive=1; done
    (( alive )) || break; sleep 0.1
  done
  for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
  echo "[stop] done"
  exit 0
}
trap cleanup INT TERM

# shellcheck disable=SC2086
python3 "$DOGCAST_DIR/lidar_map_publisher.py" $MAP_ARGS </dev/null >"$LOG_DIR/map_publisher.log" 2>&1 &
PIDS+=($!)
ros2 run web_video_server web_video_server --ros-args -p address:=127.0.0.1 \
  </dev/null >"$LOG_DIR/web_video_server.log" 2>&1 &
PIDS+=($!)
python3 "$DOGCAST_DIR/robot/cmd_vel_watchdog.py" </dev/null >"$LOG_DIR/watchdog.log" 2>&1 &
PIDS+=($!)

sleep 3
for name in map_publisher web_video_server watchdog; do
  echo "--- $name"; tail -n 3 "$LOG_DIR/$name.log" || true
done
echo "[ok] running. Watch: tail -f $LOG_DIR/*.log   Ctrl+C to stop."
wait
