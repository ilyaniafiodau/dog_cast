# Finger Cursor Demo

Webcam → MediaPipe Hand Landmarker → index fingertip drives a cursor on a projected map.

To run the whole pipeline (pointing → Nav2 on the live SLAM map → the dog walks), see
[RUNBOOK.md](RUNBOOK.md). Without a projector, use `finger_screen.py`: the map appears on the
laptop screen, and the laptop webcam watches your hand.

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # once
# model: https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
.venv/bin/python finger_cursor.py
```

By default the app projects `resources/DogCast-map-ArUco.png` with four larger ArUco markers generated around it for camera calibration.

Options: `--camera N` choose a local device · `--camera-url URL` use a network stream · `--list` show working local cameras · `--map IMAGE` choose a different map.
Keys: `q`/`Esc` quit · `f` fullscreen projection · `m` mirror · `n` next camera.
The projected cursor follows the index fingertip in camera coordinates. Point close to the projection surface for accurate placement.
Tune `DWELL_START_RADIUS`, `DWELL_END_RADIUS` and the One Euro filter params in `finger_cursor.py`.

## Bring up DOGZILLA in Docker

On the DOGZILLA, ROS 2 Humble runs on the Pi 5 in the Docker container `vigilant_mclean`,
with host networking and `ROS_DOMAIN_ID=12`.

### Before you start
- Charge the dog. Run `sudo poweroff` on the Pi before you plug in the charger.
- The battery must be above 30 %. Below that, the dog lies down by itself.
- Set up the SSH alias: in `~/.ssh/config`, add `Host dogzilla`, with `HostName` set to the
  IP shown on the dog's OLED and `User pi`. Then run `ssh-copy-id dogzilla` once.

### 1. Free the serial port and start the container (once per boot)
```bash
ssh dogzilla
sh ~/DOGZILLA/app_dogzilla/kill_dogzilla.sh   # Yahboom's boot app holds the serial port and camera
pkill -f oled_dogzilla.py                     # the OLED battery reader also holds the serial port
sudo fuser -v /dev/ttyAMA0                    # expect no output
docker start vigilant_mclean
```

### 2. Copy the DogCast code into the container (after each code change)
`docker cp` fails on this container because of its `/dev/myspeech` mount, so stream a tar
through `docker exec` instead:
```bash
# laptop, in dogcast-interface/
rsync -av --exclude .venv --exclude __pycache__ ./ dogzilla:~/dogcast/
ssh dogzilla 'docker exec vigilant_mclean mkdir -p /root/dogcast && tar -C ~/dogcast --exclude=.git --exclude=__pycache__ -cf - . | docker exec -i vigilant_mclean tar -C /root/dogcast -xf -'
```

### 3. Open a terminal in the container, and start the robot
Each Pi terminal opens a shell in the container. The container's `.bashrc` sets the ROS
domain:
```bash
ssh dogzilla
docker exec -it vigilant_mclean bash
```

| Terminal | Command | What it starts |
|---|---|---|
| P1 | `ros2 launch bringup Navigation_bringup.launch.py` | Yahboom bringup: the lidar on `/scan`, the legs on `/cmd_vel`, the robot's TF |
| P2 | `bash /root/dogcast/slam/run_cartographer.sh [MAP_NAME]` | Cartographer SLAM: `/map`, and the TF `map → odom → base_footprint` |
| P3 | `bash /root/dogcast/robot/dogcast_pi_extras.sh` | the `/cmd_vel` watchdog, the map image publisher, and `web_video_server` |

Start them in this order, P1 → P2 → P3. Keep the dog still while P2 starts.

To stop, press Ctrl+C in P3, then P2, then P1. If P2 was started with a name, its Ctrl+C saves
the map to `/root/dogcast/maps/` first.

To leave the container, run `exit`: the container keeps running. To stop it, run
`docker stop vigilant_mclean`.

### 4. Check from the laptop
```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=12           # must match the container's domain
ros2 topic hz /scan               # about 10 Hz
ros2 run tf2_ros tf2_echo map base_footprint   # once P2 is running
```
If the laptop sees no topics:
- check `echo $ROS_DOMAIN_ID` on both sides;
- check that the Wi-Fi network does not block multicast.

### 5. Drive by hand (optional)
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.25 -p turn:=0.8
```
Teleop does not pass through the watchdog, and the base keeps doing the last command. Always
press `k` to stop.

Never drive by hand while Nav2 is running.

For the next steps (save a map, Nav2, pointing with a finger), see [RUNBOOK.md](RUNBOOK.md),
"Every session → 3".

## Project an image without the webcam

```bash
.venv/bin/python projected_map.py "/path/to/map.png"
```

The projection adds four ArUco markers around an unmarked image. Drag the **projection** window onto the projector, then press `f` for fullscreen or `q` / `Esc` to quit.

## Use Dogzilla's camera

Start the robot's camera publisher in its ROS 2 environment. On Yahboom's Pi 5 image the documented launch is `ros2 launch usb_cam camera.launch.py`. Use `ros2 topic list -t` to find the running topic with type `sensor_msgs/msg/Image`.

On the ROS 2 host that sees the camera topic, run [web_video_server](https://github.com/RobotWebTools/web_video_server). If the package is missing on Humble, install it with `sudo apt install ros-humble-web-video-server`.

```bash
ros2 run web_video_server web_video_server --ros-args -p address:=127.0.0.1
```

On the Mac, keep an SSH tunnel to that host open. Replace `USER@ROS_HOST` with its SSH login.

```bash
ssh -N -L 127.0.0.1:18080:127.0.0.1:8080 USER@ROS_HOST
```

In a second Mac terminal, run DogCast with the stream URL. Replace `/usb_cam/image_raw` with the topic found above.

```bash
camera_url='http://127.0.0.1:18080/stream?topic=/usb_cam/image_raw&type=mjpeg&qos_profile=sensor_data'
.venv/bin/python finger_cursor.py --camera-url "$camera_url"
```

Use the **camera** window to frame the projection with all four markers visible from Dogzilla. Keep Dogzilla stationary while pointing.

## Project the live LiDAR map and hand gestures

Start Cartographer and its occupancy grid publisher on the dog. In the same ROS 2 environment,
run the included publisher from a directory containing the script (it uses Python OpenCV and NumPy):

```bash
python3 lidar_map_publisher.py
```

It renders `/map` onto a fixed 20 × 15 m view centered at the map origin and publishes
`/dogcast/map_image_fixed`. As the grid grows or its origin shifts, a doorway stays at
the same image pixel. To cover another area, set `--bounds XMIN YMIN XMAX YMAX` in meters
before starting the session. Areas outside those bounds are cropped.

With the camera stream, web video server, and SSH tunnel above running, launch on the laptop:

```bash
.venv/bin/python finger_cursor.py \
  --camera-url 'http://127.0.0.1:18080/stream?topic=/usb_cam/image_raw&type=mjpeg&qos_profile=sensor_data' \
  --map-url 'http://127.0.0.1:18080/snapshot?topic=/dogcast/map_image_fixed'
```

Move **projection** to the projector and press **f**. Wait for **Map: tracking** on the
laptop, then point. The cursor, hold ring, and pins update on each processed camera frame.
The map refreshes in the background every five seconds. Set `--map-interval 2` for a
two-second interval. A failed refresh leaves the last map and all pins visible.

You can also pass the existing `/dogcast/map_image` snapshot URL for a map with fixed
origin, orientation, resolution, and dimensions. Use the included publisher for a growing
SLAM map. An image alone carries no world coordinates.

## Send confirmed goals to the robot

Thumbs-up converts the pins to metres in the map frame and passes them to `--send`:
`print` (the default), `udp://HOST:PORT` (JSON, see `goal_link.py`) or `ros2` (`/goal_pose`).
Thumbs-down also sends `clear`, which stops the robot. Status messages from the robot appear
as toasts.

### Nav2 on the SLAM map

`goal_bridge.py` runs on a ROS 2 Humble machine that sees the robot's Nav2 (same
`ROS_DOMAIN_ID`). It needs `sudo apt install ros-humble-nav2-msgs`.

```bash
python3 goal_bridge.py                    # listens on UDP 5005
```

It receives the goals over UDP, so the interface needs no ROS and can run on the Mac. The
bridge sends the goals one by one to the `navigate_to_pose` action. Each goal faces along the
path from the previous goal, or from the robot for the first one. New goals replace the
current ones, and thumbs-down cancels the navigation. Status goes back as toasts:
`accepted`, `moving` (once per goal), `arrived` and `aborted`. Ctrl+C on the bridge cancels the
navigation, because Yahboom's base keeps the last `/cmd_vel` with no timeout. Use
`--base-frame` if the robot frame is not `base_link`.

Without SLAM, `udp://PI_IP:5005` goes to `robot/simple_goto.py` instead: dead reckoning from
a taped start pose.

With the live LiDAR map, metres come from the viewport of `lidar_map_publisher.py`. If you
started it with other `--bounds` or `--resolution`, pass the same values to DogCast:

```bash
.venv/bin/python finger_cursor.py --camera-url "$camera_url" \
  --map-url 'http://127.0.0.1:18080/snapshot?topic=/dogcast/map_image_fixed' \
  --send udp://BRIDGE_HOST:5005      # add --map-bounds XMIN YMIN XMAX YMAX if changed
```

For a saved map_server map (`mymap.yaml` + `mymap.pgm`, e.g. from Cartographer):

```bash
.venv/bin/python finger_cursor.py --map-yaml mymap.yaml --send udp://PI_IP:5005
```

Any other map has no metres, so goals stay in map pixels and are not sent. To test without
the robot, run `python goal_listen.py` and use `--send udp://127.0.0.1:5005`; the example
map is `resources/test_map.yaml`. Self-checks: `python map_meta.py`, `python projected_map.py`.
The robot side is described in [robot/README.md](robot/README.md).

## Gestures
| Gesture | Action |
|---|---|
| Index finger out | Move the red cursor |
| Hold your pointing fingertip steady on the map for 2 seconds | Pin one blue goal. The blue ring shows progress as the allowed drift from your starting position grows. If you move away or stop pointing, return within the saved tolerance in 1 second to resume. The interruption adds no progress. You can also start a fresh hold at another spot. |
| Fist | Park the cursor and turn it grey |
| No recognized gesture | Hide the cursor |
| Thumbs down (four fingers curled) | Clear all pinned goals |
| Thumbs up | Confirm all pinned goals and turn them green |

Gesture logic lives in `gestures.py` (rule-based on landmarks, 3-frame debounce).
