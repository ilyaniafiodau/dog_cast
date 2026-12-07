# Finger Cursor Demo

Webcam → MediaPipe Hand Landmarker → index fingertip drives a cursor on a projected map.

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

## Navigate DOGZILLA from the projected map

The Pi runs the Yahboom drivers, Cartographer, and the velocity watchdog. A Linux ROS 2 Humble
host on the same ROS network runs Nav2 and serves the map to the projector. The projector
computer runs the existing DogCast Python app and connects to the navigation host over SSH.

### Pi 5 and ROS 2 Humble container

Use the Yahboom container with the robot's drivers and Cartographer installed. Free the
serial port by stopping the vendor desktop app if it already controls the robot. The
example below uses the SSH host alias `dogzilla` and container name `vigilant_mclean`.
Start the container if needed, then copy the Pi scripts from the checkout.

```bash
ssh dogzilla 'docker start vigilant_mclean'
tar -cf - slam robot | ssh dogzilla 'docker exec -i vigilant_mclean bash -c "mkdir -p /root/dogcast && tar -C /root/dogcast -xf -"'
```

Open three shells with `ssh -t dogzilla 'docker exec -it vigilant_mclean bash'`. In each,
source the container's existing Yahboom ROS overlay and set `export ROS_DOMAIN_ID=12`.
Start one command per shell, in this order.

```bash
ros2 launch bringup Navigation_bringup.launch.py
bash /root/dogcast/slam/run_cartographer.sh
python3 /root/dogcast/robot/cmd_vel_watchdog.py
```

Let Cartographer build the room map before sending goals. Keep the watchdog running
whenever Nav2 can drive. Its input is `/dogcast/cmd_vel_nav`, and the vendor base consumes
its output on `/cmd_vel`. Use a single Cartographer instance as the source of `/map`
and its transforms. If you map with teleop, stop teleop before enabling navigation.

### Linux navigation host

Put this checkout on the Linux host and run the following from the repo root. Match the
Pi's ROS domain and make sure ROS discovery works between the two machines.

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup python3-opencv python3-numpy
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=12
ros2 topic info /map --verbose
ros2 run tf2_ros tf2_echo map base_link
```

Confirm that the Pi's map publisher and robot transform are visible, then exit
`tf2_echo` with Ctrl+C. Start the integrated launch in preview mode.

```bash
ros2 launch nav2/dogzilla_nav2.launch.py
```

Wait for `Managed nodes are active` and `DogCast PREVIEW`. To verify Nav2 from another
sourced shell in the same ROS domain, run `ros2 lifecycle get /bt_navigator` and
`ros2 action info /navigate_to_pose`.

### Projector computer

Use a camera that can see the entire projection and the user's hand. Open an SSH tunnel
to the Linux host running the launch file, replacing `USER@NAV_HOST` with its SSH login.

```bash
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:18765:127.0.0.1:8765 USER@NAV_HOST
```

In a separate terminal, install the Python requirements as above if needed and run:

```bash
.venv/bin/python finger_cursor.py --navigation-url http://127.0.0.1:18765
```

Press **f** to fullscreen the projection. Once **Map: tracking** appears, point at a
known free point, wait for a pin, then give a **thumbs-up**. The app and navigation host
print the resulting map coordinates in metres. Check them against the same point in
RViz. By default the 400 × 300 view covers 20 × 15 m, with map origin at pixel (200, 150).
In preview mode confirming pins produces a receipt without sending a motion goal.
For the robot's camera, add the existing `--camera-url` option and keep its separate
video tunnel open.

### Enable movement

Close the projector app, stop the preview launch, then restart it with:

```bash
ros2 launch nav2/dogzilla_nav2.launch.py execute:=true
```

Reopen the projector app to join the new map session. Select one nearby point on clear
floor first. **Thumbs-up** sends the newly pinned points as one route. Watch for
**Queued**, **Moving**, and **Reached**. The next pin starts after Nav2 reaches the
current one. **Thumbs-down** clears the pins and requests cancellation. To verify the
stop path before longer routes, cancel a short route and wait for confirmation. If the
navigation launch is stopped, the Pi watchdog sends a zero velocity after the Nav2
command stream goes silent.

Closing the projector app requests cancellation. If the app or tunnel drops, the
navigation service requests cancellation after five seconds without contact. If the
map source changes or stops updating, the service ends the route and replaces its map
session. Reopen DogCast and select fresh pins after restarting the mapper. When
shutting down, close DogCast, stop the navigation launch, then stop the Pi watchdog,
Cartographer, and the drivers.
