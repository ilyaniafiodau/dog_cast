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

## Navigate Dogzilla to confirmed pins

The Mac runs the camera, projector and gesture UI. Run the navigation service on the
Linux host that can see the robot's ROS 2 Humble graph. Yahboom's Pi 5 instructions
use the Pi for drivers and a Linux VM with the vendor workspace for localization and
Nav2. A Pi/container with those packages and enough resources can fill both roles.
The Mac only needs its existing DogCast Python environment and SSH.

1. **Start the hardware drivers.** On the Pi 5, use the existing Humble container
   (your setup notes use `docker exec -it vigilant_mclean bash`), source its ROS
   environment and run:

   ```bash
   ros2 launch bringup Navigation_bringup.launch.py
   ```

2. **Prepare a matching saved map.** You need the Cartographer state
   (`.pbstream`) and its exported occupancy map (`.yaml` and referenced `.pgm`).
   If you already have this set, continue to step 3. To save your current mapping
   session, run the following in a sourced ROS terminal. Check the active trajectory
   ID and substitute it for 0 if necessary. Choose a new writable filename visible
   to the Cartographer process. Run the conversion where the saved file is available.

   ```bash
   ros2 service call /get_trajectory_states cartographer_ros_msgs/srv/GetTrajectoryStates '{}'
   ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory '{trajectory_id: 0}'
   ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
     "{filename: '/home/yahboom/yahboomcar_ws/maps/dogcast.pbstream'}"
   ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
     -pbstream_filename=/home/yahboom/yahboomcar_ws/maps/dogcast.pbstream \
     -map_filestem=/home/yahboom/yahboomcar_ws/maps/dogcast -resolution=0.05
   ```

   If mapping ran on the Pi, copy the three files to the navigation host, keep the
   YAML and PGM together, and use their actual paths below. Stop the mapping and
   occupancy grid nodes before starting saved-map navigation. Keep the drivers running.

3. **Start localization and Nav2.** On the navigation host, open two terminals.
   In each, run `source /opt/ros/humble/setup.bash` and
   `source ~/yahboomcar_ws/install/setup.bash`. Run one launch per terminal:

   ```bash
   ros2 launch yahboom_dog_cartographer localization_imu_odom.launch.py \
     load_state_filename:="$HOME/yahboomcar_ws/maps/dogcast.pbstream"
   ```

   ```bash
   ros2 launch yahboom_dog_navigation2 navigation2.launch.py use_sim_time:=False \
     map:="$HOME/yahboomcar_ws/maps/dogcast.yaml"
   ```

   In a third sourced terminal on that host, check the graph:

   ```bash
   ros2 topic info /map --verbose
   ros2 run tf2_ros tf2_echo map base_link
   # After transforms appear, press Ctrl-C to return to the shell.
   ros2 action list -t
   ros2 action info /navigate_to_pose
   ros2 lifecycle get /bt_navigator
   ```

   Look for the intended map publisher, a changing or stationary valid transform,
   an action server of type `nav2_msgs/action/NavigateToPose`, and an active navigator.
   If your graph uses a namespace, use its actual names in the checks and pass
   `--action /your_namespace/navigate_to_pose` to the service. In RViz confirm the
   robot pose and laser returns line up with the saved map. The map-only recipe in
   `slam_map.txt` disables Cartographer TF publication and is insufficient on its own.

4. **Preview the pin coordinates.** Copy the two ROS-side scripts from the Mac to
   the machine running Nav2. Replace `USER@NAV_HOST` with its SSH login. If the ROS
   environment is inside a container, copy or mount both files inside that container.

   ```bash
   scp dogzilla_navigation.py lidar_map_publisher.py USER@NAV_HOST:~/
   ```

   On that host, in its sourced ROS environment, start:

   ```bash
   python3 ~/dogzilla_navigation.py
   ```

   The service needs Python OpenCV and NumPy as well as the ROS packages above.
   It serves the fixed map and receives the confirmations on loopback. The default
   map subscription requests transient-local durability to receive a saved map
   immediately. For a continuously published volatile map, use `--volatile-map`.
   Use `--bounds XMIN YMIN XMAX YMAX` or `--resolution METERS_PER_PIXEL` here to
   change the viewport. The same service handles both projection and conversion.

5. **Connect from the Mac.** Keep this SSH session open. The SSH endpoint must
   reach the service at its loopback address. For a container, use host networking
   on Linux or tunnel to a shell in the same network namespace.

   ```bash
   ssh -o ExitOnForwardFailure=yes -N \
     -L 127.0.0.1:18765:127.0.0.1:8765 USER@NAV_HOST
   ```

   From the DogCast checkout in another Mac terminal:

   ```bash
   .venv/bin/python finger_cursor.py --navigation-url http://127.0.0.1:18765
   ```

   This uses the Mac webcam. For the dog camera, keep its existing port-18080 tunnel
   and web video server running and add
   `--camera-url 'http://127.0.0.1:18080/stream?topic=/usb_cam/image_raw&type=mjpeg&qos_profile=sensor_data'`.
   Navigation mode obtains its own map from the service. The demo PNG has no surveyed
   relationship to the robot’s map frame and supports visual pinning only.

6. **Check a known location.** While the camera sees the markers, dwell on known
   free floor for two seconds and give a thumbs-up. Both terminals print the ROS
   frame and coordinates in meters. Compare a recognizable point with RViz's
   Publish Point tool (`ros2 topic echo /clicked_point`). With the default bounds
   and resolution, the 400 × 300 map's center (200, 150) is (0, 0) m.
   Moving 20 map pixels right adds 1 m to X. Moving 20 pixels up adds 1 m to Y.
   Preview sends zero motion goals.

7. **Execute a route.** Quit the Mac UI, restart the ROS service with
   `python3 ~/dogzilla_navigation.py --execute`, and relaunch the same Mac command.
   A restart creates a new map session. Select one nearby free point first and
   confirm. Then try several. A thumbs-up queues only newly pinned locations in
   placement order. The service sends one stamped goal in the occupancy grid's frame
   at a time, with final yaw 0 (facing the map's positive X axis). It sends the next
   only after Nav2 reports success. A rejected, aborted or canceled goal ends the route.

   The Mac's green pins acknowledge a queued batch in live mode or a validated batch
   in preview. Read the service terminal for Nav2 acceptance, completion, or failure.
   If a route is busy, confirm the new blue pins again after it ends. If a receipt
   is lost, thumbs-up retries the same batch ID. Thumbs-down clears the displayed
   pins. Clearing pins, closing the UI or disconnecting SSH can leave a goal active.
   To cancel on a robot dedicated to this session, run the following in a sourced
   terminal. It requests cancellation of **all active goals on that action server**.
   Check the returned goals and the service terminal for cancellation (status 5).

   ```bash
   ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
   ```

Start a fresh navigation service and Mac session whenever you replace the underlying
map or reset its coordinate frame. Pin coordinates use the outer-edge convention in
`ProjectedMap`: `x = xmin + u × resolution` and `y = ymax − v × resolution`.
The service checks the whole batch against rendered cells with occupancy below 20% before queueing.
Nav2 evaluates footprint clearance and path feasibility.

The hardware and launch commands follow Yahboom's Pi 5
[mapping guide](https://github.com/YahboomTechnology/DOGZILLA/blob/main/14.Lidar%20course/Robot%20dog%20mapping.pdf)
and [navigation guide](https://github.com/YahboomTechnology/DOGZILLA/blob/main/14.Lidar%20course/Robot%20Dog%20Navigation.pdf).
The action interface is documented in the [Nav2 Humble API](https://api.nav2.org/actions/humble/navigatetopose.html).
