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
Once calibrated, the cursor and dwell ring use the same smoothed fingertip position on the projection. A five-frame median suppresses isolated jumps before the One Euro filter smooths smaller movements. Point close to the projection surface for accurate placement.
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
| Hold your pointing fingertip steady on the map for 1 second | Pin one blue goal. The blue ring shows progress as the allowed drift from your starting position grows. If you move away or stop pointing, return within the saved tolerance in 1 second to resume. The interruption adds no progress. You can also start a fresh hold at another spot. |
| Fist | Park the cursor and turn it grey |
| No recognized gesture | Hide the cursor |
| Thumbs down (four fingers curled) | Clear the pins. In navigation mode, cancel the route and return to the pose at confirmation. |
| Thumbs up | Confirm all pinned goals and turn them green |

Gesture logic lives in `gestures.py` (rule-based on landmarks, 3-frame debounce).

## Use the dog camera and navigate on a live map

Inside the Pi container, run the hardware drivers, LiDAR odometry and camera stream.
Start `python3 /root/launch_pi_navigation.py --live-map` with Humble SLAM Toolbox and Regulated Pure Pursuit installed.
This uses LiDAR to update the same occupancy grid that Nav2 plans on. Start
`python3 /root/dogzilla_navigation.py --execute` and forward the camera
and navigation ports to 18080 and 18765 on the Mac. Start the projector once with
`.venv/bin/python finger_cursor.py --dogzilla`. The app uses the dog's MJPEG camera
and refreshes the projected grid every two seconds. Robot position still updates
every half second. The dog silhouette marks the current position. If the pose feed
drops, a gray silhouette marks the last known position until tracking resumes.

The light green tint shows known floor connected to Dogzilla in Nav2's global costmap.
Choose pins in that area. Local clearance and changes in obstacles can still affect a route.

A thumbs-up sends the pins in placement order. Pins within 25 cm of the robot
are treated as reached. A thumbs-down clears the pins, cancels the active goal and
plans a return to the position and heading recorded at confirmation. Use the
terminal stop for holding the robot stationary.

```bash
ros2 service call /dogcast/stop std_srvs/srv/Trigger '{}'
# Once the route has canceled, clear the stop to allow new confirmations.
ros2 service call /dogcast/resume std_srvs/srv/Trigger '{}'
```

Run those commands in the Pi's sourced ROS container on domain 12. The launcher
routes Nav2's velocities through `dogcast_motion.py`. The bridge requires it to be
the sole publisher on `/cmd_vel`. Use the projector or the bridge terminal to check
route results. If the Mac stops checking in, the bridge stops the route.

## Navigate Dogzilla on a saved map

Use the same Pi setup with the hardware drivers, LiDAR odometry, camera and motion
relay. Supply a saved occupancy map YAML with its referenced image in the Pi
container. Give the launch the robot's actual starting X and Y in metres and yaw in
radians, or omit `--initial-pose` and initialize AMCL using **2D Pose Estimate** in RViz.

```bash
python3 /root/launch_pi_navigation.py /root/dogcast-maps/dogcast.yaml --initial-pose 0 0 0
python3 /root/dogzilla_navigation.py --execute  # separate terminal
```

Use `0 0 0` when the dog is at the map origin facing along positive X. Check that the
robot pose and scan line up with the saved map and that `/bt_navigator` is active.
Use the same tunnels and `finger_cursor.py --dogzilla` launch. For coordinate preview,
start the bridge without the `--execute` flag.

If you need to export a Cartographer map, run the following in a sourced ROS terminal
while mapping is still running. Check the active trajectory ID and use it in the
finish command. Change the example stem to a writable path on the Cartographer host.

```bash
ros2 service call /get_trajectory_states cartographer_ros_msgs/srv/GetTrajectoryStates '{}'
ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory '{trajectory_id: 0}'
ros2 service call /write_state cartographer_ros_msgs/srv/WriteState "{filename: '/tmp/dogcast.pbstream'}"
ros2 run cartographer_ros cartographer_pbstream_to_ros_map \
  -pbstream_filename=/tmp/dogcast.pbstream -map_filestem=/tmp/dogcast -resolution=0.05
```

Start a fresh navigation service and Mac session whenever you replace the underlying
map or reset its coordinate frame. Pin coordinates use the outer-edge convention in
`ProjectedMap`: `x = xmin + u × resolution` and `y = ymax − v × resolution`.
The service checks the whole batch against rendered cells with occupancy below 20% before queueing.
Nav2 evaluates footprint clearance and path feasibility.

For the vendor setup, see Yahboom's Pi 5
[mapping guide](https://github.com/YahboomTechnology/DOGZILLA/blob/main/14.Lidar%20course/Robot%20dog%20mapping.pdf)
and [navigation guide](https://github.com/YahboomTechnology/DOGZILLA/blob/main/14.Lidar%20course/Robot%20Dog%20Navigation.pdf).
The action interface is documented in the [Nav2 Humble API](https://api.nav2.org/actions/humble/navigatetopose.html).
