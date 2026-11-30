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
The blue box in the camera window is the active area mapped to the full camera view.
Tune `ACTIVE`, `DWELL_START_RADIUS`, `DWELL_END_RADIUS` and the One Euro filter params in `finger_cursor.py`.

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
ssh -N -L 127.0.0.1:8080:127.0.0.1:8080 USER@ROS_HOST
```

In a second Mac terminal, run DogCast with the stream URL. Replace `/usb_cam/image_raw` with the topic found above.

```bash
camera_url='http://127.0.0.1:8080/stream?topic=/usb_cam/image_raw&type=mjpeg&qos_profile=sensor_data'
.venv/bin/python finger_cursor.py --camera-url "$camera_url"
```

Use the **camera** window to frame the projection with all four markers visible from Dogzilla. Keep Dogzilla stationary while pointing.

## Gestures
| Gesture | Action |
|---|---|
| Index finger out | Move cursor |
| Hold your pointing fingertip steady on the map for 4 seconds | Pin one yellow goal. The yellow ring shows progress as the allowed drift from your starting position grows. Move beyond that tolerance or stop pointing to start a new hold. |
| Fist | Park the cursor and turn it grey |
| No recognized gesture | Hide the cursor |
| Thumbs down (four fingers curled) | Clear all pinned goals |
| Thumbs up | Confirm all pinned goals and turn them green |

Gesture logic lives in `gestures.py` (rule-based on landmarks, 3-frame debounce).
