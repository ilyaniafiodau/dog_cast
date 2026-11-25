# Finger Cursor Demo

Webcam → MediaPipe Hand Landmarker → index fingertip drives a cursor on a projected map.

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # once
# model: https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
.venv/bin/python finger_cursor.py
```

By default the app projects `resources/DogCast-map-ArUco.png` with four larger ArUco markers generated around it for camera calibration.

Options: `--camera N` choose device · `--list` show working cameras · `--map IMAGE` choose a different map.

### Real maps and sending goals
```bash
.venv/bin/python finger_cursor.py --map-yaml mymap.yaml                          # goals in metres
.venv/bin/python finger_cursor.py --map-yaml mymap.yaml --send udp://PI_IP:5005  # to simple_goto
```
`--map-yaml` reads a map_server map (`mymap.yaml` + `mymap.pgm`, e.g. from Cartographer), projects it, and converts pins to metres in the map frame (`map_meta.py`). `--send` chooses where confirmed goals go: `print` (the default), `udp://HOST:PORT` (JSON, see `goal_link.py`), or `ros2` (`/goal_pose`). Thumbs-down also sends `clear`, which stops the robot. Status messages from the robot appear as toasts.
To test without the robot, run `python goal_listen.py`, then use `--send udp://127.0.0.1:5005`. The example map is `resources/test_map.yaml`. Run the self-checks with `python map_meta.py` and `python projected_map.py`.
Keys: `q`/`Esc` quit · `f` fullscreen projection · `m` mirror · `n` next camera.
The blue box in the camera window is the active area mapped to the full camera view.
Tune `ACTIVE`, `DWELL_START_RADIUS`, `DWELL_END_RADIUS` and the One Euro filter params in `finger_cursor.py`.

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
