# Finger Cursor Demo

Webcam → MediaPipe Hand Landmarker → index fingertip drives a cursor on a projected map.

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # once
# model: https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
.venv/bin/python finger_cursor.py
```

Options: `--camera N` choose device · `--list` show working cameras · `--map IMAGE` use a map image.
Keys: `q`/`Esc` quit · `f` fullscreen projection · `m` mirror · `n` next camera.
The blue box in the camera window is the active area mapped to the full camera view.
Tune `ACTIVE`, `DWELL_RADIUS` and the One Euro filter params in `finger_cursor.py`.

## Gestures
| Gesture | Action |
|---|---|
| Index finger out | Move cursor |
| Hold your pointing fingertip steady on the map for 5 seconds | Pin one goal. The yellow ring shows progress. Move to another spot or stop pointing to start a new hold. |
| Fist | Freeze cursor (clutch) |
| Four fingers extended with the thumb tucked into the palm | Clear all pinned goals |
| Thumbs up | Confirm the pinned goals |

Gesture logic lives in `gestures.py` (rule-based on landmarks, 3-frame debounce).
