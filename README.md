# Finger Cursor Demo

Webcam → MediaPipe Hand Landmarker → index fingertip drives a cursor on a canvas.

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # once
# model: https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task
.venv/bin/python finger_cursor.py
```

Options: `--camera N` choose device · `--list` show working cameras.
Keys: `q`/`Esc` quit · `f` fullscreen canvas · `m` mirror · `c` facecam on/off · `n` next camera.
The blue box in the camera window is the active area mapped to the full canvas.
Tune `ACTIVE`, `PIP_W` (facecam size) and the One Euro filter params in `finger_cursor.py`.

## Gestures
| Gesture | Action |
|---|---|
| Index finger out | Move cursor |
| Pinch (thumb + index) | Click: press a button (GO / INSPECT / WAIT / RETURN) or pin a goal on the canvas |
| Fist | Freeze cursor (clutch) |
| Open palm | STOP: clear goals and action |
| Thumbs up | CONFIRM the selected action + pinned goals |

Gesture logic lives in `gestures.py` (rule-based on landmarks, 3-frame debounce).
