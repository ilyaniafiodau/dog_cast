# DogCast handoff for Claude Code

*As of 2026-11-25. Written so a fresh Claude Code session can start implementing without re-asking. Drop it in the repo root (or merge into CLAUDE.md).*

## 1. Project in one paragraph

DogCast is a Skoltech research project: a quadruped robot carries a pico projector, projects its own SLAM map on a wall or floor, and the user points at the map to send the robot there. Pointing gives *where*; a thumbs-up confirms. Research questions: grounding accuracy, usability vs tablet/voice, and shared understanding/trust (pilot study, 12–16 participants). Original concept targets a Unitree Go2-class robot; the lab's actual platform is a **Yahboom DOGZILLA S1/S2**.

## 2. Current state

| Item | Status |
| --- | --- |
| Finger interface (`dogcast-interface`, repo `github.com/ilyaniafiodau/dog_cast`) | Works on a laptop + webcam: MediaPipe hand landmarker, rule-based gestures, ArUco homography, 4 s dwell to pin goals, thumbs-up confirms (prints goals in map px) |
| Robot | Yahboom DOGZILLA, Raspberry Pi 5 + STM32, ROS 2 Humble in Docker. **S1 or S2 not confirmed** (S2 has lidar, needed for SLAM) |
| Projector | Bare pico projector module, heatsink, single USB-C port, label `SN:A1T011300032 MS:9302305624`. **Model unknown.** Probably power + video over USB-C DP Alt Mode. Not yet tested |
| Architecture | Drafted: https://claude.ai/artifact/VZU1LeJksbY16ucpWcLnmH |
| Robot code | `dogcast-robot/`: `simple_goto.py` (Stage B executor, UDP goals), `calibrate.py`, `dog_driver.py`. Tested only with `--dry-run`, not yet on the robot |

## 3. Existing interface code (`dogcast-interface/`)

- `finger_cursor.py` (375 lines): main loop. Camera thread, One Euro filter, dwell logic, draws camera window + projection window. Keys: `q`/Esc quit, `f` fullscreen projection, `m` mirror, `n` next camera. Options `--camera N`, `--list`, `--map IMAGE`. On thumbs-up it prints `goals (map px): [(u, v), ...]` — **this is the hook point for sending goals to the robot.**
- `gestures.py`: `classify(landmarks)` → `POINT | FIST | THUMBS_UP | THUMBS_DOWN | NONE`, 3-frame debounce.
- `projected_map.py`: `ProjectedMap` adds 4 ArUco markers (DICT_4X4_50) around the map image; `locate(frame)` gives a camera→map-image homography; `warp(H, pts)`. No lens undistortion yet (noted in code).
- `resources/DogCast-map-ArUco.png`: current static demo map.
- Deps: `opencv-python==5.1.0.95`, `mediapipe==1.2.3`, `numpy==2.2.6`; model `hand_landmarker.task`.

## 4. DOGZILLA control paths (verified from Yahboom docs + code)

1. **DOGZILLALib (Python, serial)** — on the Pi: `DOGZILLA(port="/dev/ttyAMA0")`, 115200 baud. Methods (ranges are what v2.0.7 really sends; the protocol limits are 25/18/100): `forward/back(step 0–20)`, `left/right(0–18)`, `turn`/`turnleft/turnright(30–70; non-zero below 30 is raised to 30)`, `stop()`, `move_x/move_y/turn`, `translation`, `attitude`, `action(id)`, `reset()`, `leg`, `motor`, `mark_time`, `pace`, `gait_type`, `imu(mode)` (self-stabilise), `perform`, `read_battery/roll/pitch/yaw/motor` (each read waits 50 ms; a failed read returns 0, not an error; the yaw unit is undocumented, so `calibrate.py` measures it). STM32 frame: `0x55 0x00 len type addr data checksum 0x00 0xAA`.
2. **TCP port 6000** — Yahboom's boot app `app_dogzilla.py` (Flask video on 6500). ASCII frames `$` + hex fields + `#` (spec: `APP_DOGZILLA Communication Protocol.xlsx`). Lets a laptop drive the robot without ROS.
3. **ROS 2 Humble** — on Pi5 inside Docker: `./run_humble.sh`, then `ros2 launch bringup Navigation_bringup.launch.py`. Verified in the source: it starts the MS200 lidar (`/scan`, frame `laser_frame`, `/dev/ttyAMA1`), `yahboom_dog_joint_state` (`/joint_states`, `imu/data_raw_self` from the STM32 IMU), `robot_state_publisher` (`base_footprint`, `base_link`, `imu_link`), `yahboom_base` (`/cmd_vel` → DOGZILLALib, ×40 linear, **no timeout**) and a `base_footprint→base_link` TF. It does not start the USB IMU node or any `odom` publisher. Motion via `/cmd_vel` (teleop_twist_keyboard works). `ROS_DOMAIN_ID=16`. Full notes: `vendor/yahboom/NOTES.md`.
   - Mapping (laptop/VM, `cartoros2` workspace): `ros2 launch yahboom_bringup Mapping_bring.launch.py` (`car_2d.lua` has `use_odometry = true`, but nothing publishes `/odom`: set it to false if mapping stalls). Save with `/finish_trajectory`, `/write_state`, then `cartographer_pbstream_to_ros_map` → `mymap.pgm` + `mymap.yaml` (0.05 m/px).
   - Localisation (`yahboomcar_ws`, folder `yahboom_dog_cartograph`): `ros2 launch yahboom_dog_cartographer localization_imu_odom.launch.py load_state_filename:=.../mymap.pbstream`. The launch file hard-codes `use_sim_time: True`; patch it for the real robot.
   - Navigation: `TURTLEBOT3_MODEL=burger ros2 launch yahboom_dog_navigation2 navigation2.launch.py use_sim_time:=False map:=.../mymap.yaml`. The environment variable is required (KeyError otherwise). The params are TurtleBot3 `burger.yaml` with the old `nav2_recoveries` names, so plan our own params file.
   - Goal bridge: `yahboom_nav2_send_goal` takes a `PoseStamped` on `/voice_command`, calls `navigate_to_pose`, and reports `SUCCEEDED`/`ABORTED`/`CANCELED` as a String on `/goal_status`.
   - No wheel odometry and no IMU in Cartographer (`use_imu_data = false`): localisation is lidar scan matching only. Start mapping with the dog at the origin.

**Gotchas:** stop the boot app before custom code (`sh ~/DOGZILLA/app_dogzilla/kill_dogzilla.sh`; permanent: comment out `~/.config/autostart/app.desktop`), otherwise serial and camera are busy. `/dev/ttyAMA0` is already shared by two bringup nodes (`yahboom_base`, `yahboom_dog_joint_state`). Never run `simple_goto.py` or another DOGZILLA client while the bringup runs. On the stock image, the systemd services `yahboom_oled` (reads the battery every ~3 s) and `yahboom_joystick` also open the port, and `kill_dogzilla.sh` does not stop them: `sudo systemctl stop yahboom_oled yahboom_joystick`, then check with `sudo fuser -v /dev/ttyAMA0`. Below ~9 % battery the dog lies down. Charging cuts the Pi's power. The step-by-step Pi procedure is in `dogcast-robot/README.md`. Pi USB current is limited. Default creds on Yahboom image are documented in their manual (not repeated here). Pi5 USB-C is power-only; video out is micro-HDMI.

## 5. Yahboom Drive files that matter

Already downloaded to `vendor/yahboom/` (outside git): `DOGZILLALib/` (zip + extracted `src/`), `app_dogzilla/` (boot app source, TCP 6000 server), `protocol/` (STM32 serial PDF, TCP 6000 xlsx), `manual_pdf/` (control-course PDFs from github.com/YahboomTechnology/DOGZILLA, which holds only manual PDFs, no code). The lab's Drive link (`1.System_File/For-Pi5_S1_S2-New`) holds only the 10.8 GB SD image.


Folder: `drive.google.com/drive/folders/13RYtBkce3EF5qFy8eSqtLbtFiruhWlqm`

- `2.Code/For_RPi5/Pi5docker code.rar` (120 MB): robot ROS 2 workspace. **Not unpacked yet — verify package/launch/topic names here first.**
- `4.VM File/For_RPi5/Uuntu22.04_Humble.rar` (10 GB) or `2.Code/For_RPi5/VM code.rar` (490 MB): laptop side.
- `2.Code/DOGZILLALib.zip`: serial lib.
- `5.OtherFile/Communication Protocol/`: STM32 serial + TCP 6000 specs.
- `6.3D_Model_File/DOGZILLA S2.STEP`: for the mount.
- `1.System_File/For-Pi5_S1_S2-New/DOGZLIIA-S1S220250624.zip`: system image, only for recovery.
- `3.Manual/NEW-DOGZILLA S1-S2-Manual.zip`: newest manual.

## 6. Target architecture

Robot = I/O, laptop = compute, joined by ROS 2 over Wi-Fi (`ROS_DOMAIN_ID=16`).

| Node | Runs on | New? | In | Out |
| --- | --- | --- | --- | --- |
| `dog_bringup` (Yahboom) | Pi5 docker | reused | `/cmd_vel` | `/scan`, `/imu`, `/joint_states`, TF |
| `projector_display` | Pi5 | new | `/dogcast/projection_image` | fullscreen HDMI |
| `camera_streamer` | Pi5 | new / `usb_cam` | – | `/dogcast/camera/image_raw/compressed` |
| `dogcast_base` (replaces `yahboom_base`; includes dog_mode) | Pi5 | new | `/cmd_vel` (0.5 s watchdog), `/dogcast/mode` | DOGZILLALib: walk/turn, stand-still + IMU stabilise. It must be the only `yahboom_base`-style serial writer |
| `finger_interface` (port of `finger_cursor.py`) | laptop | new | camera images | `/dogcast/pins`, `/goal_pose`, `/dogcast/mode` |
| `map_renderer` | laptop | new | `/map`, TF pose, `/plan`, `/dogcast/pins` | `/dogcast/projection_image` (+ the px→grid transform) |
| Cartographer | laptop | reused | `/scan`, `/imu` | `/map`, TF |
| Nav2 | laptop | reused | `/goal_pose` | `/cmd_vel`, `/plan` |

**Contract:** `geometry_msgs/PoseStamped` on `/goal_pose`, `frame_id: map`. Whatever executes it (fallback or Nav2) can change without touching the interface.

**Pixel → metres:** camera px → projected px (ArUco homography) → map grid cell (renderer's scale/rotation/offset) → metres: `x = origin_x + col*res`, `y = origin_y + (height - row)*res` from `map.yaml`. Simplest first version: project `mymap.pgm` unscaled/unrotated so step 2 is identity.

**Command flow:** approach & stand still → project map → track hand → dwell pins goal (yellow) → preview `/plan` → thumbs-up publishes goal / thumbs-down clears → leave stand-still, Nav2 drives, projector blanks → arrival status.

## 7. Implementation plan

- **Stage A — bench (no robot motion).** Projector on laptop; webcam beside it; run `finger_cursor.py` on wall/floor. Add `--map mymap.pgm --map-yaml mymap.yaml` and print goals in metres. Measure brightness, throw, accuracy.
- **Stage B — fallback executor (no SLAM).** Disable boot app. `simple_goto`: convert goal to heading + distance from a known start pose, drive with DOGZILLALib (or TCP 6000) by timed turn + walk. Proves finger → robot end to end. Expect drift after a few metres.
- **Stage C — mount.** Bracket from the STEP model; projector tilts up; camera beside it. Check weight, balance, heat, power (separate battery if needed). Pi5 micro-HDMI → USB-C (DP Alt Mode) active adapter for the projector.
- **Stage D — SLAM + Nav2** (needs S2 lidar). Map with Cartographer, wrap `finger_cursor.py` as ROS 2 node, publish `/goal_pose`, `map_renderer` draws `/map` + robot pose + pins + `/plan`.
- **Stage E — interaction polish.** Path preview before confirm, arrival message, radial menu (go / inspect / wait / return), speech later.
- **Stage F — pilot study.**

Suggested first coding tasks for Claude Code:
1. Add `.pgm` + `.yaml` loading and px→metre conversion to `finger_cursor.py` (pure Python, testable without the robot).
2. Write a small goal publisher: thumbs-up → JSON/UDP or ROS 2 `/goal_pose`, behind one function so the transport can change.
3. Write `simple_goto.py` on the Pi using DOGZILLALib.

## 8. Risks / open questions

- [ ] S1 or S2? (Stage D needs lidar)
- [ ] Projector model and accepted input; does it work from Pi5 via an adapter?
- [ ] Payload and balance with projector + camera on the robot
- [ ] Power draw vs robot battery / Pi USB limit
- [ ] Wi-Fi latency of the camera stream for hand tracking
- [ ] Camera choice: robot's built-in camera vs RGB-D beside the projector (touch detection)
- [x] Verify package names inside `Pi5docker code.rar` (and `VM code.rar`): see `vendor/yahboom/NOTES.md`
- [ ] The Pi image runs a newer DOGZILLALib than v2.0.7 (it has `read_imu_raw`): read its source on the Pi
- [ ] Nav2 turning deadband: any wz below ~0.75 becomes turn 30 (DOGZILLALib minimum × the ×40 scale)
