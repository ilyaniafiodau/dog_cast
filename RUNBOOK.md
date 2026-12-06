# DogCast runbook: pointing → Nav2 on the live SLAM map → the dog walks

This runbook covers running and testing the whole pipeline, one terminal at a time. It works
without a projector. The laptop runs Ubuntu 22.04 with ROS 2 Humble. The robot is the
DOGZILLA, a Pi 5 running ROS 2 in the Docker container `vigilant_mclean`.

```
 Pi 5 (container vigilant_mclean, ROS_DOMAIN_ID=12)            Laptop (ROS_DOMAIN_ID=12)
 P1 bringup: /scan, /cmd_vel -> legs, TF       <-- Wi-Fi -->   L2 Nav2 -> /dogcast/cmd_vel_nav
 P2 Cartographer: /map, TF map->odom->base                     L3 goal_bridge.py  (UDP 5005 -> Nav2)
 P3 dogcast_pi_extras.sh:                                       L4 finger_screen.py (webcam, map on screen)
    lidar_map_publisher -> /dogcast/map_image_fixed            L1 SSH tunnel 18080 -> Pi 8080
    web_video_server (127.0.0.1:8080)                          L5 rviz2 + checks
    cmd_vel_watchdog: /dogcast/cmd_vel_nav -> /cmd_vel
```

## Projector or laptop screen?
| | `finger_cursor.py` (projector) | `finger_screen.py` (laptop screen) |
|---|---|---|
| Where the map appears | Projected, with four ArUco markers | A window on the laptop screen |
| Camera | Sees the projection and the hand (e.g. the dog's camera) | Laptop webcam facing the user |
| Fingertip → map | Homography from the markers: you touch the real spot | A box in the mirrored camera image spans the map, like an air mouse |
| Gestures, dwell, confirmation, sending | Same | Same code |
| Valid for pointing experiments | Yes | No: use it only to test the pipeline |

A laptop webcam cannot see the laptop's own screen. With it, `finger_cursor.py` shows
`Map: not found` and never pins. Use `finger_screen.py` instead.

## Controls
- **Point** with the index finger inside the blue box: moves the red cursor.
- **Hold still for 2 s**: pins a blue goal. The toast shows the goal in metres.
- **Thumbs-up**: confirms. The goals go to Nav2 one by one. The toasts show `accepted`, then
  `moving`, then `arrived`.
- **Thumbs-down**: clears the pins and cancels the navigation. The dog stops.
- **Fist**: freezes the cursor.
- **Keys** (in the `map` window): `q` quit, `f` fullscreen, `m` mirror.

**Emergency stop**, fastest first:
1. Thumbs-down.
2. Ctrl+C in L3 (the bridge cancels the goal).
3. Ctrl+C in L2 (Nav2 stops sending; the watchdog stops the dog within 0.5 s).
4. Publish a zero command: `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"`
5. Ctrl+C in P1.
6. Lift the dog.

**Manual driving** (for mapping): `ros2 run teleop_twist_keyboard teleop_twist_keyboard`.
- It publishes to `/cmd_vel` directly, and the base keeps the last command, so **always
  press `k` to stop**.
- Never drive with teleop while Nav2 is navigating.

## One-time setup

### Laptop
```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-msgs
cd dogcast-interface
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
```
Every laptop terminal that uses ROS needs:
```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=12
```
The robot's container sets 12. Check yours with `echo $ROS_DOMAIN_ID`.

### SSH to the Pi
Add `Host dogzilla` (HostName = the IP on the dog's OLED, User pi) to `~/.ssh/config`. Then
run `ssh-copy-id dogzilla` once.

### Copy the DogCast code into the container (after each code change)
```bash
# laptop, in dogcast-interface/
rsync -av --exclude .venv --exclude __pycache__ ./ dogzilla:~/dogcast/
# Pi (the container must be running: see "Every session" step 1). docker cp fails on this
# container (its /dev/myspeech mount), so stream a tar through docker exec instead:
ssh dogzilla 'docker exec vigilant_mclean mkdir -p /root/dogcast && tar -C ~/dogcast --exclude=.git --exclude=__pycache__ -cf - . | docker exec -i vigilant_mclean tar -C /root/dogcast -xf -'
```

## Every session

### 1. Pi: free the serial port and start the container
- Charge first. Plugging in the charger cuts the Pi's power, so run `sudo poweroff` before
  charging.
- The battery must be above 30 %.

```bash
ssh dogzilla
sh ~/DOGZILLA/app_dogzilla/kill_dogzilla.sh   # boot app (holds serial + camera)
pkill -f oled_dogzilla.py                     # OLED battery reader (holds serial)
sudo fuser -v /dev/ttyAMA0                    # expect nothing
docker start vigilant_mclean
```
Each Pi terminal below opens a shell in the container:
```bash
ssh dogzilla
docker exec -it vigilant_mclean bash
```

### 2. Terminals
| # | Where | Command |
|---|---|---|
| P1 | Pi | `ros2 launch bringup Navigation_bringup.launch.py` |
| P2 | Pi | `bash /root/dogcast/slam/run_cartographer.sh [MAP_NAME]` (phase 4) |
| P3 | Pi | `bash /root/dogcast/robot/dogcast_pi_extras.sh` |
| L1 | laptop | `ssh -N -L 127.0.0.1:18080:127.0.0.1:8080 dogzilla` |
| L2 | laptop | `ros2 launch nav2/dogzilla_nav2.launch.py` |
| L3 | laptop | `python3 goal_bridge.py` |
| L4 | laptop | `.venv/bin/python finger_screen.py --camera 0 --map-url 'http://127.0.0.1:18080/snapshot?topic=/dogcast/map_image_fixed' --send udp://127.0.0.1:5005` |
| L5 | laptop | `rviz2 -d nav2/dogcast.rviz`, plus checks |

Start them in this order: P1, P2, P3, then L1 to L5. Stop them in the reverse order.

### 3. Step by step: map a room, then point with a finger (worked on 2026-12-07)
This is the run that first walked the dog by finger pointing. It uses a saved map in
`finger_screen` (`--map-yaml`) while SLAM keeps running, so it needs no L1 tunnel.

**Every laptop terminal starts with these lines.** `~/.bashrc` sets `ROS_DOMAIN_ID=16`, so
this export is needed every time:
```bash
cd ~/Skoltech/dogcast/dogcast-interface
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=12
```
**Every Pi terminal** starts with `ssh dogzilla` and then `docker exec -it vigilant_mclean bash`,
after step 1 of "Every session".

**A. Build the map (P1, P2, L5, teleop)**
1. **P1:** `ros2 launch bringup Navigation_bringup.launch.py`. Wait until `/scan` appears.
2. **P2:** `bash /root/dogcast/slam/run_cartographer.sh lab2`. Keep the dog still while it
   starts. The way the dog faces now becomes the map's +x.
3. **L5:** `rviz2 -d nav2/dogcast.rviz`. The map and the scan show up even without Nav2.
4. **Teleop (laptop):**
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.25 -p turn:=0.8
   ```
   - `speed 0.25` walks the dog at about 0.2 m/s. The default would be its top speed.
   - Use `i` to walk, `j`/`l` to turn, and **`k` to stop**. Teleop bypasses the watchdog,
     and the base keeps doing the last command, so always press `k`.
   - Walk in short legs and stop before you turn. Cartographer has no odometry or IMU here,
     so a fast turn bends the map.
   - Finish where you started, so Cartographer can close the loop.
   - **Restart P2 if:** a wall shows up twice, or the map rotates.
5. **Save the map without stopping SLAM** (press `k` first), from the laptop:
   ```bash
   ssh dogzilla 'docker exec vigilant_mclean bash /root/dogcast/slam/save_map.sh lab2'
   ```
   Expect `[ok] saved; SLAM keeps running`.
6. **Copy it to the laptop** and point its `image:` at the local file:
   ```bash
   mkdir -p maps
   ssh dogzilla 'docker exec vigilant_mclean tar -C /root/dogcast/maps -cf - lab2.pgm lab2.yaml' | tar -C maps -xf -
   sed -i 's#^image: .*#image: lab2.pgm#' maps/lab2.yaml
   ```
7. **Close teleop** (Ctrl+C) before Nav2 starts. **Leave P2 running.** The saved map is only
   valid for this SLAM run: if P2 restarts, a new map frame starts, and you must map and save
   again.

**B. Walk by pointing (add P3, L2, L3, L4)**
| # | Where | Command |
|---|---|---|
| P3 | Pi | `bash /root/dogcast/robot/dogcast_pi_extras.sh` (the watchdog: without it the dog never moves) |
| L2 | laptop | `ros2 launch nav2/dogzilla_nav2.launch.py` (wait for `Managed nodes are active`) |
| L3 | laptop | `python3 goal_bridge.py` |
| L4 | laptop | `.venv/bin/python finger_screen.py --camera 0 --map-yaml maps/lab2.yaml --send udp://127.0.0.1:5005` (no ROS setup needed) |

1. Hold your index finger still in the frame for 2 s to drop a pin.
2. Give a thumbs-up to send it. The toast shows `accepted`, then `moving`, then `arrived`.
3. Give a thumbs-down to stop.

For the first goal, pin open floor 0.5 to 1 m from the dog. Watch `/plan` in rviz.

**Emergency stop:** thumbs-down → Ctrl+C in L3 → Ctrl+C in L2 → lift the dog.

If the dog lies down by itself, the battery is low: that is not a Nav2 fault.

**C. Shut down** in reverse order: L4, L3, L2, L5, then P3, P2 and P1.
- Ctrl+C in P2 (started with a name) saves the map again before it stops.
- Run `sudo poweroff` on the Pi before you plug in the charger.

## Test plan: do the phases in order and do not skip one

### Phase 0: laptop checks (no robot)
```bash
.venv/bin/python map_meta.py && .venv/bin/python projected_map.py && .venv/bin/python finger_screen.py --selfcheck
```
**Pass:** all three print `self-check ok`.

### Phase 1: `finger_screen` alone (no robot)
1. `.venv/bin/python finger_screen.py --map-yaml resources/test_map.yaml --send print`
   **Pass when:**
   - the cursor reaches every corner of the map while your finger stays in the blue box;
   - a 2 s hold pins a goal, and the toast shows metres. The room is about 6 × 4 m, with its
     corner at (−0.5 m, 0 m);
   - thumbs-up prints `send: {... "goals": [...]}`;
   - thumbs-down prints `send: {... "type": "clear"}`.
2. Run `python3 goal_listen.py` in a second terminal, then repeat with
   `--send udp://127.0.0.1:5005`. **Pass:** toasts `ROBOT: accepted` and `ROBOT: aborted`
   appear (fake replies).

If the cursor jitters, tune the One Euro filter in `finger_cursor.py`. If reaching the map's
edges is tiring, try a larger box, e.g. `--active 0.1 0.1 0.9 0.8`.

### Phase 2: Nav2 dry run (no robot, 5 terminals)
`nav2/fake_slam.py` stands in for Cartographer. It publishes the test map on `/map` and a
fixed robot pose.
1. `python3 nav2/fake_slam.py --pose 0.5 0.5 0`
2. `ros2 launch nav2/dogzilla_nav2.launch.py`. Wait for `Managed nodes are active`.
3. `python3 goal_bridge.py`
4. `.venv/bin/python finger_screen.py --map-yaml resources/test_map.yaml --send udp://127.0.0.1:5005`
5. `ros2 topic echo /dogcast/cmd_vel_nav` and `rviz2 -d nav2/dogcast.rviz`

Pin a goal in free space, then give a thumbs-up. **Pass when:**
- the toasts show `accepted` and then `moving`;
- rviz shows a path on `/plan`;
- velocity commands appear in terminal 5. The pose is fixed, so they never end;
- thumbs-down gives `aborted: cleared`, and the commands stop.

If the global costmap stays empty, check `ros2 topic info -v /map`; the QoS must be
compatible.

### Phase 3: robot connectivity (robot on the floor, not walking; P1 + L5)
On the laptop, run `ros2 topic list` and `ros2 topic hz /scan`.

**Pass:** `/scan` arrives at about 10 Hz over Wi-Fi.

If nothing shows up:
- check that `ROS_DOMAIN_ID` is 12 on both sides;
- check that the router allows multicast;
- try the laptop on the dog's own hotspot.

### Phase 4: SLAM (P1, P2, L5)
Ilya's Cartographer config is `/tmp/dogcast-slam-*/dogzilla.lua` in the container (a copy is
in `vendor/pi_snapshot_2026-12-06/cartographer/`). It sets `publish_to_tf = false`, because
Cartographer attached to `base_link` would clash with Yahboom's `base_footprint → base_link`.
Without that TF, Nav2 cannot locate the robot. `slam/dogzilla_nav2.lua` is the same config
with `published_frame = "base_footprint"` and TF on.

1. **Stop any other Cartographer** (for example one Ilya started). The script refuses to start
   while another one runs.
2. **Start it in P2.** Pass a name to save the map when you press Ctrl+C:
   ```bash
   bash /root/dogcast/slam/run_cartographer.sh lab1   # saves /root/dogcast/maps/lab1.{pbstream,pgm,yaml}
   ```
   To save a snapshot **without stopping SLAM** (needed for phases 5 to 8), from the laptop:
   ```bash
   ssh dogzilla 'docker exec vigilant_mclean bash /root/dogcast/slam/save_map.sh phase4'
   ```
   Copy it to the laptop (`maps/` is git-ignored) for `finger_screen.py --map-yaml maps/phase4.yaml`:
   ```bash
   mkdir -p maps; for f in phase4.pgm phase4.yaml phase4.pbstream; do
     ssh dogzilla "docker exec vigilant_mclean cat /root/dogcast/maps/$f" > maps/$f; done
   sed -i 's#^image: .*#image: phase4.pgm#' maps/phase4.yaml
   ```
3. **On the laptop, check the result:**
   ```bash
   ros2 run tf2_tools view_frames   # writes frames_*.pdf
   ros2 topic info -v /map           # QoS of /map
   ```
   **Pass when:**
   - the PDF shows `map → odom → base_footprint → base_link`, and `base_link` has one parent;
   - `/map` is RELIABLE and TRANSIENT_LOCAL (what `nav2/dogzilla_nav2.yaml` expects);
   - `/map` grows in rviz while you drive slowly with teleop (press `k` to stop).
4. **If the TF tree is different:**
   - If there is no `odom` frame, set `local_costmap.global_frame` and
     `behavior_server.global_frame` to `map` in `nav2/dogzilla_nav2.yaml`.
   - If rviz shows TF warnings about `base_link`, something else also publishes its parent.
     Check `ros2 run tf2_ros tf2_monitor`.

### Phase 5: watchdog (lift the dog so its legs are off the ground; P1 + P3)
1. On the laptop:
   ```bash
   timeout 2 ros2 topic pub -r 10 /dogcast/cmd_vel_nav geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
   ```
   **Pass:** the legs step while the command runs and stop within about 0.5 s after it
   ends. `watchdog.log` in P3's log folder shows `stop: no command`.
2. Repeat, and turn off the laptop's Wi-Fi mid-run. **Pass:** the legs stop.

Status (2026-12-07):
- Step 1 passed on 2026-12-06: the dog stopped 0.43 to 0.53 s after the last command.
- **Step 2 (Wi-Fi off) is still to do.** Run it before any test where the dog walks far or
  out of reach. Stop L2 first, so Nav2 does not publish on the same topic.

### Phase 6a: Nav2 with a simulated dog (no robot)
`nav2/fake_dog.py` walks like Yahboom's base: x 40 steps, the turn floor of 30 units, speeds
measured on this dog, a 0.3 s gait lag, turns about `base_link`, and a ray-cast `/scan`. Use it
to try Nav2 settings before the real dog. Run each line in its own terminal, with
`ROS_DOMAIN_ID=77` so nothing reaches the robot:
```bash
python3 nav2/fake_dog.py --map maps/phase4.yaml          # start pose 0 0 0 = where SLAM started
python3 robot/cmd_vel_watchdog.py                          # same relay as on the Pi
ros2 launch nav2/dogzilla_nav2.launch.py
python3 goal_bridge.py
.venv/bin/python finger_screen.py --map-yaml maps/phase4.yaml --send udp://127.0.0.1:5005
rviz2 -d nav2/dogcast.rviz
```
**Pass:** each goal ends `arrived`, and the dog in rviz walks without zigzagging.

Results on `maps/phase4.yaml`, 5 goals of 1 to 5 m (2026-12-06):

| Setting | Arrived | Left/right flips per goal | Walking with a turn |
|---|---|---|---|
| no turn deadband | 5/5 | 43 to 105 | 100 % |
| watchdog `--turn-deadband 0.2` (the default) | 5/5 | 0 to 3 | 8 to 15 % |
| same, dog 40 % slower and turning 25 % slower | 5/5 | 1 to 3 | 6 to 11 % |
| `--turn-deadband 0.4` | 2/5 | up to 138 (stuck) | 0 % |

### Phase 6: Nav2 on the real robot (open floor; P1 to P3, L2, L5)
In rviz, use **Nav2 Goal**:
1. a goal 0.5 m straight ahead;
2. a goal 1 m away that needs a turn.

**Pass:** the dog stops within 0.25 m of each goal, without spinning in place forever.

Tuning, in `nav2/dogzilla_nav2.yaml` (try a change in phase 6a first):
- **Weaves left and right while walking:** raise the watchdog's `--turn-deadband` a little
  (0.25 to 0.3; 0.4 was too much in the simulation). Restart P3 with
  `python3 /root/dogcast/robot/cmd_vel_watchdog.py --turn-deadband 0.25` in place of the script's copy.
- **Overshoots turns:** lower `desired_linear_vel`, or raise `rotate_to_heading_min_angle`.
- **Never settles on the heading:** raise `yaw_goal_tolerance`.
- **Stops short:** raise `min_approach_linear_velocity`, which must stay above 0.05.

### Phase 7: bridge with the robot (+ L3)
```bash
python3 -c "from goal_link import make_sink; s = make_sink('udp://127.0.0.1:5005'); s.send_goals([(0.5, 0.0)])"
```
Use a goal in front of the dog. **Pass when:**
- L3 logs `accepted`, then `moving`, then `arrived`, and the dog walks there;
- sending `s.clear()` mid-way stops the dog;
- Ctrl+C in L3 mid-way stops the dog.

### Phase 8: full pipeline (8 terminals)
Use `finger_screen` on the live map. Pin one goal and give a thumbs-up. The dog walks there,
and `ROBOT: arrived` appears.

Then try two pins, and a thumbs-down mid-way.

**Pass:** three clean runs in a row.

Status (2026-12-07):
- First real run, following "Every session → 3": on a partial map `lab2` (`--map-yaml`),
  finger pins walked the dog back and forth.
- Phases 6 and 7 were not run separately.
- Still to do:
  - three clean runs on a full map;
  - a thumbs-down mid-way;
  - the live map through L1 (`--map-url`).

### Phase 9: projector test with Ilya
- Ilya runs `finger_cursor.py --map-url ... --send udp://<laptop IP>:5005` on the Mac,
  unchanged.
- L2 and L3 keep running on this laptop, so the Mac needs no ROS.
- UDP port 5005 must be open on the laptop.

## Files
- `finger_screen.py`: pointing on the laptop screen (this runbook).
- `finger_cursor.py`: pointing at the projection (Ilya).
- `goal_bridge.py`: UDP goals → Nav2 `navigate_to_pose`, with status back. Runs on the laptop.
- `nav2/dogzilla_nav2.launch.py`, `nav2/dogzilla_nav2.yaml`: Nav2 without map_server.
- `nav2/fake_slam.py`: a stand-in for Cartographer in phase 2.
- `nav2/fake_dog.py`: a simulated dog that walks like Yahboom's base, for phase 6a.
- `nav2/dogcast.rviz`: rviz view from above on `map`: SLAM map, both costmaps, `/plan` (green),
  the path the controller follows (blue), footprint, `/scan` (red), TF, and the Nav2 panel. The
  **Nav2 Goal** tool sends a goal straight to Nav2 (phase 6). The RobotModel display is off; turn it
  on if the Pi publishes `/robot_description`.
- `robot/cmd_vel_watchdog.py`, `robot/dogcast_pi_extras.sh`: Pi side, in the container.
- `slam/dogzilla_nav2.lua`, `slam/run_cartographer.sh`: Cartographer with the TF Nav2 needs (P2).
- `slam/save_map.sh`: saves the map while SLAM keeps running.
- `lidar_map_publisher.py`: `/map` → a fixed-viewport image for the interfaces (Ilya).
