# dogcast-robot

Robot-side code for DogCast. Stage B: `simple_goto.py` executes goals from the finger interface without SLAM.

## Pipeline
`dogcast-interface/finger_cursor.py --map-yaml MAP.yaml --send udp://PI_IP:5005` → JSON goals in metres (map frame) → `simple_goto.py` on the Pi. For each goal, the robot turns until the IMU yaw faces it, then walks for `distance / walk_speed`. It sends `accepted / moving / arrived / aborted` back to the interface. The protocol is documented in `dogcast-interface/goal_link.py`.

## On the Pi: step by step
This summarises Yahboom's manual (`vendor/yahboom/manual_pdf/`: sections 01/2 safety, 05/1 SSH, 05/9 boot app, 05/10–11 network) together with what their code actually does. The default login, VNC and hotspot passwords are in manual 01/2 and are not repeated here.

1. **Charge first.**
   - Plugging in the charger cuts power to the Pi, so save your work before charging.
   - Below about 9 % the dog lies down and ignores commands.
   - `simple_goto` refuses to start below 20 %, and `calibrate.py` below 30 %.
2. **Join the same network.**
   - The factory image starts as a Wi-Fi hotspot, `DOGZILLA_WIFI`. Either connect the laptop to it, or switch the Pi to the lab router with `sudo nmcli --ask dev wifi connect <ssid>` (manual 05/11). On a router, the robot and laptop must be on the same LAN.
   - The OLED shows the Pi's IP address on its last line (`IPA`).
3. **Copy the code** from the laptop:
   ```bash
   rsync -av --exclude __pycache__ dogcast-robot/ <user>@PI_IP:~/dogcast-robot/
   ssh <user>@PI_IP
   ```
4. **Free the serial port `/dev/ttyAMA0`.** On the stock image, up to four programs may hold it:
   ```bash
   sh ~/DOGZILLA/app_dogzilla/kill_dogzilla.sh        # boot app (TCP 6000); restarts on next boot
   systemctl list-units 'yahboom*'                   # OLED / joystick services, if this image has them
   sudo systemctl stop yahboom_oled yahboom_joystick # each opens DOGZILLA(); OLED reads battery every ~3 s
   docker ps                                         # the ROS bringup must NOT be running (2 more serial users)
   sudo fuser -v /dev/ttyAMA0                         # expect: nothing listed
   ```
   - To disable the boot app permanently, comment out the `Exec=` line in `~/.config/autostart/app.desktop` (manual 05/9). Remove the comment to restore it.
   - `systemctl start` brings the services back.
5. **Check the library that is already installed.** Do NOT install our v2.0.7 copy over it. The Pi's version is newer, and Yahboom's ROS nodes rely on its `read_imu_raw`.
   ```bash
   python3 -c "import DOGZILLALib.DOGZILLALib as L; print(L.__file__, getattr(L, '__version__', '?')); \
     print([m for m in dir(L.DOGZILLA) if m.startswith(('read', '_DOGZILLA__'))])"
   ```
   If `_DOGZILLA__read` is missing, `dog_driver` falls back to `read_yaw()` and prints a warning.
6. **Calibrate** once per surface and battery state. You need open floor and a tape measure. This writes `calib.json` (yaw unit and sign, walking speed):
   ```bash
   cd ~/dogcast-robot && python3 calibrate.py --step 12 --seconds 5
   ```
7. **Run.**
   - Put tape on the floor at the start pose and point the dog along map +x (`yaw_deg` 0), or pass a different start pose:
     ```bash
     python3 simple_goto.py --start 0 0 0               # x y yaw_deg in the map frame
     ```
   - Then, on the laptop:
     ```bash
     python3 finger_cursor.py --map-yaml MAP.yaml --send udp://PI_IP:5005
     ```
   - Thumbs-down stops the dog. Ctrl+C on the Pi stops it too.
8. **Afterwards**, give the robot back to Yahboom's software: run `sudo systemctl start yahboom_oled`, or simply reboot.

## Without the robot
```bash
python3 simple_goto.py --dry-run                   # simulated IMU, prints the motor commands
python3 ../dogcast-interface/finger_cursor.py --map-yaml ../dogcast-interface/resources/test_map.yaml \
        --send udp://127.0.0.1:5005
```

## Safety
- Thumbs-down (a `clear` message) stops the robot within about 0.1 s. Each loop pass costs one 50 ms IMU read. Ctrl+C also stops it.
- Goals farther than `--max-dist` (3 m by default) are refused. Each turn times out after 20 s.
- If 5 IMU reads in a row fail (about 0.25 s), the robot stops and reports `aborted`. `simple_goto` refuses to start if the IMU cannot be read at all.
- For first runs, use a low `walk_step`, or lift the robot so its legs are off the ground.

## DOGZILLALib facts (from its 2.0.7 source; the Pi has a newer version, so re-check there)
- `forward(step)` is clamped to 0..20. HANDOFF previously said 25, which is the protocol limit, not what the library accepts.
- `turn` is clamped to ±70. Any non-zero speed below 30 becomes 30, so the slowest turn is 30. Positive is left.
- `read_yaw()` returns 0 on a failed read. Because of that, `dog_driver.Dog.yaw_deg()` does its own read and returns `None` on failure.
- Every read waits 50 ms for the STM32's answer.
- While `imu(1)` (self-stabilising) is on, the body attitude (`attitude()`) cannot be set (manual 07/05). This matters if we later want to tilt the body to aim the projector.
- The yaw unit is not documented anywhere, in the library, the protocol PDF or the "Reading data" tutorial. `calibrate.py` measures it and stores `yaw_scale`.

## Still to verify on the robot
- Run `calibrate.py`: yaw unit and sign, walking speed.
- How far the robot overshoots a turn at speed 30. If it lands outside ±5°, add a stop-early lead angle.
- Whether a read delay shorter than 50 ms still gets answers (`Dog(read_delay=...)`). A shorter delay would mean a faster loop and quicker stops.
