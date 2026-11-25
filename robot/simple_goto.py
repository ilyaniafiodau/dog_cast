"""Stage B goal executor without SLAM: turn to face each goal (IMU), then walk for a time.

Listens for goal_link JSON datagrams (goal_link.py in the repository root), keeps a dead-reckoned
pose in the map frame from a known start pose, and answers with status messages.
Expect drift after a few metres; this exists to prove finger -> robot end to end.

Usage (on the Pi, Yahboom boot app stopped):
  python3 simple_goto.py --start 0 0 0            # x y yaw_deg of the robot in the map frame
  python3 simple_goto.py --dry-run                # anywhere, simulated robot
A "clear" message (thumbs-down) or Ctrl+C stops the robot at once.
"""
import argparse
import json
import math
import os
import socket
import time

from dog_driver import TURN_MIN, Dog, FakeDog

HERE = os.path.dirname(os.path.abspath(__file__))
TICK = 0.05  # s; idle poll period. While moving, the 50 ms IMU read paces the loop instead.
YAW_TOL = 5.0  # deg
SLOW_ZONE = 20.0  # deg; within this of the target, turn at the slowest speed (TURN_MIN)
BATTERY_MIN = 20  # percent; refuse to start below this (the dog lies down below ~9 %)
IMU_MAX_FAILS = 5  # consecutive failed yaw reads while moving -> stop (~0.25 s blind)
DEFAULT_CALIB = {"walk_step": 12, "walk_speed_mps": 0.12, "turn_speed": 40, "yaw_scale": 1.0}


def wrap(deg):
    return (deg + 180) % 360 - 180


class GoTo:
    def __init__(self, dog, sock, start, calib, yaw_sign, max_dist):
        self.dog, self.sock, self.calib = dog, sock, calib
        self.yaw_sign, self.max_dist = yaw_sign, max_dist
        self.x, self.y, start_yaw = start
        imu = None
        for _ in range(10):
            imu = dog.yaw_deg()
            if imu is not None:
                break
        if imu is None:
            raise SystemExit("IMU yaw unreadable: is the boot app still holding the serial port?")
        self.yaw_offset = start_yaw - yaw_sign * imu  # map yaw = offset + sign*imu
        self.yaw, self.imu_fails = wrap(start_yaw), 0  # map yaw, refreshed by read_imu()
        self.reply_to, self.last_seq = None, None
        self.goals, self.seq = [], None
        self.mode, self.until, self.target = "idle", 0.0, None
        self.turn_cmd = None  # last turn speed sent; the serial link only hears changes

    # --- messages ---------------------------------------------------------------
    def status(self, state, detail=""):
        print(f"status {state}: {detail}")
        if self.reply_to:
            msg = {"v": 1, "type": "status", "seq": self.seq, "state": state, "detail": detail}
            self.sock.sendto(json.dumps(msg).encode(), self.reply_to)

    def poll(self):
        while True:
            try:
                data, addr = self.sock.recvfrom(65536)
            except BlockingIOError:
                return
            try:
                msg = json.loads(data)
            except ValueError:
                continue
            if not isinstance(msg, dict) or msg.get("seq") == self.last_seq:
                continue  # garbage or a repeat
            self.last_seq, self.reply_to = msg.get("seq"), addr
            if msg.get("type") == "clear":
                self.abort("cleared")
            elif msg.get("type") == "goals" and msg.get("frame", "map") == "map":
                if self.mode != "idle":
                    self.abort("replaced by new goals")
                self.seq = msg["seq"]
                self.goals = [(float(g["x"]), float(g["y"])) for g in msg.get("goals", [])]
                self.status("accepted", f"{len(self.goals)} goal(s), from {self.pose_str()}")
                self.next_goal()

    # --- motion -----------------------------------------------------------------
    def read_imu(self):
        """Refresh self.yaw (map frame). False when the read failed; self.yaw keeps the last
        good value, which is fine for a tick or two but not for long."""
        imu = self.dog.yaw_deg()
        if imu is None:
            self.imu_fails += 1
            return False
        self.imu_fails = 0
        self.yaw = wrap(self.yaw_offset + self.yaw_sign * imu)
        return True

    def pose_str(self):
        return f"({self.x:.2f}, {self.y:.2f}, {self.yaw:.0f} deg)"

    def stop(self):
        self.dog.stop()
        self.mode, self.turn_cmd = "idle", None

    def abort(self, why):
        was_moving = self.mode != "idle"
        self.stop()
        self.goals = []
        if was_moving:
            self.status("aborted", f"{why}; now at {self.pose_str()}")

    def next_goal(self):
        if not self.goals:
            self.stop()
            self.status("arrived", f"at {self.pose_str()}")
            return
        gx, gy = self.goals[0]
        dist = math.hypot(gx - self.x, gy - self.y)
        if dist > self.max_dist:
            self.stop()
            self.goals = []
            self.status("aborted", f"goal ({gx:.2f}, {gy:.2f}) is {dist:.2f} m away "
                        f"> --max-dist {self.max_dist}")
            return
        self.target = math.degrees(math.atan2(gy - self.y, gx - self.x))
        self.mode, self.until = "turn", time.monotonic() + 20.0  # watchdog
        self.status("moving", f"to ({gx:.2f}, {gy:.2f}): turn to {self.target:.0f} deg, "
                    f"then walk {dist:.2f} m")

    def tick(self, dt):
        if self.mode == "idle":
            return
        self.read_imu()  # takes ~50 ms on the real robot
        now = time.monotonic()
        if self.imu_fails >= IMU_MAX_FAILS:
            self.abort(f"IMU not answering ({self.imu_fails} reads failed)")
            return
        if self.mode == "turn":
            err = wrap(self.target - self.yaw)
            if abs(err) <= YAW_TOL:
                self.dog.stop()
                self.turn_cmd = None
                gx, gy = self.goals[0]
                dist = math.hypot(gx - self.x, gy - self.y)
                self.mode, self.until = "walk", now + dist / self.calib["walk_speed_mps"]
                self.dog.forward(self.calib["walk_step"])
            elif now > self.until:
                self.abort(f"turn timed out, {err:.0f} deg off")
            else:
                # The library raises any turn below TURN_MIN to TURN_MIN, so "slow" = TURN_MIN.
                speed = TURN_MIN if abs(err) < SLOW_ZONE else self.calib["turn_speed"]
                cmd = math.copysign(speed, err)  # left raises map yaw
                if cmd != self.turn_cmd:
                    self.dog.turn(cmd)
                    self.turn_cmd = cmd
        elif self.mode == "walk":
            yaw = math.radians(self.yaw)  # integrate along the heading actually held
            v = self.calib["walk_speed_mps"]
            self.x += v * dt * math.cos(yaw)
            self.y += v * dt * math.sin(yaw)
            if now >= self.until:
                self.dog.stop()
                self.goals.pop(0)
                self.next_goal()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--start", type=float, nargs=3, default=(0.0, 0.0, 0.0),
                    metavar=("X", "Y", "YAW_DEG"), help="start pose in the map frame")
    ap.add_argument("--calib", default=os.path.join(HERE, "calib.json"))
    ap.add_argument("--max-dist", type=float, default=3.0, help="refuse goals farther (m)")
    ap.add_argument("--yaw-sign", type=int, choices=(1, -1),
                    help="-1 if read_yaw() grows clockwise (default: calib.json, else 1)")
    ap.add_argument("--serial", default="/dev/ttyAMA0")
    ap.add_argument("--dry-run", action="store_true", help="simulated robot")
    ap.add_argument("--fake-fail", type=float, default=0.0,
                    help="with --dry-run: fraction of IMU reads that fail")
    args = ap.parse_args()

    calib = dict(DEFAULT_CALIB)
    if os.path.exists(args.calib):
        with open(args.calib) as f:
            calib.update(json.load(f))
    else:
        print(f"no {args.calib}, using uncalibrated defaults {calib}; run calibrate.py")
    dog = (FakeDog(fail_rate=args.fake_fail) if args.dry_run
           else Dog(args.serial, yaw_scale=calib["yaw_scale"]))
    bat = dog.battery()
    print("battery:", f"{bat} %" if bat else "unknown (read failed)")
    if bat is not None and bat < BATTERY_MIN:
        raise SystemExit(f"Battery {bat} % < {BATTERY_MIN} %: charge first (Pi powers off "
                         "while charging).")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.port))
    sock.setblocking(False)
    yaw_sign = args.yaw_sign or calib.get("yaw_sign", 1)
    g = GoTo(dog, sock, args.start, calib, yaw_sign, args.max_dist)
    print(f"simple_goto on udp :{args.port}, start {g.pose_str()}, calib {calib}")
    last = time.monotonic()
    try:
        while True:
            g.poll()
            now = time.monotonic()
            g.tick(now - last)
            last = now
            if g.mode == "idle":
                time.sleep(TICK)
    except KeyboardInterrupt:
        pass
    finally:
        dog.stop()
        print("stopped at", g.pose_str())


if __name__ == "__main__":
    main()
