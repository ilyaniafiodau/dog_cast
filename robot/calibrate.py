"""Measure the DOGZILLA's IMU yaw unit and sign and its walking speed; writes calib.json.

Mark the start with tape, run, answer the prompts:
  python3 calibrate.py --step 12 --seconds 5 [--turn-speed 40]
"""
import argparse
import json
import math
import os
import time

from dog_driver import WALK_MAX, Dog, clamp_turn

HERE = os.path.dirname(os.path.abspath(__file__))


def read_yaw(dog, tries=10):
    for _ in range(tries):
        y = dog.yaw_deg()
        if y is not None:
            return y
    raise SystemExit("IMU yaw unreadable: is the boot app still holding the serial port?")


ap = argparse.ArgumentParser()
ap.add_argument("--step", type=int, default=12, help=f"forward step, 1..{WALK_MAX}")
ap.add_argument("--seconds", type=float, default=5.0)
ap.add_argument("--turn-speed", type=int, default=40, help="30..70 (the library's range)")
ap.add_argument("--serial", default="/dev/ttyAMA0")
ap.add_argument("--out", default=os.path.join(HERE, "calib.json"))
args = ap.parse_args()
if not 1 <= args.step <= WALK_MAX:
    raise SystemExit(f"--step must be 1..{WALK_MAX} (DOGZILLALib clamps forward() at 20)")

dog = Dog(args.serial, yaw_scale=1.0)  # raw IMU units here
bat = dog.battery()
print("battery:", f"{bat} %" if bat else "unknown (read failed)")
if bat is not None and bat < 30:
    raise SystemExit("Charge first: a low battery makes the walking speed lower than usual.")
try:
    input("Yaw check: the dog will turn LEFT for 2 s. Watch how far it turns. Enter... ")
    y0 = read_yaw(dog)
    dog.turn(clamp_turn(args.turn_speed))
    time.sleep(2.0)
    dog.stop()
    time.sleep(0.8)  # let it settle
    raw = read_yaw(dog) - y0
    est = float(input(f"IMU yaw changed by {raw:+.3f} raw units. Roughly how many DEGREES "
                      "did the dog turn (e.g. 90)? "))
    # Read the change as degrees and as radians (each wrapped to half a turn) and keep the
    # reading closer to the estimate. A turn of more than 180 deg cannot be told apart.
    as_deg = (raw + 180) % 360 - 180
    as_rad = math.degrees((raw + math.pi) % (2 * math.pi) - math.pi)
    if abs(as_deg) < 0.5 and abs(as_rad) < 0.5:
        raise SystemExit("The IMU yaw did not change: check the robot and the serial port.")
    if abs(abs(as_deg) - abs(est)) <= abs(abs(as_rad) - abs(est)):
        yaw_scale, turned = 1.0, as_deg
    else:
        yaw_scale, turned = round(math.degrees(1), 4), as_rad
    yaw_sign = 1 if turned > 0 else -1
    print(f"-> yaw unit: {'degrees' if yaw_scale == 1.0 else 'radians'}, "
          f"yaw_scale {yaw_scale}, yaw_sign {yaw_sign}")

    input(f"Walk check: forward step {args.step} for {args.seconds} s. Clear the space, "
          "Enter to start... ")
    dog.forward(args.step)
    time.sleep(args.seconds)
    dog.stop()
    dist = float(input("Distance walked (m): "))
finally:
    dog.stop()

calib = {"walk_step": args.step, "walk_speed_mps": round(dist / args.seconds, 4),
         "turn_speed": clamp_turn(args.turn_speed), "yaw_scale": yaw_scale,
         "yaw_sign": yaw_sign}
with open(args.out, "w") as f:
    json.dump(calib, f, indent=2)
print("wrote", args.out, calib)
