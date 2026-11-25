"""The few robot calls simple_goto needs, on the real DOGZILLA or a simulated one.

Real robot: Yahboom DOGZILLALib 2.0.7 over the STM32 serial port (stop the Yahboom boot app
first; only one process may own /dev/ttyAMA0). Facts from its source
(DOGZILLALib.py in Yahboom's package, not included in this repository):
- forward(step) is clamped to 0..20 (VX_LIMIT is 25, but move_x clamps at 20).
- turn(step) is clamped to +-70, and any non-zero |step| below 30 is raised to 30,
  so a turn slower than 30 does not exist. Positive = left (right-hand rule about z up).
- read_yaw() returns 0 when the read fails, which is indistinguishable from a real 0 deg.
  Dog.yaw_deg() therefore does its own read and returns None on failure.
- Every read waits 50 ms for the STM32's answer.
- Below about 9 % battery the dog lies down and ignores commands (manual, battery safety).
- The yaw unit is not documented. It is assumed to be degrees; calibrate.py measures it and
  stores yaw_scale (1.0 for degrees, 57.3 if it turns out to be radians).
"""
import random
import time

WALK_MAX = 20
TURN_MIN, TURN_MAX = 30, 70
YAW_ADDR = 0x64  # STM32 register: yaw angle, 4-byte float


def clamp_walk(step):
    return max(0, min(WALK_MAX, int(step)))


def clamp_turn(speed):
    """What the library actually sends for turn(speed): 0, or +-30..70."""
    if speed == 0:
        return 0
    mag = max(TURN_MIN, min(TURN_MAX, abs(int(speed))))
    return mag if speed > 0 else -mag


class Dog:
    def __init__(self, port="/dev/ttyAMA0", yaw_scale=1.0, read_delay=0.05):
        from DOGZILLALib import DOGZILLA  # only on the Pi
        from DOGZILLALib.DOGZILLALib import Byte2Float
        self.d, self._b2f = DOGZILLA(port=port), Byte2Float
        self.yaw_scale, self.read_delay = yaw_scale, read_delay

    def turn(self, speed):
        """Turn in place; speed > 0 is left (counter-clockwise)."""
        self.d.turn(clamp_turn(speed))

    def forward(self, step):
        self.d.forward(clamp_walk(step))

    def stop(self):
        self.d.stop()

    def battery(self):
        """Battery percent, or None if unknown (read_battery() gives 0 on a failed read)."""
        b = int(self.d.read_battery())
        return b or None

    def yaw_deg(self):
        """IMU yaw in degrees, or None if the STM32 did not answer."""
        if not hasattr(self.d, "_DOGZILLA__read"):
            # A DOGZILLALib newer than 2.0.7 (the Pi has one) may lack the private helpers.
            # Fall back to read_yaw(); exactly 0.0 is then treated as a failed read.
            if not getattr(self, "_warned", False):
                print("warning: DOGZILLALib internals differ from 2.0.7; using read_yaw()")
                self._warned = True
            y = float(self.d.read_yaw())
            return None if y == 0.0 else y * self.yaw_scale
        # Same request as DOGZILLA.read_yaw(), but a failed unpack is reported, not 0.
        self.d._DOGZILLA__read(YAW_ADDR, 4)
        time.sleep(self.read_delay)
        if not self.d._DOGZILLA__unpack():
            return None
        return self._b2f(self.d.rx_data) * self.yaw_scale


class FakeDog:
    """Simulates the IMU for --dry-run with the library's clamping, its 50 ms read
    and, optionally, failed reads. Yaw rate: deg_per_unit * speed degrees per second."""

    def __init__(self, deg_per_unit=1.0, fail_rate=0.0, read_delay=0.05, verbose=True):
        self.k, self.fail_rate, self.read_delay = deg_per_unit, fail_rate, read_delay
        self.verbose = verbose
        self.yaw, self.rate, self.t = 0.0, 0.0, time.monotonic()

    def _advance(self):
        now = time.monotonic()
        self.yaw += self.rate * (now - self.t)
        self.t = now

    def _log(self, *a):
        if self.verbose:
            print("  [fake dog]", *a)

    def turn(self, speed):
        self._advance()
        speed = clamp_turn(speed)
        self.rate = self.k * speed
        self._log(f"turn {speed:+d}")

    def forward(self, step):
        self._advance()
        self.rate = 0.0
        self._log(f"forward {clamp_walk(step)}")

    def stop(self):
        self._advance()
        self.rate = 0.0
        self._log("stop")

    def battery(self):
        return 100

    def yaw_deg(self):
        time.sleep(self.read_delay)
        self._advance()
        if random.random() < self.fail_rate:
            return None
        return (self.yaw + 180) % 360 - 180
