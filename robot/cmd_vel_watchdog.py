"""Relay Nav2's velocity commands to the dog, and stop the dog when they stop arriving.

Yahboom's base node (yahboom_base) keeps the last /cmd_vel with no timeout, so a dropped
Wi-Fi link or a crashed Nav2 on the laptop would leave the dog walking. Run this on the Pi,
in the ROS container next to the bringup. Nav2 publishes to /dogcast/cmd_vel_nav (see
nav2/dogzilla_nav2.launch.py). This node forwards each command to /cmd_vel, clamped to safe
speeds. When nothing arrives for --timeout seconds, it sends one zero Twist, which makes
yahboom_base call stop(). It also sends a zero when it exits.

Between Nav2 commands it publishes nothing, so a joystick or teleop can still drive the dog.

While the dog walks, turns below --turn-deadband (0.2 rad/s) are dropped. DOGZILLALib raises
any non-zero turn below 30 units to 30 (about 0.85 rad/s on this dog), so Nav2's small
steering corrections would make it zigzag. In nav2/fake_dog.py this cut the left/right
turn flips per goal from 43-105 to 0-3, with the same arrival times. Turns on the spot pass.

Usage: python3 cmd_vel_watchdog.py [--timeout 0.5] [--max-linear 0.3] [--max-angular 1.5]
                                   [--turn-deadband 0.2]
"""
import argparse
import math
import signal

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

CHECK_PERIOD = 0.05  # s


def clamp(v, limit):
    if not math.isfinite(v):
        return 0.0
    return max(-limit, min(limit, v))


class Watchdog(Node):
    def __init__(self, args):
        super().__init__("dogcast_cmd_vel_watchdog")
        self.timeout = args.timeout
        self.max_linear, self.max_angular = args.max_linear, args.max_angular
        self.turn_deadband = args.turn_deadband
        self.pub = self.create_publisher(Twist, args.output, 10)
        self.create_subscription(Twist, args.input, self.on_cmd, 10)
        self.create_timer(CHECK_PERIOD, self.check)
        self.last = None  # time of the last command while Nav2 is driving
        self.get_logger().info(f"{args.input} -> {args.output}, stop after {self.timeout} s silence")

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_cmd(self, msg):
        out = Twist()
        out.linear.x = clamp(msg.linear.x, self.max_linear)
        out.linear.y = clamp(msg.linear.y, self.max_linear)
        out.angular.z = clamp(msg.angular.z, self.max_angular)
        walking = abs(out.linear.x) >= 0.05 or abs(out.linear.y) >= 0.05
        if walking and abs(out.angular.z) < self.turn_deadband:
            out.angular.z = 0.0  # the base would turn this at ~0.85 rad/s: walk straight instead
        self.pub.publish(out)
        if self.last is None:
            self.get_logger().info("commands arriving")
        self.last = self.now()

    def check(self):
        if self.last is not None and self.now() - self.last > self.timeout:
            self.stop("no command for %.1f s" % (self.now() - self.last))

    def stop(self, why):
        self.pub.publish(Twist())
        self.last = None
        self.get_logger().warning(f"stop: {why}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--input", default="/dogcast/cmd_vel_nav", help="Nav2's command topic")
    ap.add_argument("--output", default="/cmd_vel", help="the base's command topic")
    ap.add_argument("--timeout", type=float, default=0.5, help="seconds of silence before stop")
    ap.add_argument("--max-linear", type=float, default=0.3, help="m/s limit for x and y")
    ap.add_argument("--max-angular", type=float, default=1.5, help="rad/s limit for z")
    ap.add_argument("--turn-deadband", type=float, default=0.2,
                    help="while walking, drop |wz| below this (rad/s); 0 = off")
    args = ap.parse_args()
    for name in ("timeout", "max_linear", "max_angular"):
        value = getattr(args, name)
        if not (math.isfinite(value) and value > 0):
            ap.error(f"--{name.replace('_', '-')} must be positive")
    if not (math.isfinite(args.turn_deadband) and args.turn_deadband >= 0):
        ap.error("--turn-deadband must be zero or positive")
    # Handle Ctrl+C here, so the context is still up to send the final stop. Install the
    # handlers explicitly: a script that starts us in the background leaves SIGINT ignored,
    # and docker stop or kill sends SIGTERM.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Watchdog(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop("watchdog exiting")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
