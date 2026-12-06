"""A simulated DOGZILLA for tuning Nav2 without the robot (RUNBOOK.md, phase 6 prep).

Like nav2/fake_slam.py it publishes a map_server map on /map and the TF chain
map -> odom -> base_footprint -> base_link, but the robot moves: it listens on /cmd_vel
(what robot/cmd_vel_watchdog.py forwards to) and walks like Yahboom's base would:

- yahboom_base/base.py: if |vx|, |vy| and |wz| are all below 0.05 it calls stop(); otherwise
  it sends move('x', vx*40), move('y', vy*40) and turn(wz*40).
- DOGZILLALib: x steps are clamped to +-20, y to +-18, turn to +-70, and any non-zero turn
  below 30 is raised to 30.
- Measured on this dog (vendor/robot_pi/home): x step 10 walked about 0.2 m/s, so
  --walk-scale 0.85 m/s per (step/40); turn 35 for 1.5 s turned about 85 deg, so
  --turn-scale 1.63 deg/s per turn unit (turn 30 = about 0.85 rad/s).
- The gait responds with a lag (--lag, first order).
- It turns about base_link, the middle of the body (the lidar, IMU and camera sit around it),
  not base_footprint, which Yahboom's TF puts 11.5 cm behind it.

It also publishes /scan, ray-cast in the map from base_link, so the costmaps see obstacles.
It writes the trajectory to --log (CSV) for analysis.

Usage: python3 nav2/fake_dog.py --map maps/phase4.yaml [--pose X Y YAW_DEG]
"""
import argparse
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
from fake_slam import occupancy, transform  # noqa: E402
from map_meta import load_map_yaml  # noqa: E402

BASE_LINK = (0.1154, 0.0, 0.047)  # base_footprint -> base_link (Yahboom's tf_publisher)
LASER_Z = 0.18                    # base_link -> laser_frame


def base_steps(vx, vy, wz):
    """What yahboom_base + DOGZILLALib send for one Twist: (x, y, turn) steps, or None for stop()."""
    if abs(vx) < 0.05 and abs(vy) < 0.05 and abs(wz) < 0.05:
        return None
    x = max(-20.0, min(20.0, vx * 40))
    y = max(-18.0, min(18.0, vy * 40))
    t = max(-70.0, min(70.0, wz * 40))
    if 0 < t < 30:
        t = 30.0
    elif -30 < t < 0:
        t = -30.0
    return x, y, t


class FakeDog:
    def __init__(self, node, args, meta, cells):
        self.node, self.args, self.meta = node, args, meta
        self.x, self.y, self.yaw = args.pose[0], args.pose[1], math.radians(args.pose[2])
        self.target = (0.0, 0.0, 0.0)  # steady-state body velocity from the last command
        self.v = np.zeros(3)
        self.occ = np.flipud(cells) >= 50  # row 0 at the top again, for ray casting
        self.tf = TransformBroadcaster(node)
        self.scan_pub = node.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        node.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.last = time.monotonic()
        self.log = open(args.log, "w") if args.log else None
        if self.log:
            self.log.write("t,x,y,yaw,cmd_vx,cmd_wz,steps_x,steps_turn\n")
        self.cmd = (0.0, 0.0, None)
        node.create_timer(0.02, self.step)
        node.create_timer(0.1, self.publish_scan)

    def on_cmd(self, msg):
        steps = base_steps(msg.linear.x, msg.linear.y, msg.angular.z)
        self.cmd = (msg.linear.x, msg.angular.z, steps)
        if steps is None:
            self.target = (0.0, 0.0, 0.0)
        else:
            x, y, t = steps
            s = self.args.walk_scale
            self.target = (x / 40 * s, y / 40 * s, math.radians(t * self.args.turn_scale))

    def step(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        a = 1.0 - math.exp(-dt / self.args.lag)
        self.v += a * (np.array(self.target) - self.v)
        vx, vy, wz = self.v
        # Integrate base_link (the turning centre), then place base_footprint behind it.
        off = BASE_LINK[0]
        bx, by = self.x + off * math.cos(self.yaw), self.y + off * math.sin(self.yaw)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        bx += (vx * c - vy * s) * dt
        by += (vx * s + vy * c) * dt
        self.yaw = math.atan2(math.sin(self.yaw + wz * dt), math.cos(self.yaw + wz * dt))
        self.x, self.y = bx - off * math.cos(self.yaw), by - off * math.sin(self.yaw)
        stamp = self.node.get_clock().now().to_msg()
        self.tf.sendTransform(transform(stamp, "odom", "base_footprint", self.x, self.y, yaw=self.yaw))
        if self.log:
            cvx, cwz, st = self.cmd
            sx, stn = (st[0], st[2]) if st else (0, 0)
            self.log.write(f"{now:.3f},{self.x:.4f},{self.y:.4f},{self.yaw:.4f},{cvx:.3f},{cwz:.3f},{sx:.1f},{stn:.1f}\n")

    def publish_scan(self):
        m, n = self.meta, 360
        ox = self.x + BASE_LINK[0] * math.cos(self.yaw)
        oy = self.y + BASE_LINK[0] * math.sin(self.yaw)
        angles = self.yaw + np.linspace(-math.pi, math.pi, n, endpoint=False)
        r = np.arange(0.05, 8.0, m.resolution / 2)
        px = ((ox + np.outer(np.cos(angles), r) - m.origin_x) / m.resolution).astype(int)
        py = (m.height - 1 - (oy + np.outer(np.sin(angles), r) - m.origin_y) / m.resolution).astype(int)
        inside = (px >= 0) & (px < m.width) & (py >= 0) & (py < m.height)
        hit = np.zeros_like(inside)
        hit[inside] = self.occ[py[inside], px[inside]]
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
        ranges = np.where(first >= 0, r[np.maximum(first, 0)], np.inf).astype(np.float32)
        msg = LaserScan()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "laser_frame"
        msg.angle_min, msg.angle_max = -math.pi, math.pi - 2 * math.pi / n
        msg.angle_increment = 2 * math.pi / n
        msg.range_min, msg.range_max = 0.05, 8.0
        msg.scan_time = 0.1
        msg.ranges = ranges.tolist()
        self.scan_pub.publish(msg)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--map", default=os.path.join(os.path.dirname(HERE), "resources", "test_map.yaml"))
    ap.add_argument("--pose", type=float, nargs=3, default=(0.0, 0.0, 0.0),
                    metavar=("X", "Y", "YAW_DEG"), help="start pose in the map (default 0 0 0)")
    ap.add_argument("--walk-scale", type=float, default=0.85, help="m/s per (x step / 40)")
    ap.add_argument("--turn-scale", type=float, default=1.63, help="deg/s per turn unit")
    ap.add_argument("--lag", type=float, default=0.3, help="gait response time constant, s")
    ap.add_argument("--log", help="write the trajectory to this CSV")
    args = ap.parse_args()
    meta = load_map_yaml(args.map)
    cells = occupancy(meta)

    rclpy.init()
    node = rclpy.create_node("dogcast_fake_dog")
    pub = node.create_publisher(OccupancyGrid, "/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = meta.resolution
    grid.info.width, grid.info.height = meta.width, meta.height
    grid.info.origin.position.x, grid.info.origin.position.y = meta.origin_x, meta.origin_y
    grid.info.origin.orientation.w = 1.0
    grid.data = cells.ravel().tolist()

    stamp = node.get_clock().now().to_msg()
    StaticTransformBroadcaster(node).sendTransform([
        transform(stamp, "map", "odom"),
        transform(stamp, "base_footprint", "base_link", *BASE_LINK),
        transform(stamp, "base_link", "laser_frame", 0.0, 0.0, LASER_Z),
    ])
    dog = FakeDog(node, args, meta, cells)

    def publish_map():
        grid.header.stamp = node.get_clock().now().to_msg()
        pub.publish(grid)

    publish_map()
    node.create_timer(1.0, publish_map)
    node.get_logger().info(f"fake dog on {args.map} at {args.pose}; listening on /cmd_vel")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if dog.log:
            dog.log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
