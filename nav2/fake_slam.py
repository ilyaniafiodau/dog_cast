"""Stand in for Cartographer when testing Nav2 without the robot (RUNBOOK.md, phase 2).

Publishes a map_server map (yaml + pgm) on /map once a second as transient local, like
Cartographer's occupancy grid node, and the TF chain the robot would have:
map -> odom (identity), odom -> base_footprint (--pose), and base_footprint -> base_link
(the offset of Yahboom's tf_publisher). The robot never moves, so Nav2 plans a path and
sends velocity commands that change nothing.

Usage: python3 nav2/fake_slam.py [--map resources/test_map.yaml] [--pose X Y YAW_DEG]
"""
import argparse
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import StaticTransformBroadcaster

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from map_meta import load_map_yaml  # noqa: E402

import cv2  # noqa: E402  (after map_meta, which needs it too)


def occupancy(meta):
    """map_server's trinary interpretation: 100 occupied, 0 free, -1 unknown; row 0 at the
    bottom of the image, as OccupancyGrid wants."""
    img = cv2.imread(meta.image_path, cv2.IMREAD_GRAYSCALE)
    p = img.astype(np.float32) / 255.0
    if not meta.negate:
        p = 1.0 - p
    cells = np.full(img.shape, -1, np.int8)
    cells[p > meta.occupied_thresh] = 100
    cells[p < meta.free_thresh] = 0
    return np.flipud(cells)


def transform(stamp, parent, child, x=0.0, y=0.0, z=0.0, yaw=0.0):
    t = TransformStamped()
    t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
    t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return t


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--map", default=os.path.join(os.path.dirname(HERE), "resources", "test_map.yaml"))
    ap.add_argument("--pose", type=float, nargs=3, default=(0.5, 0.5, 0.0),
                    metavar=("X", "Y", "YAW_DEG"), help="robot pose in the map (default 0.5 0.5 0)")
    args = ap.parse_args()
    meta = load_map_yaml(args.map)
    cells = occupancy(meta)

    rclpy.init()
    node = rclpy.create_node("dogcast_fake_slam")
    pub = node.create_publisher(OccupancyGrid, "/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.resolution = meta.resolution
    grid.info.width, grid.info.height = meta.width, meta.height
    grid.info.origin.position.x, grid.info.origin.position.y = meta.origin_x, meta.origin_y
    grid.info.origin.orientation.z = math.sin(meta.origin_yaw / 2)
    grid.info.origin.orientation.w = math.cos(meta.origin_yaw / 2)
    grid.data = cells.ravel().tolist()

    stamp = node.get_clock().now().to_msg()
    x, y, yaw_deg = args.pose
    tf = StaticTransformBroadcaster(node)
    tf.sendTransform([
        transform(stamp, "map", "odom"),
        transform(stamp, "odom", "base_footprint", x, y, yaw=math.radians(yaw_deg)),
        transform(stamp, "base_footprint", "base_link", 0.1154, 0.0, 0.047),
    ])

    def publish():
        grid.header.stamp = node.get_clock().now().to_msg()
        pub.publish(grid)

    node.create_timer(1.0, publish)
    node.get_logger().info(f"/map from {args.map} ({meta.width}x{meta.height}), robot at {x} {y} {yaw_deg} deg")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
