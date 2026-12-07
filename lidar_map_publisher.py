"""Publish the ROS occupancy grid in a fixed world-aligned viewport for DogCast."""
import argparse
import math

import cv2
import numpy as np


DEFAULT_BOUNDS = (-10, -7.5, 10, 7.5)
DEFAULT_RESOLUTION = 0.05


def grid_yaw(orientation):
    q = orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def render_cells(pixels, info, bounds, resolution, fill):
    xmin, ymin, xmax, ymax = bounds
    pose = info.origin
    yaw = grid_yaw(pose.orientation)
    # ROS rows increase northward in an unrotated grid. Image rows increase downward.
    scale = info.resolution / resolution
    c, s = scale * math.cos(yaw), scale * math.sin(yaw)
    x = (pose.position.x - xmin) / resolution
    y = (ymax - pose.position.y) / resolution
    # ROS origins describe cell corners. OpenCV transforms pixel centers.
    transform = np.array([[c, -s, x + (c - s) / 2 - 0.5],
                          [-s, -c, y - (s + c) / 2 - 0.5]])
    size = (math.ceil((xmax - xmin) / resolution), math.ceil((ymax - ymin) / resolution))
    return cv2.warpAffine(pixels, transform, size, flags=cv2.INTER_NEAREST, borderValue=fill)


def render_grid(grid, bounds, resolution):
    info = grid.info
    cells = np.asarray(grid.data, dtype=np.int16).reshape(info.height, info.width)
    pixels = np.where(cells < 0, 170, 255 - cells * 255 // 100).astype(np.uint8)
    return render_cells(pixels, info, bounds, resolution, fill=170)


def main():
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import Image

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bounds", type=float, nargs=4, default=DEFAULT_BOUNDS,
                        metavar=("XMIN", "YMIN", "XMAX", "YMAX"), help="viewport in map meters")
    parser.add_argument("--resolution", default=DEFAULT_RESOLUTION, type=float, help="meters per image pixel")
    args = parser.parse_args()
    xmin, ymin, xmax, ymax = args.bounds
    if (not all(math.isfinite(v) for v in [*args.bounds, args.resolution])
            or xmax <= xmin or ymax <= ymin or args.resolution <= 0):
        parser.error("supply finite, increasing bounds and a positive resolution")

    rclpy.init()
    node = rclpy.create_node("dogcast_fixed_map")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(Image, "/dogcast/map_image_fixed", qos)

    def publish(grid):
        if not grid.info.width or not grid.info.height:
            return
        pixels = render_grid(grid, args.bounds, args.resolution)
        image = Image()
        image.header = grid.header
        image.height, image.width = pixels.shape
        image.encoding = "mono8"
        image.step = image.width
        image.data = pixels.tobytes()
        publisher.publish(image)

    node.create_subscription(OccupancyGrid, "/map", publish, 1)
    node.get_logger().info("Publishing /dogcast/map_image_fixed from /map")
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
