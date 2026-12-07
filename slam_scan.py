"""Publish the MS200's variable-length sweeps on a fixed angular grid for SLAM Toolbox."""
import math

RAY_COUNT = 360
STEP = math.tau / RAY_COUNT


def bin_ranges(scan):
    """Keep the closest valid return per degree. Empty bins have no measurement."""
    bins = [math.inf] * RAY_COUNT
    for i, distance in enumerate(scan.ranges):
        if math.isfinite(distance) and scan.range_min <= distance <= scan.range_max:
            angle = scan.angle_min + i * scan.angle_increment
            index = math.floor(angle / STEP + 0.5) % RAY_COUNT
            bins[index] = min(distance, bins[index])
    return bins


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = rclpy.create_node("dogcast_slam_scan")
    publisher = node.create_publisher(LaserScan, "/dogcast/slam_scan", 1)

    def publish(scan):
        output = LaserScan()
        output.header = scan.header
        output.angle_min = 0.0
        output.angle_max = (RAY_COUNT - 1) * STEP
        output.angle_increment = STEP
        output.scan_time = scan.scan_time
        output.range_min, output.range_max = scan.range_min, scan.range_max
        output.ranges = bin_ranges(scan)
        publisher.publish(output)

    node.create_subscription(LaserScan, "/scan", publish, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
