"""Launch Humble Nav2 with AMCL on Dogzilla's Pi using a saved occupancy map."""
import argparse
import math
from pathlib import Path
import subprocess
import tempfile
import time

import yaml


def check_drivers():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = rclpy.create_node("dogcast_check_drivers")
    frames = {}
    tf = Buffer()
    listener = TransformListener(tf, node)

    def scan(msg):
        frames["laser"] = msg.header.frame_id

    def odom(msg):
        frames["odom"] = msg.header.frame_id

    node.create_subscription(LaserScan, "/scan", scan, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom", odom, qos_profile_sensor_data)
    deadline = time.monotonic() + 10
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            missing = []
            if not frames.get("laser"):
                missing.append("LaserScan messages on /scan")
            elif not tf.can_transform("base_link", frames["laser"], Time()):
                missing.append(f"TF from base_link to {frames['laser']}")
            if frames.get("odom") != "odom":
                missing.append("Odometry messages on /odom in the odom frame")
            if not tf.can_transform("odom", "base_link", Time()):
                missing.append("TF from odom to base_link")
            subscribers = node.get_subscriptions_info_by_topic("/cmd_vel")
            if not any(s.topic_type == "geometry_msgs/msg/Twist" for s in subscribers):
                missing.append("a geometry_msgs/Twist subscriber on /cmd_vel")
            if not missing:
                if node.count_publishers("/map") or tf.can_transform("map", "odom", Time()):
                    raise SystemExit("Another node supplies /map or map-to-odom TF. Stop its mapping/localization process before starting AMCL.")
                return
        raise SystemExit("Driver check timed out. Missing: " + ", ".join(missing))
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


def configure(params, radius, initial_pose):
    amcl = params["amcl"]["ros__parameters"]
    amcl["base_frame_id"] = "base_link"
    if initial_pose:
        x, y, yaw = initial_pose
        amcl.update(set_initial_pose=True, initial_pose=dict(x=x, y=y, z=0.0, yaw=yaw))
    for name in ("local_costmap", "global_costmap"):
        params[name][name]["ros__parameters"]["robot_radius"] = radius

    # Start with forward walking and turning only.
    controller = params["controller_server"]["ros__parameters"]
    controller["FollowPath"].update(max_vel_x=0.10, max_speed_xy=0.10,
                                    max_vel_theta=0.40, trans_stopped_velocity=0.02)
    controller["progress_checker"]["required_movement_radius"] = 0.15
    smoother = params["velocity_smoother"]["ros__parameters"]
    smoother.update(max_velocity=[0.10, 0.0, 0.40], min_velocity=[-0.10, 0.0, -0.40])
    params["behavior_server"]["ros__parameters"].update(max_rotational_vel=0.40, min_rotational_vel=0.15)
    params["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"] = False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path, help="saved map YAML with its referenced image")
    parser.add_argument("--radius", type=float, default=0.22, help="enclosing robot radius in meters (default 0.22)")
    parser.add_argument("--initial-pose", type=float, nargs=3, metavar=("X", "Y", "YAW"),
                        help="actual start pose in map meters and radians (otherwise use /initialpose)")
    args = parser.parse_args()
    if not math.isfinite(args.radius) or args.radius <= 0:
        parser.error("--radius must be positive and finite")
    if args.initial_pose and not all(map(math.isfinite, args.initial_pose)):
        parser.error("--initial-pose values must be finite")
    map_file = args.map.expanduser().resolve()
    if not map_file.is_file():
        parser.error(f"Map YAML missing: {map_file}")
    metadata = yaml.safe_load(map_file.read_text())
    if not isinstance(metadata, dict) or not isinstance(metadata.get("image"), str):
        parser.error("Expected a Nav2 map YAML with an image field")
    image = map_file.parent / metadata["image"]
    if not image.is_file():
        parser.error(f"Image referenced by map YAML missing: {image}")

    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    try:
        share = Path(get_package_share_directory("nav2_bringup"))
    except PackageNotFoundError:
        parser.error("Install ros-humble-nav2-bringup in the container and source /opt/ros/humble/setup.bash")
    params = yaml.safe_load((share / "params/nav2_params.yaml").read_text())
    configure(params, args.radius, args.initial_pose)
    check_drivers()
    with tempfile.TemporaryDirectory(prefix="dogcast-nav2-") as directory:
        config = Path(directory) / "params.yaml"
        config.write_text(yaml.safe_dump(params))
        try:
            return subprocess.run(["ros2", "launch", "nav2_bringup", "bringup_launch.py",
                                   f"map:={map_file}", f"params_file:={config}", "slam:=False",
                                   "use_sim_time:=False", "autostart:=True"]).returncode
        except KeyboardInterrupt:
            return 130


if __name__ == "__main__":
    raise SystemExit(main())
