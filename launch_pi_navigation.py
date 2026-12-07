"""Launch Humble Nav2 on the Pi with live SLAM or a saved map and AMCL."""
import argparse
import math
from pathlib import Path
import sys
import tempfile
import time

import yaml

from dogcast_motion import MAX_FORWARD, MAX_TURN, NAV_VELOCITY
from dogzilla_navigation import GOAL_DISTANCE, GOAL_YAW_TOLERANCE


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
                    raise SystemExit("Another node supplies /map or map-to-odom TF. Stop its mapping/localization process before starting navigation.")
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

    # Use one forward path follower with collision checking and turn-to-heading.
    controller = params["controller_server"]["ros__parameters"]
    controller["FollowPath"] = {
        "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
        "desired_linear_vel": MAX_FORWARD,
        "lookahead_dist": 0.4,
        "min_approach_linear_velocity": 0.07,
        "approach_velocity_scaling_dist": 0.4,
        "rotate_to_heading_angular_vel": MAX_TURN,
        "rotate_to_heading_min_angle": 0.6,
        "use_rotate_to_heading": True,
        "allow_reversing": False,
        "use_collision_detection": True,
    }
    controller["general_goal_checker"].update(xy_goal_tolerance=GOAL_DISTANCE,
                                               yaw_goal_tolerance=GOAL_YAW_TOLERANCE)
    controller["progress_checker"]["required_movement_radius"] = 0.15
    smoother = params["velocity_smoother"]["ros__parameters"]
    smoother.update(max_velocity=[MAX_FORWARD, 0.0, MAX_TURN],
                    min_velocity=[0.0, 0.0, -MAX_TURN], velocity_timeout=0.25)
    params["planner_server"]["ros__parameters"]["GridBased"].update(
        allow_unknown=False, tolerance=0.15)


def launch_navigation(share, config, map_file, live_map):
    from launch import LaunchDescription, LaunchService
    from launch.actions import ExecuteProcess, GroupAction, IncludeLaunchDescription, Shutdown
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_ros.actions import SetRemap

    def run_script(name):
        return ExecuteProcess(
            cmd=[sys.executable, "-u", str(Path(__file__).with_name(name))],
            output="screen", on_exit=[Shutdown(reason=f"{name} exited")])

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / "launch/bringup_launch.py")),
        launch_arguments={"slam": str(live_map), "map": str(map_file or "/dev/null"),
                          "params_file": str(config), "use_sim_time": "False",
                          "autostart": "True", "use_composition": "False"}.items())
    nav2 = GroupAction([
        SetRemap("velocity_smoother:cmd_vel_smoothed", NAV_VELOCITY),
        SetRemap("behavior_server:cmd_vel", NAV_VELOCITY),
        bringup,
    ])
    processes = [run_script("dogcast_motion.py"), nav2]
    if live_map:
        processes.insert(0, run_script("slam_scan.py"))
    service = LaunchService(argv=[])
    service.include_launch_description(LaunchDescription(processes))
    return service.run()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--live-map", action="store_true", help="build /map from /scan while navigating")
    source.add_argument("map", nargs="?", type=Path, help="saved map YAML with its referenced image")
    parser.add_argument("--radius", type=float, default=0.22, help="enclosing robot radius in meters (default 0.22)")
    parser.add_argument("--initial-pose", type=float, nargs=3, metavar=("X", "Y", "YAW"),
                        help="actual start pose in map meters and radians (otherwise use /initialpose)")
    args = parser.parse_args()
    if not math.isfinite(args.radius) or args.radius <= 0:
        parser.error("--radius must be positive and finite")
    if args.initial_pose and not all(map(math.isfinite, args.initial_pose)):
        parser.error("--initial-pose values must be finite")
    if args.live_map and args.initial_pose:
        parser.error("--initial-pose applies to a saved map")
    map_file = None
    if args.map:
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
    try:
        get_package_share_directory("nav2_regulated_pure_pursuit_controller")
        navigator_share = Path(get_package_share_directory("nav2_bt_navigator"))
    except PackageNotFoundError as exc:
        parser.error(f"Required Humble Nav2 package is missing: {exc}")
    params = yaml.safe_load((share / "params/nav2_params.yaml").read_text())
    # Replan periodically and report failures without the stock spin/back-up recovery loop.
    tree = navigator_share / "behavior_trees/navigate_w_replanning_time.xml"
    if not tree.is_file():
        parser.error(f"Nav2 behavior tree missing: {tree}")
    params["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"] = str(tree)
    if args.live_map:
        try:
            slam_share = Path(get_package_share_directory("slam_toolbox"))
        except PackageNotFoundError:
            parser.error("Live mapping needs ros-humble-slam-toolbox in the Pi container")
        mapper = yaml.safe_load((slam_share / "config/mapper_params_online_sync.yaml").read_text())
        mapper["slam_toolbox"]["ros__parameters"].update(
            mode="mapping", scan_topic="/dogcast/slam_scan", base_frame="base_footprint",
            odom_frame="odom", map_frame="map", map_update_interval=1.0)
        params["slam_toolbox"] = mapper["slam_toolbox"]
    configure(params, args.radius, args.initial_pose)
    check_drivers()
    with tempfile.TemporaryDirectory(prefix="dogcast-nav2-") as directory:
        config = Path(directory) / "params.yaml"
        config.write_text(yaml.safe_dump(params))
        return launch_navigation(share, config, map_file, args.live_map)


if __name__ == "__main__":
    raise SystemExit(main())
