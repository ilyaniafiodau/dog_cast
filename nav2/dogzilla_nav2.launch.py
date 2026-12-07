"""Start Dogzilla Nav2 and the projector navigation service in ROS 2 Humble."""
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
CMD_VEL = "/dogcast/cmd_vel_nav"
NODES = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]


def start_service(context):
    cmd = [
        sys.executable, "-u", str(HERE.parent / "dogzilla_navigation.py"),
        "--port", LaunchConfiguration("port").perform(context),
    ]
    if IfCondition(LaunchConfiguration("execute")).evaluate(context):
        cmd.append("--execute")
    return [ExecuteProcess(
        cmd=cmd, name="dogcast_navigation", output="screen",
        on_exit=[Shutdown(reason="DogCast navigation service exited")],
    )]


def generate_launch_description():
    params = LaunchConfiguration("params_file")
    log_level = LaunchConfiguration("log_level")
    common = dict(output="screen", parameters=[params],
                  arguments=["--ros-args", "--log-level", log_level])
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=str(HERE / "dogzilla_nav2.yaml")),
        DeclareLaunchArgument("log_level", default_value="info"),
        DeclareLaunchArgument("execute", default_value="false", choices=["true", "false"],
                              description="Dispatch confirmed pins to Nav2"),
        DeclareLaunchArgument("port", default_value="8765",
                              description="Loopback port for the projector service"),
        Node(package="nav2_controller", executable="controller_server",
             remappings=[("cmd_vel", CMD_VEL)], **common),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", **common),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server",
             remappings=[("cmd_vel", CMD_VEL)], **common),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", **common),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", output="screen",
             parameters=[{"use_sim_time": False, "autostart": True, "node_names": NODES}]),
        OpaqueFunction(function=start_service),
    ])
