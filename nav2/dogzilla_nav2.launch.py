"""Nav2 for the DOGZILLA on a live Cartographer map (run on the laptop, ROS 2 Humble).

Starts the planner, controller, behaviors and BT navigator with dogzilla_nav2.yaml. There is
no map_server or AMCL: Cartographer on the robot provides /map and the map -> odom TF.
Velocity commands go to /dogcast/cmd_vel_nav, never straight to /cmd_vel:
robot/cmd_vel_watchdog.py on the Pi forwards them and stops the dog when they stop.

    ros2 launch nav2/dogzilla_nav2.launch.py [params_file:=...] [log_level:=info]
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
CMD_VEL = "/dogcast/cmd_vel_nav"
NODES = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]


def generate_launch_description():
    params = LaunchConfiguration("params_file")
    log_level = LaunchConfiguration("log_level")
    common = dict(output="screen", parameters=[params],
                  arguments=["--ros-args", "--log-level", log_level])
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=os.path.join(HERE, "dogzilla_nav2.yaml")),
        DeclareLaunchArgument("log_level", default_value="info"),
        Node(package="nav2_controller", executable="controller_server",
             remappings=[("cmd_vel", CMD_VEL)], **common),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", **common),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server",
             remappings=[("cmd_vel", CMD_VEL)], **common),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", **common),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", output="screen",
             parameters=[{"use_sim_time": False, "autostart": True, "node_names": NODES}]),
    ])
