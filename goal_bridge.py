"""Forward DogCast goals to Nav2 and report progress back to the finger interface.

Runs on a ROS 2 Humble machine that sees the robot's Nav2 (same ROS_DOMAIN_ID). It receives
the UDP messages that finger_cursor.py sends with --send udp://HOST:PORT (protocol v1, see
goal_link.py) and drives the goals one after another through the navigate_to_pose action:
  goals -> cancel the current navigation, then go to each goal in order
  clear -> cancel the current navigation and forget the remaining goals (thumbs-down)
Status messages (accepted, moving, arrived, aborted) go back to the sender of the goals.

Usage: python3 goal_bridge.py [--port 5005] [--base-frame base_link]
Needs: sudo apt install ros-humble-nav2-msgs
"""
import argparse
import json
import math
import socket
from collections import deque

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

POLL_PERIOD = 0.02  # s between UDP polls
FEEDBACK_LOG_PERIOD = 2.0  # s between distance-remaining log lines


def parse_goals(msg, frame):
    """The goals of a v1 "goals" message as [(x, y), ...] or an error string."""
    if msg.get("frame", frame) != frame:
        return f"goals are in frame {msg.get('frame')!r}, not {frame!r}"
    goals = msg.get("goals")
    if not isinstance(goals, list):
        return "the message has no goal list"
    out = []
    for g in goals:
        try:
            x, y = float(g["x"]), float(g["y"])
        except (KeyError, TypeError, ValueError):
            return f"bad goal {g!r}"
        if not (math.isfinite(x) and math.isfinite(y)):
            return f"bad goal {g!r}"
        out.append((x, y))
    return out


def heading(src, dst):
    """Yaw from src to dst, or None when they nearly coincide."""
    dx, dy = dst[0] - src[0], dst[1] - src[1]
    return math.atan2(dy, dx) if math.hypot(dx, dy) > 0.01 else None


class GoalBridge(Node):
    def __init__(self, args):
        super().__init__("dogcast_goal_bridge")
        self.frame, self.base_frame = args.frame, args.base_frame
        self.nav = ActionClient(self, NavigateToPose, args.action)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((args.bind, args.port))
        self.sock.setblocking(False)
        self.sender = None  # the interface's address; status goes there
        self.seen = deque(maxlen=64)  # (type, seq) already handled; goal_link repeats each message
        self.queue, self.index, self.seq = [], 0, None
        self.nav_goal = None  # the active Nav2 goal
        self.run = 0  # increases on every new goal list or clear; old callbacks check it
        self.last_feedback_log = 0.0
        self.create_timer(POLL_PERIOD, self.poll)
        self.get_logger().info(
            f"listening on udp {args.bind}:{args.port}, sending goals to /{args.action.lstrip('/')}")

    # UDP side

    def poll(self):
        while True:
            try:
                data, addr = self.sock.recvfrom(65536)
            except (BlockingIOError, ConnectionRefusedError):
                return
            try:
                msg = json.loads(data)
            except ValueError:
                continue
            if not isinstance(msg, dict) or msg.get("v") != 1:
                continue
            key = (msg.get("type"), msg.get("seq"))
            if key in self.seen:
                continue
            self.seen.append(key)
            self.sender = addr
            if msg.get("type") == "goals":
                self.on_goals(msg)
            elif msg.get("type") == "clear":
                self.on_clear(msg)

    def status(self, state, detail):
        self.get_logger().info(f"{state}: {detail}")
        if self.sender is None:
            return
        msg = {"v": 1, "type": "status", "seq": self.seq, "state": state, "detail": detail}
        try:
            self.sock.sendto(json.dumps(msg).encode(), self.sender)
        except OSError as e:
            self.get_logger().warning(f"cannot send status to {self.sender}: {e}")

    def on_goals(self, msg):
        self.stop()
        self.seq = msg.get("seq")
        goals = parse_goals(msg, self.frame)
        if isinstance(goals, str):
            self.status("aborted", goals)
            return
        if not goals:
            self.status("aborted", "no goals")
            return
        if not self.nav.server_is_ready():
            self.status("aborted", "Nav2 navigate_to_pose is not available")
            return
        self.queue, self.index = goals, 0
        self.status("accepted", f"{len(goals)} goal(s)")
        self.send_next()

    def on_clear(self, msg):
        was_active = self.nav_goal is not None or self.index < len(self.queue)
        self.stop()
        self.seq = msg.get("seq")
        if was_active:
            self.status("aborted", "cleared")

    # Nav2 side

    def stop(self):
        """Forget the goal list and cancel the active navigation."""
        self.run += 1
        self.queue, self.index = [], 0
        if self.nav_goal is not None:
            self.nav_goal.cancel_goal_async()
            self.nav_goal = None

    def robot_xy(self):
        try:
            t = self.tf.lookup_transform(self.frame, self.base_frame, Time()).transform
        except TransformException:
            return None
        return t.translation.x, t.translation.y

    def send_next(self):
        if self.index >= len(self.queue):
            self.status("arrived", f"reached {len(self.queue)} goal(s)")
            self.queue, self.index = [], 0
            return
        x, y = self.queue[self.index]
        # Face along the path from the previous goal (or the robot) so Nav2 need not turn
        # around on arrival; without a direction, keep yaw 0.
        prev = self.queue[self.index - 1] if self.index else self.robot_xy()
        yaw = (heading(prev, (x, y)) if prev else None) or 0.0
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self.frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        run = self.run
        future = self.nav.send_goal_async(goal, feedback_callback=self.on_feedback)
        future.add_done_callback(lambda f: self.on_goal_response(f, run))

    def on_goal_response(self, future, run):
        handle = future.result()
        if run != self.run:  # cleared or replaced while Nav2 was answering
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.status("aborted", f"Nav2 rejected goal {self.where()}")
            self.queue, self.index = [], 0
            return
        self.nav_goal = handle
        self.status("moving", f"goal {self.where()}")
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, run))

    def on_result(self, future, run):
        if run != self.run:
            return
        self.nav_goal = None
        code = future.result().status
        if code == GoalStatus.STATUS_SUCCEEDED:
            self.index += 1
            self.send_next()
            return
        why = {GoalStatus.STATUS_ABORTED: "Nav2 aborted",
               GoalStatus.STATUS_CANCELED: "Nav2 canceled"}.get(code, f"Nav2 status {code}")
        self.status("aborted", f"{why} goal {self.where()}")
        self.queue, self.index = [], 0

    def on_feedback(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_feedback_log >= FEEDBACK_LOG_PERIOD:
            self.last_feedback_log = now
            self.get_logger().info(f"{msg.feedback.distance_remaining:.2f} m to go")

    def where(self):
        x, y = self.queue[self.index]
        return f"{self.index + 1}/{len(self.queue)} ({x:.2f}, {y:.2f})"


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=5005, help="UDP port (default 5005)")
    ap.add_argument("--bind", default="0.0.0.0", help="address to listen on (default all)")
    ap.add_argument("--action", default="navigate_to_pose", help="Nav2 action name")
    ap.add_argument("--frame", default="map", help="frame of the goals (default map)")
    ap.add_argument("--base-frame", default="base_link",
                    help="robot frame, for the heading to the first goal (default base_link)")
    args = ap.parse_args()
    # Handle Ctrl+C here, so the context is still up to cancel the navigation on exit.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = GoalBridge(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Yahboom's base keeps the last /cmd_vel with no timeout: stop Nav2 before leaving.
        if node.nav_goal is not None:
            future = node.nav_goal.cancel_goal_async()
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
