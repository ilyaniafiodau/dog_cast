"""Send confirmed goals (metres, map frame) to whatever executes them.

Every transport offers send_goals(goals), clear() and poll_status(); pick one with make_sink:
  "print"           print only (default)
  "udp://HOST:PORT" JSON datagrams to goal_bridge.py (Nav2) or robot/simple_goto.py
  "ros2"            geometry_msgs/PoseStamped on /goal_pose (needs rclpy; no status)

UDP protocol (one JSON object per datagram, version 1):
  -> {"v": 1, "type": "goals", "seq": N, "frame": "map", "goals": [{"x": .., "y": ..}, ...]}
  -> {"v": 1, "type": "clear", "seq": N}         also the emergency stop
  <- {"v": 1, "type": "status", "seq": N, "state": "accepted|moving|arrived|aborted",
      "detail": "..."}                           sent back to the sender's address
Each message is sent REPEATS times with the same seq; the receiver ignores repeats.
"""
import itertools
import json
import socket
import time

REPEATS, REPEAT_GAP = 3, 0.02


def goals_msg(seq, goals):
    return {"v": 1, "type": "goals", "seq": seq, "frame": "map",
            "goals": [{"x": round(x, 3), "y": round(y, 3)} for x, y in goals]}


def clear_msg(seq):
    return {"v": 1, "type": "clear", "seq": seq}


class PrintSink:
    def __init__(self):
        self._seq = itertools.count(int(time.time()))

    def send_goals(self, goals):
        print("send:", json.dumps(goals_msg(next(self._seq), goals)))

    def clear(self):
        print("send:", json.dumps(clear_msg(next(self._seq))))

    def poll_status(self):
        return []


class UdpSink(PrintSink):
    def __init__(self, host, port):
        super().__init__()
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)

    def _send(self, msg):
        data = json.dumps(msg).encode()
        for i in range(REPEATS):
            if i:
                time.sleep(REPEAT_GAP)
            try:
                self.sock.sendto(data, self.addr)
            except OSError as e:  # e.g. network unreachable; the UI keeps running
                print("udp send failed:", e)
                return
        print(f"sent to {self.addr[0]}:{self.addr[1]}:", msg)

    def send_goals(self, goals):
        self._send(goals_msg(next(self._seq), goals))

    def clear(self):
        self._send(clear_msg(next(self._seq)))

    def poll_status(self):
        """Status messages received since the last call (never blocks)."""
        out = []
        while True:
            try:
                data, _ = self.sock.recvfrom(65536)
            except (BlockingIOError, ConnectionRefusedError):
                return out
            try:
                msg = json.loads(data)
            except ValueError:
                continue
            if isinstance(msg, dict) and msg.get("type") == "status":
                out.append(msg)


class Ros2Sink:
    """Publishes the first goal on /goal_pose (Nav2 FollowWaypoints for several: later)."""

    def __init__(self, topic="/goal_pose"):
        import rclpy
        from geometry_msgs.msg import PoseStamped
        rclpy.init()
        self._PoseStamped = PoseStamped
        self.node = rclpy.create_node("dogcast_goal_link")
        self.pub = self.node.create_publisher(PoseStamped, topic, 10)

    def send_goals(self, goals):
        if not goals:
            return
        if len(goals) > 1:
            print(f"ros2: {len(goals)} goals, sending only the first")
        msg = self._PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = map(float, goals[0])
        msg.pose.orientation.w = 1.0
        self.pub.publish(msg)
        print("published /goal_pose", goals[0])

    def clear(self):
        print("ros2: clear is not wired yet (cancel the Nav2 goal from rviz)")

    def poll_status(self):
        return []


def make_sink(url):
    if url in (None, "", "print"):
        return PrintSink()
    if url == "ros2":
        return Ros2Sink()
    if url.startswith("udp://"):
        host, _, port = url[len("udp://"):].rpartition(":")
        if host and port.isdigit():
            return UdpSink(host, int(port))
    raise SystemExit(f"Unknown --send {url!r}; use print, udp://HOST:PORT or ros2")
