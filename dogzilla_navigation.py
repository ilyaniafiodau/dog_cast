"""Serve the Nav2 map to DogCast and execute confirmed routes over an SSH tunnel."""
import argparse
from collections import OrderedDict
from dataclasses import dataclass
import math
import signal
from threading import Lock, Thread
import time
from uuid import uuid4
from xmlrpc.client import Fault
from xmlrpc.server import SimpleXMLRPCServer

import cv2
from numpy import ndarray

from lidar_map_publisher import DEFAULT_BOUNDS, DEFAULT_RESOLUTION, render_grid

TERMINAL_STATES = frozenset({"preview", "arrived", "canceled", "aborted"})
KEEPALIVE_TIMEOUT = 5.0


def world_points(pins, pixels, bounds, resolution):
    """Convert continuous map pixels from the top-left outer edge to metres."""
    height, width = pixels.shape
    xmin, ymin, xmax, ymax = bounds
    if not isinstance(pins, list) or not pins:
        raise Fault(400, "Confirm at least one pin")
    points = []
    for i, pin in enumerate(pins, 1):
        if (not isinstance(pin, (list, tuple)) or len(pin) != 2 or
                not all(type(v) in (float, int) and math.isfinite(v) for v in pin)):
            raise Fault(400, f"Pin {i} has invalid coordinates")
        u, v = pin
        x, y = xmin + u * resolution, ymax - v * resolution
        if not (0 <= u < width and 0 <= v < height and x < xmax and y > ymin):
            raise Fault(400, f"Pin {i} is outside the viewport")
        # Occupancy 0..19 renders as 255..207, and unknown renders as 170.
        if pixels[int(v), int(u)] < 207:
            raise Fault(400, f"Pin {i} is outside known free space")
        points.append((x, y))
    return points


@dataclass
class Route:
    frame: str
    points: list
    state: str
    detail: str
    last_contact: float
    stop_reason: str = ""

    def report(self):
        return [self.state, self.detail]


@dataclass(frozen=True)
class MapView:
    frame: str
    pixels: ndarray
    png: bytes
    received_at: float
    publisher: tuple | None


class NavigationServer(SimpleXMLRPCServer):
    allow_reuse_address = True

    def get_request(self):
        connection, address = super().get_request()
        connection.settimeout(2)
        return connection, address


class MapService:
    def __init__(self, bounds, resolution, execute, map_timeout):
        self.bounds = bounds
        self.resolution = resolution
        self.execute = execute
        self.map_timeout = map_timeout
        self.session = uuid4().hex
        self.view = None
        self.receipts = OrderedDict()
        self.active = None
        self.closed = False
        self.lock = Lock()

    def update(self, grid, publisher=None):
        if not grid.info.width or not grid.info.height or not grid.header.frame_id:
            return
        pixels = render_grid(grid, self.bounds, self.resolution)
        ok, png = cv2.imencode(".png", pixels)
        if ok:
            now = time.monotonic()
            with self.lock:
                self.expire_map(now)
                if self.view and (self.view.frame, self.view.publisher) != (grid.header.frame_id, publisher):
                    self.reset_map("Map source changed")
                self.view = MapView(grid.header.frame_id, pixels, png.tobytes(), now, publisher)

    def expire_map(self, now):
        if self.view and now - self.view.received_at > self.map_timeout:
            self.reset_map("Stopped receiving the SLAM map")

    def reset_map(self, reason):
        self.view = None
        self.session = uuid4().hex
        if self.active:
            self.request_stop(self.active, reason)

    def snapshot(self):
        with self.lock:
            self.expire_map(time.monotonic())
            if self.view is None:
                raise Fault(503, "Waiting for a fresh Cartographer map")
            return [self.session, self.view.frame, self.view.png]

    def submit(self, session, frame, batch, pins):
        with self.lock:
            now = time.monotonic()
            self.expire_map(now)
            if self.closed or session != self.session or self.view is None or self.view.frame != frame:
                raise Fault(409, "Map session changed. Reopen DogCast and select new pins.")
            key = (session, batch)
            if key in self.receipts:
                return self.receipts[key].report()
            if self.active:
                raise Fault(409, "A route is still active. Wait for it to finish or cancel it.")
            points = world_points(pins, self.view.pixels, self.bounds, self.resolution)
            coords = ", ".join(f"({x:.3f}, {y:.3f})" for x, y in points)
            state = "queued" if self.execute else "preview"
            detail = f"{state.capitalize()} {len(points)} in {frame} (m): {coords}"
            route = Route(frame, points, state, detail, now)
            if self.execute:
                self.active = route
            self.remember(key, route)
            print(detail, flush=True)
            return route.report()

    def remember(self, key, route):
        self.receipts[key] = route
        if len(self.receipts) > 64:
            for oldest, recorded in self.receipts.items():
                if recorded is not self.active:
                    del self.receipts[oldest]
                    break

    def status(self, session, batch):
        with self.lock:
            route = self.receipts.get((session, batch))
            if route is None:
                raise Fault(404, "Unknown route")
            now = time.monotonic()
            self.expire_map(now)
            self.expire_route(now)
            route.last_contact = now
            return route.report()

    def cancel(self, session, batch):
        with self.lock:
            key = (session, batch)
            route = self.receipts.get(key)
            if route is None:
                # A cancel can arrive after a submit timed out locally but before it is read.
                route = Route("", [], "canceled", "No active route for these pins", time.monotonic())
                if session == self.session:
                    self.remember(key, route)
                return route.report()
            if route is self.active:
                self.request_stop(route, "Canceled by DogCast")
            return route.report()

    def request_stop(self, route, reason):
        if not route.stop_reason:
            route.stop_reason = reason
            route.state, route.detail = "stopping", reason

    def close(self):
        with self.lock:
            self.closed = True
            if self.active:
                self.request_stop(self.active, "Navigation service shutting down")

    def expire_route(self, now):
        if self.active and now - self.active.last_contact > KEEPALIVE_TIMEOUT:
            self.request_stop(self.active, "DogCast connection timed out")

    def pending(self):
        with self.lock:
            now = time.monotonic()
            self.expire_map(now)
            self.expire_route(now)
            return self.active, self.active.stop_reason if self.active else ""

    def report(self, route, state, detail):
        with self.lock:
            if state in TERMINAL_STATES or not route.stop_reason:
                route.state, route.detail = state, detail
                print(detail, flush=True)
            if state in TERMINAL_STATES:
                self.active = None


class RouteRunner:
    """Owns Nav2 action handles in the ROS executor."""
    def __init__(self, node, client, service, base_frame):
        from tf2_ros import Buffer, TransformListener

        self.node = node
        self.client = client
        self.service = service
        self.base_frame = base_frame
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.route = None
        self.index = 0
        self.goal = None
        self.cancel_sent = False
        self.cancel_retry_at = 0.0

    def tick(self):
        route, stop_reason = self.service.pending()
        if route is None:
            return
        if self.route is None:
            self.route = route
            self.index = 0
            self.send_next()
        elif (stop_reason and self.goal is not None and not self.cancel_sent
              and time.monotonic() >= self.cancel_retry_at):
            self.cancel_sent = True
            handle = self.goal
            try:
                future = handle.cancel_goal_async()
                future.add_done_callback(lambda result: self.cancel_response(handle, result))
            except Exception as exc:
                self.cancel_sent = False
                self.cancel_retry_at = time.monotonic() + 1
                self.node.get_logger().error(f"Could not request cancellation: {exc}")

    def cancel_response(self, handle, future):
        if self.goal is not handle:
            return
        try:
            if future.result().goals_canceling:
                return
            self.node.get_logger().warning("Nav2 did not confirm the cancellation request")
        except Exception as exc:
            self.node.get_logger().error(f"Cancellation request failed: {exc}")
        self.cancel_sent = False
        self.cancel_retry_at = time.monotonic() + 1

    def send_next(self):
        from nav2_msgs.action import NavigateToPose
        from rclpy.time import Time
        from tf2_ros import TransformException

        route, stop_reason = self.service.pending()
        if stop_reason:
            self.finish("canceled", stop_reason)
            return
        if not self.client.server_is_ready():
            self.finish("aborted", "Nav2 action server unavailable")
            return
        try:
            position = self.tf.lookup_transform(route.frame, self.base_frame, Time()).transform.translation
        except TransformException:
            self.finish("aborted", f"No transform from {route.frame} to {self.base_frame}")
            return

        x, y = route.points[self.index]
        dx, dy = x - position.x, y - position.y
        yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 0.01 else 0.0
        goal = NavigateToPose.Goal()
        pose = goal.pose
        pose.header.frame_id = route.frame
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        try:
            self.client.send_goal_async(goal).add_done_callback(self.accepted)
        except Exception as exc:
            self.finish("aborted", f"Could not send pin {self.index + 1}: {exc}")

    def accepted(self, future):
        try:
            handle = future.result()
            if handle.accepted:
                self.goal = handle
                self.cancel_sent = False
                self.cancel_retry_at = 0.0
                self.service.report(self.route, "moving",
                                    f"Moving to pin {self.index + 1}/{len(self.route.points)}")
                handle.get_result_async().add_done_callback(self.result)
                return
            _, stop_reason = self.service.pending()
            self.finish("canceled" if stop_reason else "aborted",
                        stop_reason or f"Nav2 rejected pin {self.index + 1}")
        except Exception as exc:
            self.finish("aborted", f"Could not track pin {self.index + 1}: {exc}")

    def result(self, future):
        from action_msgs.msg import GoalStatus

        self.goal = None
        try:
            status = future.result().status
        except Exception as exc:
            self.finish("aborted", f"Could not read the Nav2 result: {exc}")
            return
        _, stop_reason = self.service.pending()
        if stop_reason or status == GoalStatus.STATUS_CANCELED:
            self.finish("canceled", stop_reason or "Nav2 canceled the route")
        elif status != GoalStatus.STATUS_SUCCEEDED:
            self.finish("aborted", f"Nav2 ended pin {self.index + 1} with status {status}")
        else:
            self.index += 1
            if self.index == len(self.route.points):
                self.finish("arrived", f"Reached all {self.index} pins")
            else:
                self.send_next()

    def finish(self, state, detail):
        route, self.route = self.route, None
        self.goal = None
        self.cancel_sent = False
        self.service.report(route, state, detail)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true", help="send goals to Nav2 (default: preview)")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--action", default="/navigate_to_pose")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--bounds", type=float, nargs=4, default=DEFAULT_BOUNDS)
    parser.add_argument("--resolution", type=float, default=DEFAULT_RESOLUTION)
    parser.add_argument("--map-timeout", type=float, default=5.0, help="seconds without a map update before canceling")
    args = parser.parse_args()
    xmin, ymin, xmax, ymax = args.bounds
    if (not all(math.isfinite(v) for v in [*args.bounds, args.resolution, args.map_timeout])
            or xmax <= xmin or ymax <= ymin or args.resolution <= 0 or args.map_timeout <= 0
            or not 1 <= args.port <= 65535):
        parser.error("supply increasing finite bounds, positive resolution and timeout, and a valid port")

    import rclpy
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid
    from rclpy.action import ActionClient
    from rclpy.signals import SignalHandlerOptions

    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("dogcast_navigation")
    client = ActionClient(node, NavigateToPose, args.action)
    service = MapService(args.bounds, args.resolution, args.execute, args.map_timeout)

    def receive_map(grid):
        publishers = node.get_publishers_info_by_topic("/map")
        if len(publishers) == 1:
            service.update(grid, tuple(publishers[0].endpoint_gid))
        elif len(publishers) > 1:
            with service.lock:
                if service.view is not None:
                    service.reset_map("Multiple publishers on /map")

    node.create_subscription(OccupancyGrid, "/map", receive_map, 1)
    runner = RouteRunner(node, client, service, args.base_frame)
    node.create_timer(0.1, runner.tick)
    try:
        # Keep HTTP off the LAN. The projector connects through an SSH local port forward.
        with NavigationServer(("127.0.0.1", args.port), logRequests=False) as server:
            for handler in (service.snapshot, service.submit, service.status, service.cancel):
                server.register_function(handler)
            thread = Thread(target=server.serve_forever, daemon=True)
            thread.start()
            print(f"DogCast {'LIVE' if args.execute else 'PREVIEW'} on 127.0.0.1:{args.port}", flush=True)
            try:
                rclpy.spin(node)
            except KeyboardInterrupt:
                pass
            finally:
                service.close()
                deadline = time.monotonic() + 4
                while service.pending()[0] and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.1)
                server.shutdown()
                thread.join(timeout=1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
