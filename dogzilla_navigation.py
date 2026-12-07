"""Serve DogCast's calibrated map and dispatch confirmed routes through Nav2."""
import argparse
from collections import OrderedDict
from dataclasses import dataclass
import math
from socketserver import ThreadingMixIn
from threading import Lock, Thread
import time
from uuid import uuid4
from xmlrpc.client import Fault
from xmlrpc.server import SimpleXMLRPCServer

import cv2
import numpy as np

from dogcast_motion import BASE_VELOCITY, DRIVE, HOLD, IDLE, MOTION_PERMISSION, NAV_VELOCITY, STOP_LATCH
from lidar_map_publisher import DEFAULT_BOUNDS, DEFAULT_RESOLUTION, grid_yaw, render_cells, render_grid

GOAL_DISTANCE = 0.25  # metres, also used by the Nav2 goal checker
GOAL_YAW_TOLERANCE = 0.30  # radians
POSE_TIMEOUT = 1.0
CONTACT_TIMEOUT = 5.0
STOP_BEFORE_RETURN = 0.5
COSTMAP_TIMEOUT = 3.0
REACHABLE_COLOR = (174, 237, 181)  # BGR


def world_points(pins, pixels, bounds, resolution):
    """DogCast uses continuous map pixels measured from the top-left outer edge."""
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
        # render_grid encodes occupancy 0..19 as 255..207, unknown as 170.
        if pixels[int(v), int(u)] < 207:
            raise Fault(400, f"Pin {i} is outside known free space")
        points.append((x, y))
    return points


def reachable_cells(costmap, pose):
    """Match Navfn's known, non-inscribed cells and four-neighbor connectivity."""
    info = costmap.info
    if info.height < 3 or info.width < 3 or info.resolution <= 0:
        return None
    origin = info.origin
    yaw = grid_yaw(origin.orientation)
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    dx, dy = pose.x - origin.position.x, pose.y - origin.position.y
    i = math.floor((cos_yaw * dx + sin_yaw * dy) / info.resolution)
    j = math.floor((-sin_yaw * dx + cos_yaw * dy) / info.resolution)
    if not (0 < i < info.width - 1 and 0 < j < info.height - 1):
        return None

    cells = np.asarray(costmap.data, dtype=np.int8).reshape(info.height, info.width)
    free = ((cells >= 0) & (cells < 99)).astype(np.uint8)
    # Navfn clears its starting cell and treats the outer edge as a boundary.
    free[[0, -1], :] = 0
    free[:, [0, -1]] = 0
    free[j, i] = 1
    cv2.floodFill(free, None, (i, j), 2, flags=4)
    return (free == 2).astype(np.uint8)


@dataclass(frozen=True)
class RobotPose:
    x: float
    y: float
    yaw: float

    def distance_to(self, x, y):
        return math.hypot(self.x - x, self.y - y)

    def facing(self, x, y):
        return math.atan2(y - self.y, x - self.x)


@dataclass
class Route:
    frame: str
    home: RobotPose | None
    points: list
    state: str
    message: str
    contact: float
    return_requested: bool = False
    stop_reason: str = ""

    def report(self):
        return [self.state, self.message]

    def set_status(self, state, message):
        if (state, message) != (self.state, self.message):
            self.state, self.message = state, message
            print(message, flush=True)


class MapService:
    def __init__(self, bounds, resolution, execute):
        self.bounds = bounds
        self.resolution = resolution
        self.execute = execute
        self.session = uuid4().hex
        self.view = None
        self.pose = None
        self.reachability = None
        self.publisher = None
        self.routes = OrderedDict()
        self.active = self.latest = None
        self.stopped = None  # Wait for the gate's latched state before accepting motion.
        self.unavailable = "Waiting for Nav2 and the DogCast motion gate"
        self.lock = Lock()

    def update(self, grid, publisher=None):
        if not grid.info.width or not grid.info.height or not grid.header.frame_id:
            return
        pixels = render_grid(grid, self.bounds, self.resolution)
        ok, png = cv2.imencode(".png", pixels)
        if ok:
            with self.lock:
                if self.view and (self.view[0], self.publisher) != (grid.header.frame_id, publisher):
                    self.invalidate_map()
                self.publisher = publisher
                self.view = (grid.header.frame_id, pixels, png.tobytes())

    def invalidate_map(self):
        # Caller holds the lock. A new mapping frame must never inherit an old destination.
        self.view = self.pose = self.latest = self.reachability = None
        self.session = uuid4().hex
        if self.active:
            self.active.stop_reason = "Map source changed. Restart DogCast and select new pins."

    def _snapshot(self):
        if self.view is None:
            raise Fault(503, "Waiting for /map")
        return [self.session, self.view[0], self.view[2]]

    def snapshot(self):
        with self.lock:
            return self._snapshot()

    def update_costmap(self, grid):
        with self.lock:
            self.reachability = None
            if self.view is None or self.pose is None or grid.header.frame_id != self.view[0]:
                return
            cells = reachable_cells(grid, self.pose)
            if cells is not None:
                mask = render_cells(cells, grid.info, self.bounds, self.resolution, fill=0)
                self.reachability = (mask.astype(bool), time.monotonic())

    def reachable_mask(self):
        if self.reachability is not None and time.monotonic() - self.reachability[1] <= COSTMAP_TIMEOUT:
            return self.reachability[0]
        return None

    def projection(self):
        with self.lock:
            snapshot = self._snapshot()
            location = []
            if self.pose is not None:
                xmin, _, _, ymax = self.bounds
                location = [(self.pose.x - xmin) / self.resolution,
                            (ymax - self.pose.y) / self.resolution]
            pixels = self.view[1]
            mask = self.reachable_mask() if self.pose is not None else None
        if mask is not None:
            painted = cv2.cvtColor(pixels, cv2.COLOR_GRAY2BGR)
            painted[mask & (pixels >= 207)] = REACHABLE_COLOR
            ok, png = cv2.imencode(".png", painted)
            if ok:
                snapshot[2] = png.tobytes()
        return [*snapshot, location]

    def remember(self, key, route):
        self.routes[key] = route
        if len(self.routes) > 64:
            for oldest, stored in self.routes.items():
                if stored is not self.active and stored is not self.latest:
                    del self.routes[oldest]
                    break

    def submit(self, session, frame, batch, pins):
        with self.lock:
            if session != self.session or self.view is None or self.view[0] != frame:
                raise Fault(409, "Map session changed. Restart DogCast and select new pins.")
            key = (session, batch)
            now = time.monotonic()
            if key in self.routes:
                route = self.routes[key]
                route.contact = now
                return route.report()
            if self.active:
                raise Fault(409, "Wait for the current route to finish")
            if self.execute:
                if self.stopped is not False:
                    raise Fault(503, "Motion is stopped or the DogCast motion gate is starting")
                if self.unavailable:
                    raise Fault(503, self.unavailable)
                if self.pose is None:
                    raise Fault(503, "Waiting for the robot pose in the map frame")

            points = world_points(pins, self.view[1], self.bounds, self.resolution)
            coords = ", ".join(f"({x:.3f}, {y:.3f})" for x, y in points)
            state = "queued" if self.execute else "preview"
            detail = f"{state.capitalize()} {len(points)} in {frame} (m): {coords}"
            route = Route(frame, self.pose, points, state, detail, now)
            if self.execute:
                self.active = self.latest = route
            self.remember(key, route)
            print(detail, flush=True)
            return route.report()

    def status(self, session, batch):
        with self.lock:
            route = self.routes.get((session, batch))
            if route is None:
                raise Fault(404, "Route not found")
            route.contact = time.monotonic()
            return route.report()

    def return_home(self, session, batch):
        with self.lock:
            key = (session, batch)
            route = self.routes.get(key)
            if route is None:
                return self.cancel_missing(key)
            if session != self.session or route is not self.latest:
                return ["canceled", "Pins cleared"]
            if self.stopped is not False or route.stop_reason:
                return ["canceled", "Robot stopped. The previous route was cleared."]
            if route.return_requested:
                return route.report()
            if route is self.active or route.state == "arrived":
                route.contact = time.monotonic()
                route.return_requested = True
                self.active = route
                route.set_status("stopping", "Stopping before returning to the projection")
            return route.report()

    def cancel(self, session, batch):
        with self.lock:
            key = (session, batch)
            route = self.routes.get(key)
            if route is None:
                return self.cancel_missing(key)
            if route is self.latest:
                self.latest = None
            if route is self.active:
                route.stop_reason = "DogCast session ended"
                route.set_status("stopping", "Stopping route")
            return route.report()

    def cancel_missing(self, key):
        # A clear request can arrive before a submit whose response was lost.
        route = Route("", None, [], "canceled", "Pins cleared", time.monotonic())
        if key[0] == self.session:
            self.remember(key, route)
        return route.report()

    def stop_latch(self, stopped):
        with self.lock:
            self.stopped = stopped
            if stopped:
                self.latest = None
                if self.active:
                    self.active.stop_reason = "Terminal stop. Motion is latched off."


class RouteRunner:
    """Owns the action futures and publishes permission for the velocity gate."""
    def __init__(self, service, send_goal, pose_reader, motion_error, publish_permission):
        self.service = service
        self.send_goal = send_goal
        self.pose_reader = pose_reader
        self.motion_error = motion_error
        self.publish_permission = publish_permission
        self.reset(None)

    def reset(self, route):
        self.route = route
        self.index = 0
        self.request = self.handle = self.result = self.cancel_request = None
        self.cancel_retry = 0.0
        self.returning = False
        self.settle_until = None

    def tick(self):
        now = time.monotonic()
        with self.service.lock:
            view = self.service.view
            pose = self.pose_reader(view[0]) if view else None
            self.service.pose = pose
            self.service.unavailable = self.motion_error() if self.service.execute else ""
            permission = self.advance(now, pose)
        self.publish_permission(permission)

    def advance(self, now, pose):
        route = self.service.active
        if route is None:
            return IDLE
        if self.route is not route:
            self.reset(route)

        if not route.stop_reason:
            if self.service.stopped is not False:
                route.stop_reason = "Terminal stop or motion gate unavailable"
            elif now - route.contact > CONTACT_TIMEOUT:
                route.stop_reason = "DogCast lost contact with the Pi"
            elif pose is None or self.service.unavailable:
                route.stop_reason = self.service.unavailable or "Robot pose unavailable"
        interrupted = route.stop_reason or (route.return_requested and not self.returning)
        if interrupted and (self.request is not None or self.result is not None):
            route.set_status("stopping", route.stop_reason or "Canceling the outbound route")

        if self.request is not None:
            if not self.request.done():
                return HOLD
            self.handle = self.request.result()
            if self.handle.accepted:
                self.result = self.handle.get_result_async()
            elif not interrupted:
                return self.finish("failed", "Nav2 rejected the goal")
            self.request = None

        if self.result is not None:
            if not self.result.done():
                if interrupted:
                    self.cancel_goal(now)
                    return HOLD
                if self.returning:
                    route.set_status("returning", "Returning to the projection")
                else:
                    route.set_status("moving", f"Moving to pin {self.index + 1}/{len(route.points)}")
                return DRIVE
            from action_msgs.msg import GoalStatus

            try:
                status = self.result.result().status
            except Exception:
                route.stop_reason = "Nav2 result unavailable. Holding motion until cancellation completes."
                route.set_status("stopping", route.stop_reason)
                self.cancel_goal(now)
                return HOLD
            self.result = self.handle = self.cancel_request = None
            self.cancel_retry = 0.0
            if status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                              GoalStatus.STATUS_ABORTED):
                return self.finish("failed", f"Nav2 reported unexpected status {status}")
            if not interrupted:
                if status != GoalStatus.STATUS_SUCCEEDED:
                    destination = "the return to the projection" if self.returning else f"pin {self.index + 1}"
                    return self.finish("failed", f"Nav2 could not reach {destination}. "
                                       "Choose free floor in the green area.")
                if self.returning:
                    return self.finish("returned", "Back at the projection")
                self.index += 1

        if route.stop_reason:
            return self.finish("canceled", route.stop_reason)
        if route.return_requested:
            if self.settle_until is None:
                self.settle_until = now + STOP_BEFORE_RETURN
                route.set_status("stopping", "Stopped. Preparing the return route")
            if now < self.settle_until:
                return HOLD
            home = route.home
            heading_error = math.remainder(home.yaw - pose.yaw, math.tau)
            if pose.distance_to(home.x, home.y) <= GOAL_DISTANCE and abs(heading_error) <= GOAL_YAW_TOLERANCE:
                return self.finish("returned", "Already at the projection pose")
            self.returning = True
            route.set_status("returning", "Planning the return to the projection")
            self.request = self.send_goal(route.frame, home)
            return HOLD

        while self.index < len(route.points):
            x, y = route.points[self.index]
            if pose.distance_to(x, y) > GOAL_DISTANCE:
                self.request = self.send_goal(route.frame, RobotPose(x, y, pose.facing(x, y)))
                return HOLD
            self.index += 1
        return self.finish("arrived", "Pins reached or already within 25 cm")

    def cancel_goal(self, now):
        if self.cancel_request is not None:
            if not self.cancel_request.done():
                return
            try:
                reply = self.cancel_request.result()
                if reply.goals_canceling:
                    return  # Keep the gate closed until the terminal action result arrives.
            except Exception:
                pass  # A failed cancellation request can be retried while motion stays blocked.
            self.cancel_request = None
        if now >= self.cancel_retry:
            self.cancel_retry = now + 0.5
            try:
                self.cancel_request = self.handle.cancel_goal_async()
            except Exception:
                pass

    def finish(self, state, message):
        self.route.set_status(state, message)
        self.service.active = None
        self.reset(None)
        return IDLE


class NavigationServer(ThreadingMixIn, SimpleXMLRPCServer):
    daemon_threads = True
    allow_reuse_address = True

    def get_request(self):
        connection, address = super().get_request()
        connection.settimeout(3)
        return connection, address


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true", help="send goals to Nav2 (default: preview)")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--action", default="/navigate_to_pose")
    parser.add_argument("--bounds", type=float, nargs=4, default=DEFAULT_BOUNDS)
    parser.add_argument("--resolution", type=float, default=DEFAULT_RESOLUTION, help="meters per image pixel")
    parser.add_argument("--volatile-map", action="store_true", help="use with a volatile SLAM publisher")
    args = parser.parse_args()
    xmin, ymin, xmax, ymax = args.bounds
    if (not all(math.isfinite(v) for v in [*args.bounds, args.resolution])
            or xmax <= xmin or ymax <= ymin or args.resolution <= 0):
        parser.error("supply finite, increasing bounds and a positive resolution")

    import rclpy
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.time import Time
    from std_msgs.msg import Bool, UInt8
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    node = rclpy.create_node("dogcast_navigation")
    client = ActionClient(node, NavigateToPose, args.action)
    service = MapService(args.bounds, args.resolution, args.execute)
    tf = Buffer()
    listener = TransformListener(tf, node)

    def read_pose(frame):
        try:
            stamped = tf.lookup_transform(frame, "base_link", Time())
        except TransformException:
            return None
        age = node.get_clock().now() - Time.from_msg(stamped.header.stamp)
        if age.nanoseconds * 1e-9 > POSE_TIMEOUT:
            return None
        t, q = stamped.transform.translation, stamped.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if all(map(math.isfinite, (t.x, t.y, yaw))):
            return RobotPose(t.x, t.y, yaw)
        return None

    def send_goal(frame, target):
        goal = NavigateToPose.Goal()
        pose = goal.pose
        pose.header.frame_id = frame
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = target.x, target.y
        pose.pose.orientation.z = math.sin(target.yaw / 2)
        pose.pose.orientation.w = math.cos(target.yaw / 2)
        return client.send_goal_async(goal)

    def motion_error():
        if service.stopped is True:
            return "Terminal stop is active. Clear it from the Pi terminal."
        if service.stopped is None:
            return "Waiting for the DogCast motion gate"
        if not client.server_is_ready():
            return "Nav2 action server unavailable"
        base_publishers = node.get_publishers_info_by_topic(BASE_VELOCITY)
        if [p.node_name for p in base_publishers] != ["dogcast_motion"]:
            return "Start the guarded launcher and stop other /cmd_vel publishers"
        if not node.count_publishers(NAV_VELOCITY):
            return "Nav2 velocity output is not connected to the motion gate"
        return ""

    def receive_map(grid):
        publishers = node.get_publishers_info_by_topic("/map")
        if len(publishers) == 1:
            service.update(grid, tuple(publishers[0].endpoint_gid))
        elif len(publishers) > 1:
            with service.lock:
                if service.view is not None:
                    service.invalidate_map()

    durability = DurabilityPolicy.VOLATILE if args.volatile_map else DurabilityPolicy.TRANSIENT_LOCAL
    node.create_subscription(OccupancyGrid, "/map", receive_map, QoSProfile(depth=1, durability=durability))
    node.create_subscription(OccupancyGrid, "/global_costmap/costmap", service.update_costmap,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Bool, STOP_LATCH, lambda msg: service.stop_latch(msg.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    permission = node.create_publisher(UInt8, MOTION_PERMISSION, 1)
    runner = RouteRunner(service, send_goal, read_pose, motion_error,
                         lambda state: permission.publish(UInt8(data=state)))

    def tick():
        try:
            runner.tick()
        except Exception as exc:
            permission.publish(UInt8(data=HOLD))
            with service.lock:
                if service.active is not None:
                    service.active.stop_reason = f"Navigation communication failed: {exc}"
                    service.active.set_status("stopping", service.active.stop_reason)
            node.get_logger().error(f"Navigation tick failed: {exc}", throttle_duration_sec=2.0)

    node.create_timer(0.05, tick)
    with NavigationServer(("127.0.0.1", args.port), logRequests=False) as server:
        for method in (service.snapshot, service.projection, service.submit, service.status,
                       service.return_home, service.cancel):
            server.register_function(method)
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        print(f"DogCast {'LIVE' if args.execute else 'PREVIEW'} on 127.0.0.1:{args.port}", flush=True)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            server.shutdown()
            thread.join()
            listener.unregister()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
