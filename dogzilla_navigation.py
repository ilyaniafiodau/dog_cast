"""Serve DogCast's calibrated map and dispatch confirmed pins on a ROS 2 host."""
import argparse
import math
from queue import Empty, SimpleQueue
from threading import BoundedSemaphore, Thread
from uuid import uuid4
from xmlrpc.client import Fault
from xmlrpc.server import SimpleXMLRPCServer

import cv2

from lidar_map_publisher import DEFAULT_BOUNDS, DEFAULT_RESOLUTION, render_grid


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


class MapService:
    def __init__(self, bounds, resolution, ready, execute):
        self.bounds = bounds
        self.resolution = resolution
        self.ready = ready
        self.execute = execute
        self.session = uuid4().hex
        self.view = None
        self.receipts = {}
        self.slot = BoundedSemaphore(1)
        self.routes = SimpleQueue()

    def update(self, grid):
        if not grid.info.width or not grid.info.height or not grid.header.frame_id:
            return
        pixels = render_grid(grid, self.bounds, self.resolution)
        ok, png = cv2.imencode(".png", pixels)
        if ok:
            self.view = (grid.header.frame_id, pixels, png.tobytes())

    def snapshot(self):
        view = self.view
        if view is None:
            raise Fault(503, "Waiting for /map")
        return [self.session, view[0], view[2]]

    def submit(self, session, frame, batch, pins):
        view = self.view
        if session != self.session or view is None or view[0] != frame:
            raise Fault(409, "Map session changed. Restart DogCast and select new pins.")
        if batch in self.receipts:
            return self.receipts[batch]
        points = world_points(pins, view[1], self.bounds, self.resolution)
        coords = ", ".join(f"({x:.3f}, {y:.3f})" for x, y in points)
        if self.execute:
            if not self.ready():
                raise Fault(503, "Nav2 action server unavailable")
            if not self.slot.acquire(blocking=False):
                raise Fault(409, "Route in progress. Confirm again after it ends.")
            self.routes.put((frame, points))
        mode = "Queued" if self.execute else "Preview"
        receipt = f"{mode} {len(points)} in {frame} (m): {coords}"
        self.receipts[batch] = receipt
        print(receipt, flush=True)
        return receipt


class RouteRunner:
    """The ROS executor sends one goal at a time and owns the active route."""
    def __init__(self, node, client, service):
        self.node = node
        self.client = client
        self.service = service
        self.points = []
        self.frame = None
        self.index = 0

    def start_pending(self):
        try:
            self.frame, self.points = self.service.routes.get_nowait()
        except Empty:
            return
        self.index = 0
        self.send_next()

    def send_next(self):
        from nav2_msgs.action import NavigateToPose

        goal = NavigateToPose.Goal()
        pose = goal.pose
        pose.header.frame_id = self.frame
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = self.points[self.index]
        pose.pose.orientation.w = 1.0
        try:
            self.client.send_goal_async(goal).add_done_callback(self.accepted)
        except Exception as exc:
            self.finish(f"Could not send pin {self.index + 1}: {exc}")

    def accepted(self, future):
        try:
            handle = future.result()
            if handle.accepted:
                print(f"Nav2 accepted pin {self.index + 1}/{len(self.points)}", flush=True)
                handle.get_result_async().add_done_callback(self.result)
            else:
                self.finish(f"Nav2 rejected pin {self.index + 1}")
        except Exception as exc:
            self.finish(f"Route stopped at pin {self.index + 1}: {exc}")

    def result(self, future):
        from action_msgs.msg import GoalStatus

        try:
            status = future.result().status
        except Exception as exc:
            self.finish(f"Route stopped at pin {self.index + 1}: {exc}")
            return
        if status != GoalStatus.STATUS_SUCCEEDED:
            self.finish(f"Route stopped at pin {self.index + 1}: Nav2 status {status}")
            return
        self.index += 1
        if self.index == len(self.points):
            self.finish(f"Reached all {self.index} pins")
        else:
            self.send_next()

    def finish(self, message):
        print(message, flush=True)
        self.service.slot.release()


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

    rclpy.init()
    node = rclpy.create_node("dogcast_navigation")
    client = ActionClient(node, NavigateToPose, args.action)
    service = MapService(args.bounds, args.resolution, client.server_is_ready, args.execute)
    durability = DurabilityPolicy.VOLATILE if args.volatile_map else DurabilityPolicy.TRANSIENT_LOCAL
    node.create_subscription(OccupancyGrid, "/map", service.update, QoSProfile(depth=1, durability=durability))

    runner = RouteRunner(node, client, service)
    node.create_timer(0.1, runner.start_pending)
    with SimpleXMLRPCServer(("127.0.0.1", args.port), logRequests=False) as server:
        server.register_function(service.snapshot)
        server.register_function(service.submit)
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
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
