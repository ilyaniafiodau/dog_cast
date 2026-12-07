"""Offline regression checks for the hand-off from DogCast to Nav2."""
from concurrent.futures import Future
from contextlib import contextmanager
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from xmlrpc.client import Fault, dumps, loads
from xmlrpc.server import SimpleXMLRPCDispatcher

from dogzilla_navigation import KEEPALIVE_TIMEOUT, MapService, RouteRunner
from navigation_client import NavigationClient


def grid():
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="map"),
        info=SimpleNamespace(
            width=4, height=4, resolution=1.0,
            origin=SimpleNamespace(
                position=SimpleNamespace(x=0.0, y=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
        ),
        data=[0] * 12 + [-1, 100, 0, 0],
    )


class OfflineClient(NavigationClient):
    """Round-trip the XML-RPC wire format without opening a network socket."""
    def __init__(self, service):
        super().__init__("http://127.0.0.1")
        self.dispatcher = SimpleXMLRPCDispatcher(allow_none=False, encoding=None)
        for handler in (service.snapshot, service.submit, service.status, service.cancel):
            self.dispatcher.register_function(handler)

    @contextmanager
    def connect(self):
        # The client calls methods on this proxy as it would on ServerProxy.
        class Proxy:
            def __getattr__(proxy, name):
                def call(*args):
                    request = dumps(args, methodname=name).encode()
                    response = self.dispatcher._marshaled_dispatch(request)
                    return loads(response, use_builtin_types=True)[0][0]
                return call
        yield Proxy()


class Goal:
    def __init__(self):
        self.pose = SimpleNamespace(
            header=SimpleNamespace(),
            pose=SimpleNamespace(position=SimpleNamespace(), orientation=SimpleNamespace()),
        )


class GoalHandle:
    accepted = True

    def __init__(self):
        self.result = Future()
        self.cancellations = 0

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancellations += 1
        future = Future()
        future.set_result(SimpleNamespace(goals_canceling=[self]))
        return future


class NavigationTest(unittest.TestCase):
    def setUp(self):
        self.service = MapService((0, 0, 4, 4), 1.0, execute=True, map_timeout=5.0)
        self.service.update(grid(), (1,))
        self.session = self.service.snapshot()[0]
        self.goals = []
        self.pending_goals = []
        stamp = SimpleNamespace(to_msg=lambda: None)
        node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: stamp))
        action = SimpleNamespace(server_is_ready=lambda: True, send_goal_async=self.send_goal)
        transform = SimpleNamespace(translation=SimpleNamespace(x=0.0, y=1.0))
        buffer = SimpleNamespace(lookup_transform=lambda *_: SimpleNamespace(transform=transform))
        status = SimpleNamespace(STATUS_SUCCEEDED=4, STATUS_CANCELED=5)

        modules = {
            "tf2_ros": SimpleNamespace(Buffer=lambda: buffer, TransformListener=lambda *_: None,
                                      TransformException=LookupError),
            "nav2_msgs.action": SimpleNamespace(NavigateToPose=SimpleNamespace(Goal=Goal)),
            "rclpy.time": SimpleNamespace(Time=object),
            "action_msgs.msg": SimpleNamespace(GoalStatus=status),
        }
        patcher = patch.dict("sys.modules", modules)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.runner = RouteRunner(node, action, self.service, "base_link")

    def send_goal(self, goal):
        self.goals.append(goal)
        future = Future()
        self.pending_goals.append(future)
        return future

    def submit(self, token="route"):
        return self.service.submit(self.session, "map", token, [[1.0, 3.0], [2.0, 2.0]])

    def accept(self):
        handle = GoalHandle()
        self.pending_goals[-1].set_result(handle)
        return handle

    def test_preview_uses_the_rendered_map_and_rejects_unknown_cells(self):
        self.service.execute = False
        client = OfflineClient(self.service)
        self.addCleanup(client.close)
        self.assertEqual(client.snapshot().shape, (4, 4, 3))
        self.assertTrue(client.confirm([(2.0, 1.0)]))
        client.future.result(timeout=2)
        count, state, detail = client.poll()
        self.assertEqual((count, state), (1, "preview"))
        self.assertIn("(2.000, 3.000)", detail)
        self.assertIsNone(self.service.active)
        self.assertTrue(client.confirm([(0.0, 0.0)]))
        with self.assertRaises(Fault):
            client.future.result(timeout=2)
        self.assertEqual(client.poll()[:2], (0, "aborted"))
        self.assertFalse(self.goals)

    def test_route_runs_in_order_and_retried_submission_does_not_dispatch_again(self):
        self.assertEqual(self.submit()[0], "queued")
        self.runner.tick()
        pose = self.goals[0].pose
        self.assertEqual((pose.header.frame_id, pose.pose.position.x, pose.pose.position.y), ("map", 1.0, 1.0))
        self.assertTrue(math.isclose(pose.pose.orientation.w, 1.0))
        first = self.accept()
        self.assertEqual(self.submit()[0], "moving")
        self.assertEqual(len(self.goals), 1)
        first.result.set_result(SimpleNamespace(status=4))
        second = self.accept()
        second.result.set_result(SimpleNamespace(status=4))
        self.assertEqual(self.submit()[0], "arrived")
        self.assertEqual(len(self.goals), 2)

    def test_cancel_during_goal_acceptance_never_advances_to_the_next_pin(self):
        self.submit()
        self.runner.tick()
        self.assertEqual(self.service.cancel(self.session, "route")[0], "stopping")
        handle = self.accept()
        self.runner.tick()
        self.assertEqual(handle.cancellations, 1)
        handle.result.set_result(SimpleNamespace(status=5))
        self.assertEqual(self.service.status(self.session, "route")[0], "canceled")
        self.assertEqual(len(self.goals), 1)

    def test_clearing_during_submission_suppresses_the_ui_receipt(self):
        client = OfflineClient(self.service)
        self.addCleanup(client.close)
        client.snapshot()
        self.assertTrue(client.confirm([(2.0, 1.0)]))
        client.future.result(timeout=2)
        self.assertTrue(client.cancel())
        self.assertIsNone(client.poll())
        client.poll()
        client.future.result(timeout=2)
        self.assertEqual(client.poll()[:2], (0, "stopping"))
        self.runner.tick()
        self.assertFalse(self.goals)

    def test_cancel_before_a_delayed_submission_prevents_motion(self):
        self.assertEqual(self.service.cancel(self.session, "route")[0], "canceled")
        self.assertEqual(self.submit()[0], "canceled")
        self.runner.tick()
        self.assertFalse(self.goals)

    def test_new_map_publisher_invalidates_old_pins_and_cancels_the_route(self):
        self.submit()
        self.runner.tick()
        handle = self.accept()
        self.service.update(grid(), (2,))
        self.assertNotEqual(self.service.snapshot()[0], self.session)
        with self.assertRaises(Fault):
            self.submit("old-map")
        self.runner.tick()
        self.assertEqual(handle.cancellations, 1)

    def test_missing_client_heartbeat_cancels_with_a_fresh_map(self):
        self.submit()
        self.runner.tick()
        handle = self.accept()
        late = self.service.active.last_contact + KEEPALIVE_TIMEOUT + 0.1
        with patch("dogzilla_navigation.time.monotonic", return_value=late):
            self.service.map_timeout = KEEPALIVE_TIMEOUT + 10
            self.runner.tick()
        self.assertEqual(handle.cancellations, 1)


if __name__ == "__main__":
    unittest.main()
