"""Regression tests for cancel-before-return, near goals and the terminal stop."""
from concurrent.futures import Future
from contextlib import contextmanager
import math
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from xmlrpc.client import dumps, loads, Fault
from xmlrpc.server import SimpleXMLRPCDispatcher

import cv2
import numpy as np

from dogcast_motion import DRIVE, HOLD, IDLE, MotionGate
from dogzilla_navigation import MapService, REACHABLE_COLOR, RobotPose, RouteRunner
from navigation_client import NavigationClient


class LocalClient(NavigationClient):
    """Use the XML-RPC wire format with no network or ROS dependencies."""
    def __init__(self, service):
        super().__init__("http://localhost")
        dispatcher = self.dispatcher = SimpleXMLRPCDispatcher()
        for name in ("submit", "status", "return_home", "cancel", "projection"):
            dispatcher.register_function(getattr(service, name))

    @contextmanager
    def connect(self):
        class Proxy:
            def __getattr__(proxy, name):
                def call(*args):
                    request = dumps(args, methodname=name).encode()
                    response = self.dispatcher._marshaled_dispatch(request)
                    return loads(response, use_builtin_types=True)[0][0]
                return call
        yield Proxy()


class GoalHandle:
    accepted = True

    def __init__(self):
        self.result = Future()
        self.cancel_calls = 0

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancel_calls += 1
        future = Future()
        future.set_result(SimpleNamespace(goals_canceling=[self]))
        return future


class RouteTest(unittest.TestCase):
    def setUp(self):
        self.service = MapService((0, 0, 4, 4), 0.1, execute=True)
        self.service.view = ("map", np.full((40, 40), 255, np.uint8), b"map image")
        self.pose = RobotPose(1., 1., 0.73)
        self.service.pose = self.pose
        self.service.stop_latch(False)
        self.service.unavailable = ""
        self.now = 10.0
        self.pending = []
        self.moves = []
        self.permissions = []
        self.session = self.service.session
        self.runner = RouteRunner(self.service, self.send, lambda frame: self.pose,
                                  lambda: "", self.permissions.append)
        clock = SimpleNamespace(monotonic=lambda: self.now)
        modules = {"action_msgs.msg": SimpleNamespace(
            GoalStatus=SimpleNamespace(STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6))}
        for patcher in (patch("dogzilla_navigation.time", clock), patch.dict(sys.modules, modules)):
            patcher.start()
            self.addCleanup(patcher.stop)

    def send(self, frame, pose):
        self.moves.append((frame, pose))
        future = Future()
        self.pending.append(future)
        return future

    def step(self, elapsed=0.1):
        self.now += elapsed
        self.runner.tick()
        return self.permissions[-1]

    def submit(self, pixels=((11., 30.), (10., 20.), (30., 20.))):
        return self.service.submit(self.session, "map", "route", list(pixels))

    def accept(self):
        handle = GoalHandle()
        self.pending[-1].set_result(handle)
        return handle

    def test_near_pin_is_skipped_and_waypoint_heading_points_along_travel(self):
        self.assertEqual(self.submit()[0], "queued")
        self.assertEqual(self.step(), HOLD)
        self.assertEqual(self.moves, [("map", RobotPose(1., 2., math.pi / 2))])
        first = self.accept()
        self.assertEqual(self.step(), DRIVE)
        first.result.set_result(SimpleNamespace(status=4))
        self.pose = RobotPose(1., 2., math.pi / 2)
        self.assertEqual(self.step(), HOLD)
        self.assertEqual(self.moves[-1], ("map", RobotPose(3., 2., 0.)))

    def test_only_nearby_pin_requires_no_action(self):
        self.submit(((11., 30.),))
        self.assertEqual(self.step(), IDLE)
        self.assertEqual(self.service.status(self.session, "route")[0], "arrived")
        self.assertFalse(self.moves)

    def test_thumb_down_waits_for_outbound_cancel_and_returns_to_saved_pose(self):
        home = self.pose
        self.submit()
        self.step()
        outbound = self.accept()
        self.assertEqual(self.step(), DRIVE)
        self.pose = RobotPose(1., 1.65, -1.5)
        self.assertEqual(self.service.return_home(self.session, "route")[0], "stopping")
        self.assertEqual(self.step(), HOLD)
        self.assertEqual(outbound.cancel_calls, 1)
        self.assertEqual(self.step(0.7), HOLD)
        self.assertEqual(len(self.moves), 1)
        outbound.result.set_result(SimpleNamespace(status=5))
        self.assertEqual(self.step(), HOLD)
        self.assertEqual(self.step(0.55), HOLD)  # Return sent, awaiting acceptance.
        self.assertEqual(self.moves[1], ("map", home))
        returning = self.accept()
        self.assertEqual(self.step(), DRIVE)
        returning.result.set_result(SimpleNamespace(status=4))
        self.assertEqual(self.step(), IDLE)
        self.assertEqual(self.service.status(self.session, "route")[0], "returned")
        self.assertEqual(len(self.moves), 2)

    def test_stop_latch_overrides_pending_return_and_cancels_late_acceptance(self):
        self.submit()
        self.step()
        self.service.return_home(self.session, "route")
        self.service.stop_latch(True)
        self.assertEqual(self.step(), HOLD)
        outbound = self.accept()
        self.assertEqual(self.step(), HOLD)
        self.assertEqual(outbound.cancel_calls, 1)
        outbound.result.set_result(SimpleNamespace(status=5))
        self.assertEqual(self.step(), IDLE)
        self.assertEqual(self.service.status(self.session, "route")[0], "canceled")
        self.service.stop_latch(False)
        self.assertEqual(self.service.return_home(self.session, "route")[0], "canceled")
        self.assertEqual(self.step(), IDLE)
        self.assertEqual(len(self.moves), 1)

    def test_return_clears_a_submit_that_has_not_arrived(self):
        self.assertEqual(self.service.return_home(self.session, "route")[0], "canceled")
        self.assertEqual(self.submit()[0], "canceled")
        self.assertEqual(self.step(), IDLE)
        self.assertFalse(self.moves)

    def test_abandoned_client_interlocks_and_does_not_return(self):
        self.submit()
        self.step()
        outbound = self.accept()
        self.step()
        self.assertEqual(self.step(5.1), HOLD)
        self.assertEqual(outbound.cancel_calls, 1)
        outbound.result.set_result(SimpleNamespace(status=5))
        self.assertEqual(self.step(), IDLE)
        self.assertEqual(self.service.status(self.session, "route")[0], "canceled")
        self.assertEqual(len(self.moves), 1)

    def test_pose_failure_refuses_motion_and_omits_marker(self):
        self.pose = None
        self.step()
        self.assertEqual(self.service.projection()[-1], [])
        with self.assertRaises(Fault):
            self.submit()
        self.pose = RobotPose(1.5, 2.5, 1.2)
        self.step()
        self.assertEqual(self.service.projection()[-1], [15., 15.])

    def test_projection_tints_the_connected_floor_and_expires_old_costmaps(self):
        quat = SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0)
        origin = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0), orientation=quat)
        info = SimpleNamespace(origin=origin, height=40, width=40, resolution=0.1)
        cells = np.zeros((40, 40), np.int8)
        cells[:, 20] = 99
        cells[12, 12] = -1
        grid = SimpleNamespace(header=SimpleNamespace(frame_id="map"), info=info, data=cells.ravel())
        unchanged = self.service.snapshot()[2]
        self.service.update_costmap(grid)
        png = self.service.projection()[2]
        image = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
        np.testing.assert_array_equal(image[29, 11], REACHABLE_COLOR)
        np.testing.assert_array_equal(image[29, 22], [255] * 3)
        np.testing.assert_array_equal(image[27, 12], [255] * 3)
        np.testing.assert_array_equal(image[29, 20], [255] * 3)
        self.assertEqual(self.service.snapshot()[2], unchanged)
        self.now += 3.1
        self.assertEqual(self.service.projection()[2], unchanged)

    def test_client_clears_an_in_flight_submit_using_its_original_token(self):
        nav = LocalClient(self.service)
        self.addCleanup(nav.close)
        nav.session, nav.frame = self.session, "map"
        self.assertTrue(nav.confirm([(10., 15.)]))
        nav.future.result(timeout=2)
        self.assertTrue(nav.return_to_view())
        self.assertIsNone(nav.poll())
        nav.future.result(timeout=2)
        self.assertEqual(nav.poll()[:2], (0, "stopping"))
        self.assertTrue(self.service.active.return_requested)


class MotionGateTest(unittest.TestCase):
    def test_stop_is_immediate_and_stays_latched_until_the_bridge_is_idle(self):
        speeds, latch_states = [], []
        gate = MotionGate(lambda x, yaw: speeds.append((x, yaw)), latch_states.append)
        gate.update_permission(DRIVE, 1.0)
        gate.forward(0.3, 0.9, 1.1)
        self.assertEqual(speeds, [(0.1, 0.4)])
        gate.stop(1.2)
        self.assertEqual(speeds[-1], (0.0, 0.0))
        gate.forward(0.1, 0.3, 1.21)
        self.assertEqual(len(speeds), 2)
        gate.update_permission(HOLD, 1.3)
        self.assertFalse(gate.resume(1.31))
        gate.update_permission(IDLE, 1.4)
        self.assertTrue(gate.resume(1.41))
        gate.forward(0.1, 0., 1.42)
        self.assertEqual(speeds[-1], (0., 0.))
        self.assertEqual(latch_states, [False, True, False])

    def test_gate_stops_on_cancel_and_on_a_stale_motion_heartbeat(self):
        speeds = []
        gate = MotionGate(lambda x, yaw: speeds.append((x, yaw)), lambda _: None)
        gate.update_permission(DRIVE, 2.)
        gate.forward(0.1, 0.2, 2.1)
        gate.update_permission(HOLD, 2.2)
        self.assertEqual(speeds[-1], (0., 0.))
        gate.update_permission(DRIVE, 3.)
        gate.forward(0.09, 0.2, 3.1)
        gate.tick(3.41)
        self.assertEqual(speeds[-1], (0., 0.))
        gate.forward(0.09, 0.2, 3.42)
        self.assertEqual(speeds[-1], (0., 0.))
