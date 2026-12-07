"""Regression tests for the dog camera, live projection and confirmation gesture."""
from contextlib import ExitStack
from types import SimpleNamespace
import unittest
from xmlrpc.client import Fault
from unittest.mock import Mock, patch

import numpy as np
from slam_scan import bin_ranges

import finger_cursor as ui


class DogCastSessionTest(unittest.TestCase):
    def test_variable_ms200_sweeps_keep_fixed_bearings_and_nearest_obstacle(self):
        for count in (448, 454):
            scan = SimpleNamespace(angle_min=0.0, angle_increment=2 * np.pi / count,
                                   range_min=0.05, range_max=20., ranges=[np.inf] * count)
            # Consecutive rays near 2 degrees land in the same angular bin.
            scan.ranges[2:4] = [3., 1.]
            scan.ranges[count // 2] = 2.
            bins = bin_ranges(scan)
            self.assertEqual(len(bins), 360)
            self.assertEqual(bins[2], 1.)
            self.assertEqual(bins[180], 2.)
            self.assertTrue(np.isinf(bins[90]))

    def test_initial_map_can_arrive_after_the_service_starts(self):
        client = ui.NavigationClient("http://localhost")
        self.addCleanup(client.close)
        image = np.zeros((2, 2, 3), np.uint8)
        with patch.object(client, "snapshot", side_effect=[Fault(503, "Waiting for /map"), image]), \
                patch("navigation_client.time.sleep") as sleep:
            self.assertIs(client.initial_snapshot(), image)
            sleep.assert_called_once()

    def test_snapshot_failure_reports_cause_and_interrupt_exits_cleanly(self):
        for error, expected in [(OSError("connection refused"), "connection refused"),
                                (Fault(404, "wrong endpoint"), "wrong endpoint"),
                                (KeyboardInterrupt(), "130")]:
            with self.subTest(error=error), patch("sys.argv", ["finger_cursor.py", "--dogzilla"]), \
                    patch.object(ui.NavigationClient, "snapshot", side_effect=error):
                with self.assertRaisesRegex(SystemExit, expected):
                    ui.main()

    def test_last_known_robot_marker_survives_pose_loss_but_not_map_change(self):
        class Service:
            def __enter__(self):
                return self

            def __exit__(self, *exc):
                pass

            def projection(self):
                return self.response

        client = ui.NavigationClient("http://localhost")
        self.addCleanup(client.close)
        service = Service()
        _, png = ui.cv2.imencode(".png", np.zeros((2, 2, 3), np.uint8))
        service.response = ("session", "map", png.tobytes(), [10.0, 20.0])
        with patch.object(client, "connect", return_value=service):
            client.snapshot()
            self.assertEqual(client.robot_marker, ((10.0, 20.0), False))
            with patch("navigation_client.time.monotonic", return_value=client.pose_sample[1] + 2.0):
                self.assertEqual(client.robot_marker, ((10.0, 20.0), True))
            service.response = ("session", "map", png.tobytes(), [])
            client.snapshot()
            self.assertEqual(client.robot_marker, ((10.0, 20.0), True))
            service.response = ("session", "map", png.tobytes(), [13.0, 24.0])
            client.snapshot()
            self.assertEqual(client.robot_marker, ((13.0, 24.0), False))
            service.response = ("different", "map", png.tobytes(), [1.0, 2.0])
            with self.assertRaisesRegex(ValueError, "map changed"):
                client.snapshot()
            self.assertIsNone(client.robot_marker)

    def test_large_calibration_change_requires_three_agreeing_frames(self):
        calibration = ui.StableCalibration(400, 300)
        self.assertEqual(calibration.update(np.eye(3), 640), (True, True))
        moved = np.eye(3)
        moved[0, 2] = 60.0
        self.assertEqual(calibration.update(moved, 640), (False, False))
        np.testing.assert_allclose(calibration.transform, np.eye(3))
        self.assertEqual(calibration.update(np.eye(3), 640), (True, False))
        self.assertEqual(calibration.update(moved, 640), (False, False))
        self.assertEqual(calibration.update(moved, 640), (False, False))
        self.assertEqual(calibration.update(moved, 640), (True, True))
        np.testing.assert_allclose(ui.warp(calibration.transform, [(120, 80)]), [(180, 80)])

    def test_preset_selects_camera_and_navigation_map(self):
        args = ui.parse_args(["--dogzilla"])
        self.assertIn("127.0.0.1:18080/stream?topic=/usb_cam/image_raw", args.camera_url)
        self.assertEqual(args.navigation_url, "http://127.0.0.1:18765")
        self.assertEqual(args.map_interval, 2.0)
        self.assertIsNone(ui.parse_args([]).navigation_url)

    def test_green_on_confirmation_before_receipt_and_during_map_refresh(self):
        frame = np.zeros((300, 400, 3), np.uint8)
        updated = np.full_like(frame, 211)
        pm = ui.ProjectedMap(frame, live=True)
        args = ui.parse_args(["--dogzilla"])
        snapshots = Mock()
        snapshots.take.return_value = updated
        cap = Mock()
        cap.read.side_effect = [(True, frame.copy()) for _ in range(7)] + [(False, None)]
        detector = Mock()
        hand = [SimpleNamespace(x=0.5, y=0.5)] * 21
        detector.detect_for_video.return_value = SimpleNamespace(hand_landmarks=[hand])
        navigation = Mock(busy=False, robot_marker=((50.0, 100.0), False))
        navigation.poll.side_effect = [None] * 4 + [(1, "queued", "Queued 1 in map (m): (0,0)"), None, None]
        colors = []
        with ExitStack() as stack:
            def replace(obj, name, **kwargs):
                return stack.enter_context(patch.object(obj, name, **kwargs))
            timestamps = iter([0.0, 0.1, 0.5, 1.0, 1.5, 2.0, 2.2, 2.5])
            replace(ui, "time", new=SimpleNamespace(monotonic=lambda: next(timestamps)))
            redraw = replace(pm, "update_image", wraps=pm.update_image)
            replace(ui, "open_camera_stream", return_value=cap)
            # One new gesture per simulated frame; the real debounce is independent.
            replace(ui.G, "GestureTracker", return_value=SimpleNamespace(update=lambda g: (g, True)))
            replace(ui.G, "classify", side_effect=[ui.G.POINT, ui.G.POINT, ui.G.THUMBS_UP,
                                                    ui.G.NONE, ui.G.NONE, ui.G.THUMBS_UP, ui.G.NONE])
            replace(ui.DwellTracker, "update", side_effect=[(0, False), (1, True)] + [(0, False)] * 5)
            replace(pm, "locate", side_effect=[np.eye(3)] * 2 + [None] * 5)
            replace(ui, "draw_pin", side_effect=lambda image, xy, color, k: colors.append(color))
            for name in ("namedWindow", "resizeWindow", "imshow", "waitKey"):
                replace(ui.cv2, name, return_value=-1)
            ui.run_projection(args, pm, detector, snapshots, stack, navigation)
            ui.open_camera_stream.assert_called_once_with(args.camera_url)
            projector_frames = ui.cv2.imshow.call_args_list[1::2]
            image = projector_frames[-1].args[1]
        redraw.assert_called_once_with(updated)
        x, y, _, _ = pm.map_rect
        np.testing.assert_array_equal(projector_frames[3].args[1][y, x], [0, 0, 0])
        np.testing.assert_array_equal(projector_frames[4].args[1][y, x], [211, 211, 211])
        # The occupied-grid background is light, so the robot center is unambiguously black.
        rx, ry = np.rint(ui.warp(pm.from_map, [navigation.robot_marker[0]])[0]).astype(int)
        np.testing.assert_array_equal(image[ry, rx], [0, 0, 0])
        np.testing.assert_array_equal(image[ry - 9, rx + 19], [255, 255, 255])

        self.assertEqual(colors[:2], [ui.BLUE] * 2)  # pin placement, camera and projection
        self.assertEqual(colors[2:], [ui.GREEN] * 10)  # includes the frames before acknowledgement
        navigation.confirm.assert_called_once()
        np.testing.assert_allclose(navigation.confirm.call_args.args[0], [(200., 150.)])
        x, y, _, _ = pm.map_rect
        np.testing.assert_array_equal(pm.canvas[y, x], [211] * 3)

    def test_thumbs_down_clears_the_pin_while_return_is_pending(self):
        frame = np.zeros((300, 400, 3), np.uint8)
        pm = ui.ProjectedMap(frame, live=True)
        args = ui.parse_args(["--dogzilla"])
        cap = Mock()
        cap.read.side_effect = [(True, frame.copy()) for _ in range(4)] + [(False, None)]
        hand = [SimpleNamespace(x=0.5, y=0.5)] * 21
        detector = Mock()
        detector.detect_for_video.return_value = SimpleNamespace(hand_landmarks=[hand])
        navigation = Mock(busy=False, robot_marker=None)
        navigation.poll.side_effect = [None, None, None, (0, "returning", "Returning")]
        with ExitStack() as stack:
            def replace(obj, name, **kwargs):
                return stack.enter_context(patch.object(obj, name, **kwargs))
            replace(ui, "open_camera_stream", return_value=cap)
            replace(ui.G, "GestureTracker", return_value=SimpleNamespace(update=lambda g: (g, True)))
            replace(ui.G, "classify", side_effect=[ui.G.POINT, ui.G.THUMBS_UP, ui.G.THUMBS_DOWN, ui.G.NONE])
            replace(ui.DwellTracker, "update", side_effect=[(1, True)] + [(0, False)] * 3)
            replace(pm, "locate", side_effect=[np.eye(3)] + [None] * 3)
            draw_pin = replace(ui, "draw_pin")
            for name in ("namedWindow", "resizeWindow", "imshow", "waitKey"):
                replace(ui.cv2, name, return_value=-1)
            ui.run_projection(args, pm, detector, None, stack, navigation)
        navigation.confirm.assert_called_once()
        navigation.return_to_view.assert_called_once()
        self.assertEqual([call.args[2] for call in draw_pin.call_args_list], [ui.BLUE] * 2 + [ui.GREEN] * 2)

    def test_dwell_uses_two_matching_markers_after_full_calibration(self):
        pm = ui.ProjectedMap(np.full((300, 400, 3), 200, np.uint8), live=True)
        full = ui.cv2.resize(pm.canvas, (640, 360), interpolation=ui.cv2.INTER_NEAREST)
        covered = full.copy()
        covered[:, :100] = 0  # Cover both left markers for longer than the old grace period.
        sample = -1

        def read():
            nonlocal sample
            sample += 1
            return sample < 31, (full if sample < 4 else covered).copy()

        hand = [SimpleNamespace(x=0.5, y=0.5)] * 21
        detector = SimpleNamespace(detect_for_video=lambda *_: SimpleNamespace(hand_landmarks=[hand]))
        args = ui.parse_args(["--dogzilla"])
        nav = Mock(busy=False, robot_marker=None, poll=lambda: None)
        rings = {}
        pins = []

        def draw_cursor(image, xy, color, progress, scale):
            if image.shape[:2] != full.shape[:2]:
                rings[sample] = progress

        def draw_pin(image, xy, color, scale):
            if image.shape[:2] != full.shape[:2]:
                pins.append(sample)

        with ExitStack() as stack:
            def replace(obj, name, **kwargs):
                return stack.enter_context(patch.object(obj, name, **kwargs))
            replace(ui, "time", new=SimpleNamespace(monotonic=lambda: 10 + sample / 25))
            replace(ui, "open_camera_stream", return_value=Mock(read=read))
            replace(ui.G, "classify", return_value=ui.G.POINT)
            replace(ui, "draw_cursor", side_effect=draw_cursor)
            replace(ui, "draw_pin", side_effect=draw_pin)
            for name in ("namedWindow", "resizeWindow", "imshow", "waitKey"):
                replace(ui.cv2, name, return_value=-1)
            ui.run_projection(args, pm, detector, None, stack, nav)
        self.assertEqual(rings[2], 0.0)
        self.assertGreater(rings[18], 0.5)
        self.assertEqual(pins, [27, 28, 29, 30])

    def test_foreshortened_index_recognized_from_3d_joints(self):
        landmarks = [SimpleNamespace(x=0.0, y=0.0)] * 21
        landmarks[9] = SimpleNamespace(x=0.05, y=0.05)
        world = [SimpleNamespace(x=0.0, y=0.0, z=0.0)] * 21
        for index in range(5, 9):
            world[index] = SimpleNamespace(x=0.0, y=0.0, z=0.02 * index)
        self.assertEqual(ui.G.classify(landmarks), ui.G.FIST)
        self.assertEqual(ui.G.classify(landmarks, world), ui.G.POINT)

    def test_jittery_hold_pins_once_then_tracks_a_deliberate_move(self):
        # Feed the actual projection loop at 25 fps, including its filters and dwell timer.
        frame = np.zeros((480, 640, 3), np.uint8)
        pm = ui.ProjectedMap(np.zeros((300, 400, 3), np.uint8), live=True)
        args = ui.parse_args(["--dogzilla"])
        sample = -1

        def read():
            nonlocal sample
            sample += 1
            return sample < 85, frame.copy()

        def detect(*_):
            target = 320 + min(max(sample - 40, 0), 10) * 10
            noise = (-1) ** sample * 9 if sample > 0 else 0
            x = target + noise + (75 if sample == 13 else 0)
            return SimpleNamespace(hand_landmarks=[[SimpleNamespace(x=x / 640, y=0.5)] * 21])

        def locate(_, reference):
            # One bad marker estimate and one missing frame while holding.
            if 24 <= sample <= 28:
                return None
            shift = 85 if sample == 9 else (-1) ** sample * 2
            return pm.to_map @ np.array([[2, 0, shift], [0, 1.5, 0], [0, 0, 1.]])

        cursors, pin_counts = {}, {}

        def draw_cursor(image, xy, color, progress, scale):
            if image.shape[:2] != frame.shape[:2]:
                cursors[sample] = xy.copy()

        def draw_pin(image, xy, color, scale):
            if image.shape[:2] != frame.shape[:2]:
                pin_counts[sample] = pin_counts.get(sample, 0) + 1

        with ExitStack() as stack:
            def replace(obj, name, **kwargs):
                return stack.enter_context(patch.object(obj, name, **kwargs))
            replace(ui, "time", new=SimpleNamespace(monotonic=lambda: 10 + sample / 25))
            replace(ui, "open_camera_stream", return_value=Mock(read=read))
            replace(ui.G, "classify", side_effect=lambda *_: ui.G.NONE if sample in (11, 12) else ui.G.POINT)
            replace(pm, "locate", side_effect=locate)
            replace(ui, "draw_cursor", side_effect=draw_cursor)
            replace(ui, "draw_pin", side_effect=draw_pin)
            for name in ("namedWindow", "resizeWindow", "imshow", "waitKey"):
                replace(ui.cv2, name, return_value=-1)
            snapshots = Mock(take=lambda: np.full((300, 400, 3), sample, np.uint8) if sample % 12 == 0 else None)
            ui.run_projection(args, pm, SimpleNamespace(detect_for_video=detect), snapshots, stack,
                              Mock(busy=False, robot_marker=None, poll=lambda: None))
        self.assertEqual(pin_counts[84], 2)
        self.assertEqual(min(pin_counts), 27)
        self.assertTrue(70 <= min(n for n, count in pin_counts.items() if count == 2) < 85)
        self.assertLess(np.ptp([cursors[n][0] for n in range(7, 40)]), 16)
        self.assertGreater(cursors[55][0] - cursors[39][0], 165)


    def test_camera_stall_is_excluded_from_one_second_hold(self):
        dwell = ui.DwellTracker()
        for stamp in (0, 0.25, 0.5):
            self.assertFalse(dwell.update((20, 20), stamp)[1])
        progress, pinned = dwell.update((20, 20), 2)
        self.assertAlmostEqual(progress, 0.5)
        self.assertFalse(pinned)
        self.assertFalse(dwell.update((20, 20), 2.25)[1])
        self.assertTrue(dwell.update((20, 20), 2.5)[1])
        self.assertFalse(dwell.update((20, 20), 2.6)[1])
