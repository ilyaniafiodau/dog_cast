"""Finger-as-cursor demo: pin goals on a projected map with your index fingertip.

The "projection" window (the map between four markers) goes on the projector. Hold your
index fingertip steady over a map location for one second to pin a goal in map pixels.

Usage: finger_cursor.py --dogzilla
   or: finger_cursor.py [--camera N | --camera-url URL] [--list] [--map IMAGE | --map-url SNAPSHOT_URL]
Keys: q/ESC quit, f fullscreen projection, m mirror, n next camera.
Gestures: point=move, fist=freeze cursor, thumbs-down=clear and return, thumbs-up=confirm.
"""
import argparse
from xmlrpc.client import Error as RPCError
from xml.parsers.expat import ExpatError
from collections import deque
from contextlib import ExitStack
from http.client import HTTPException
import math
import os
import subprocess
import threading
import time

import cv2
import numpy as np
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision

import gestures as G
from map_snapshots import MapSnapshots, fetch_snapshot
from navigation_client import NavigationClient
from projected_map import ProjectedMap, StableCalibration, warp

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, "hand_landmarker.task")
DEFAULT_MAP = os.path.join(HERE, "resources", "DogCast-map-ArUco.png")
UI_W = 1280  # overlay sizes are given for a frame this wide and scaled to the real one
FONT = cv2.FONT_HERSHEY_SIMPLEX
INDEX_TIP = 8
DWELL_SECONDS = 1.0
NAVIGATION_MAP_INTERVAL = 2.0
NAVIGATION_POSE_INTERVAL = 0.5
DWELL_RETURN_SECONDS = 1.0
TRACKING_GRACE_SECONDS = 0.35
POINTING_GRACE_SECONDS = 0.18
# Fingertip movement tolerance grows between these radii in projection pixels at UI_W width.
CURSOR_DEADBAND = 5  # normalized pixels of residual tremor before the cursor follows
DWELL_START_RADIUS = 24
DWELL_END_RADIUS = 34
HAND_CONNECTIONS = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8),
                    (5, 9), (9, 10), (10, 11), (11, 12), (9, 13), (13, 14), (14, 15),
                    (15, 16), (13, 17), (17, 18), (18, 19), (19, 20), (0, 17)]


class OneEuro:
    """One Euro filter: smooth when slow, responsive when fast."""

    def __init__(self, min_cutoff=1.3, beta=0.006, d_cutoff=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.samples = deque(maxlen=5)
        self.previous_input = self.x = self.dx = self.t = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x, t):
        if self.t is None or t - self.t > TRACKING_GRACE_SECONDS:
            self.samples.clear()
            self.samples.append(x)
            self.output = self.previous_input = self.x = x
            self.dx, self.t = np.zeros_like(x), t
            return x
        self.samples.append(x)
        # Wait for a majority before following a jump, including at startup.
        x = np.median(self.samples, axis=0) if len(self.samples) >= 3 else self.samples[0]
        dt = max(t - self.t, 1e-3)
        self.t = t
        a_d = self._alpha(self.d_cutoff, dt)
        self.dx = a_d * (x - self.previous_input) / dt + (1 - a_d) * self.dx
        self.previous_input = x
        cutoff = self.min_cutoff + self.beta * float(np.linalg.norm(self.dx))
        a = self._alpha(cutoff, dt)
        self.x = a * x + (1 - a) * self.x
        delta = self.x - self.output
        distance = np.linalg.norm(delta)
        if distance > CURSOR_DEADBAND:
            self.output = self.x - (CURSOR_DEADBAND / distance) * delta
        return self.output


class DwellTracker:
    """Track a steady hold and preserve its progress during brief interruptions."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor = self.started = None
        self.progress = 0.0
        self.last_observation = None
        self.interrupted = None  # saved anchor, progress, and return deadline

    @staticmethod
    def _within_radius(fingertip, anchor, progress):
        radius = DWELL_START_RADIUS + (DWELL_END_RADIUS - DWELL_START_RADIUS) * progress
        return fingertip is not None and math.dist(fingertip, anchor) <= radius

    def update(self, fingertip, now):
        """Return the active hold's progress and whether it just completed."""
        if self.started is not None and now - self.last_observation > TRACKING_GRACE_SECONDS:
            # A stalled camera cannot establish that the hand stayed still during the gap.
            self.started = now - self.progress * DWELL_SECONDS
        self.last_observation = now
        if self.interrupted is not None:
            anchor, progress, deadline = self.interrupted
            if now > deadline:
                self.interrupted = None
            elif self._within_radius(fingertip, anchor, progress):
                self.anchor = anchor
                self.started = now - progress * DWELL_SECONDS
                self.progress = progress
                self.interrupted = None
                return progress, False

        if self.anchor is not None:
            progress = min((now - self.started) / DWELL_SECONDS, 1.0)
            if self._within_radius(fingertip, self.anchor, progress):
                completed = self.progress < 1.0 and progress >= 1.0 - 1e-9
                if completed:
                    progress = 1.0
                self.progress = progress
                return progress, completed
            if self.interrupted is None and self.progress > 0.0:
                self.interrupted = (self.anchor, self.progress, now + DWELL_RETURN_SECONDS)

        # A new target can start immediately while the previous hold is saved.
        self.anchor = fingertip
        self.started = now if fingertip is not None else None
        self.progress = 0.0
        return 0.0, False


def list_cameras(max_index=10):
    """Return indices of cameras that can actually deliver a frame."""
    found = []
    for i in range(max_index):
        cap = cv2.VideoCapture(i)
        if cap.isOpened() and cap.read()[0]:
            found.append(i)
        cap.release()
    return found


def open_camera(index):
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        return None
    # MJPG is much faster than the default YUYV over USB (10 fps -> 30 fps at 720p);
    # stale frames are avoided by LatestFrame (BUFFERSIZE=1 halves the fps on V4L2).
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    # Webcams drop to ~15 fps in dim light when this is on (Linux/V4L2 only).
    try:
        subprocess.run(["v4l2-ctl", "-d", f"/dev/video{index}", "-c",
                        "exposure_dynamic_framerate=0"], capture_output=True, timeout=3)
    except (OSError, subprocess.SubprocessError):
        pass
    return LatestFrame(cap)


def open_camera_stream(url):
    cap = cv2.VideoCapture(url, cv2.CAP_FFMPEG, [
        cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 5000,
        cv2.CAP_PROP_READ_TIMEOUT_MSEC, 2000,
    ])
    if not cap.isOpened():
        cap.release()
        return None
    return LatestFrame(cap, stop_on_failure=True)


class LatestFrame:
    """Read the camera in a thread and deliver the newest frame to the app."""

    def __init__(self, cap, *, stop_on_failure=False):
        self.cap, self.frame, self.stamp, self.seen = cap, None, 0, 0
        self.lock, self.running = threading.Lock(), True
        self.stop_on_failure = stop_on_failure
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        try:
            while self.running:
                ok, frame = self.cap.read()
                if not ok:
                    if self.stop_on_failure:
                        return
                    continue
                with self.lock:
                    self.frame, self.stamp = frame, self.stamp + 1
        finally:
            self.running = False

    def read(self):
        while self.running:
            with self.lock:
                if self.stamp != self.seen:
                    self.seen = self.stamp
                    return True, self.frame.copy()
            time.sleep(0.001)
        return False, None

    def release(self):
        self.running = False
        # The stream read has a timeout, so join before releasing its FFmpeg capture.
        self.thread.join(timeout=None if self.stop_on_failure else 0.05)
        self.cap.release()


RED = (0, 0, 255)  # OpenCV BGR
BLUE = (255, 140, 0)
GREEN = (0, 255, 0)
GREY = (160, 160, 160)
GESTURE_COLOR = {G.POINT: RED, G.FIST: GREY, G.THUMBS_DOWN: RED,
                 G.THUMBS_UP: GREEN, G.NONE: GREY}


def px(v, k):
    """A size given for a UI_W-wide image -> pixels on an image k times as wide (at least 1)."""
    return max(1, round(v * k))


# Side profile with a short muzzle, long back and curved tail, centered at the torso.
DOG_SILHOUETTE = np.float32([
    (-22, -9), (-16, -11), (-14, -15), (-10, -16), (-6, -14),
    (-4, -9), (0, -6), (11, -6), (15, -5), (19, -6), (22, -9),
    (23, -8), (21, -4), (17, -2), (15, -2), (15, 2), (13, 6),
    (15, 11), (11, 12), (9, 8), (8, 4), (4, 3), (-5, 4),
    (-7, 11), (-12, 12), (-12, 10), (-11, 5), (-14, 2),
    (-15, -4), (-19, -4), (-22, -6),
])


def draw_dog(image, center, scale, stale):
    outline = np.rint(DOG_SILHOUETTE * scale + center).astype(np.int32)
    cv2.polylines(image, [outline], True, (255, 255, 255), px(4, scale), cv2.LINE_AA)
    cv2.fillPoly(image, [outline], (90, 90, 90) if stale else (0, 0, 0), cv2.LINE_AA)


def draw_pin(img, xy, color, k):
    p = round(xy[0]), round(xy[1])
    cv2.drawMarker(img, p, color, cv2.MARKER_TILTED_CROSS, px(30, k), px(2, k), cv2.LINE_AA)
    cv2.circle(img, p, px(12, k), color, px(2, k))


def draw_cursor(img, xy, color, progress, k):
    p = round(xy[0]), round(xy[1])
    cv2.circle(img, p, px(15, k), color, -1)
    cv2.circle(img, p, px(21, k), (255, 255, 255), px(2, k))
    if progress is None:
        return
    radius = px(27, k)
    cv2.circle(img, p, radius, BLUE, px(1, k), cv2.LINE_AA)
    if progress > 0:
        stroke = px(6, k)
        outline = stroke + 2 * px(1, k)
        margin = radius + outline // 2 + 2
        x, y = p
        height, width = img.shape[:2]
        left, top = max(0, x - margin), max(0, y - margin)
        right, bottom = min(width, x + margin + 1), min(height, y + margin + 1)
        if left < right and top < bottom:
            # Blend only the arc's neighborhood so frame cost is independent of map size.
            region = img[top:bottom, left:right]
            layer = region.copy()
            center = (x - left, y - top)
            for ink, thickness in [((36, 36, 36), outline), (BLUE, stroke)]:
                cv2.ellipse(layer, center, (radius, radius), -90, 0, 360 * progress,
                            ink, thickness, cv2.LINE_AA)
            cv2.addWeighted(layer, 0.85, region, 0.15, 0, dst=region)


def load_map(path):
    """Read the map image to project."""
    img = cv2.imread(path)
    if img is None:
        raise SystemExit(f"Cannot read map image: {path}")
    return img


def parse_args(argv=None):
    ap = argparse.ArgumentParser()
    camera_source = ap.add_mutually_exclusive_group()
    camera_source.add_argument("--camera", type=int, help="local camera index (default 0)")
    camera_source.add_argument("--camera-url", metavar="URL", help="network video stream URL")
    ap.add_argument("--list", action="store_true", help="list working cameras and exit")
    map_source = ap.add_mutually_exclusive_group()
    map_source.add_argument("--map", default=DEFAULT_MAP,
                            help="map image to project (default: DogCast-map-ArUco.png)")
    map_source.add_argument("--map-url", help="LiDAR map HTTP snapshot URL (fixed map coordinates)")
    map_source.add_argument("--dogzilla", action="store_true",
                            help="use the dog camera and navigation map through the standard SSH tunnels")
    map_source.add_argument("--navigation-url", help="DogCast navigation service URL through the SSH tunnel")
    ap.add_argument("--map-interval", type=float, metavar="SECONDS",
                    help="refresh the projected map every SECONDS (2 for navigation, otherwise 5)")
    args = ap.parse_args(argv)
    if args.dogzilla:
        if args.camera is not None:
            ap.error("--dogzilla uses the network camera; use --navigation-url for a local camera")
        args.navigation_url = "http://127.0.0.1:18765"
        args.camera_url = args.camera_url or (
            "http://127.0.0.1:18080/stream?topic=/usb_cam/image_raw&type=mjpeg&qos_profile=sensor_data")
    if args.camera is None:
        args.camera = 0
    if args.map_interval is None:
        args.map_interval = NAVIGATION_MAP_INTERVAL if args.navigation_url else 5.0
    if not math.isfinite(args.map_interval) or args.map_interval <= 0:
        ap.error("--map-interval must be a positive, finite number")
    return args


def main():
    args = parse_args()
    if args.list:
        print("Working cameras:", list_cameras() or "none")
        return
    navigation = NavigationClient(args.navigation_url) if args.navigation_url else None
    if args.map_url or navigation:
        try:
            initial_map = navigation.initial_snapshot() if navigation else fetch_snapshot(args.map_url)
        except (OSError, ValueError, HTTPException, RPCError, ExpatError, cv2.error) as exc:
            raise SystemExit(f"Cannot open LiDAR snapshot: {exc}") from None
        except KeyboardInterrupt:
            raise SystemExit(130) from None
        pm = ProjectedMap(initial_map, live=True)
    else:
        is_dogcast_map = os.path.realpath(args.map) == os.path.realpath(DEFAULT_MAP)
        pm = ProjectedMap(load_map(args.map), replace_embedded_markers=is_dogcast_map)
    if not os.path.exists(MODEL):
        raise SystemExit(f"Missing model file: {MODEL}")
    options = vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=MODEL),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=1,
    )
    with ExitStack() as resources:
        landmarker = resources.enter_context(vision.HandLandmarker.create_from_options(options))
        snapshots = None
        if navigation:
            resources.callback(navigation.close)
        if args.map_url or navigation:
            poll_interval = min(NAVIGATION_POSE_INTERVAL, args.map_interval) if navigation else args.map_interval
            snapshots = MapSnapshots(args.map_url, poll_interval, initial_map.shape,
                                     fetch=navigation.snapshot if navigation else None)
            resources.callback(snapshots.close)
        resources.callback(cv2.destroyAllWindows)
        run_projection(args, pm, landmarker, snapshots, resources, navigation)


def run_projection(args, pm, landmarker, snapshots, resources, navigation=None):
    cam_index = args.camera
    if args.camera_url:
        cap = open_camera_stream(args.camera_url)
        if cap is None:
            raise SystemExit("Cannot open camera stream. Check the URL and stream server.")
        cameras = []
        print("Using network camera stream")
    else:
        cap = open_camera(cam_index)
        if cap is None:
            raise SystemExit(f"Cannot open camera {cam_index}. Try --list.")
        cameras = list_cameras()
        print("Working cameras:", cameras, "| using", cam_index)
    # The active capture can change when the user switches cameras.
    resources.callback(lambda: cap.release())
    cv2.namedWindow("camera", cv2.WINDOW_NORMAL)
    cv2.namedWindow("projection", cv2.WINDOW_NORMAL)  # drag onto the projector, then press f

    filt = OneEuro()
    tracker = G.GestureTracker()
    dwell = DwellTracker()
    calibration = StableCalibration(pm.w, pm.h)
    pins = []  # map pixels, in placement order
    confirmed_pin_count = 0  # user confirmed these pins with a thumbs-up
    delivered_pin_count = 0  # the Pi acknowledged these, so skip them on retry
    delivery_message = ""
    delivery_color = GREEN
    toast = ("", 0.0, (255, 255, 255))
    cursor = None  # projection pixels once calibrated, otherwise camera pixels
    raw2map = None  # camera pixels to map pixels
    last_map = last_point = -math.inf
    mirror, fullscreen = False, False
    t0 = last = last_map_draw = time.monotonic()
    fps = 0.0
    camera_size = None

    while True:
        ok, frame = cap.read()
        if not ok:
            if args.camera_url:
                print("Camera stream ended. Check the connection and restart DogCast.")
            break
        now = time.monotonic()
        if snapshots is not None and (not navigation or now - last_map_draw >= args.map_interval):
            image = snapshots.take()
            if image is not None:
                pm.update_image(image)
                last_map_draw = now
        h, w = frame.shape[:2]
        s = w / UI_W  # overlay scale
        # Markers are read in the camera frame before mirroring.
        found = pm.locate(frame, calibration.transform)
        map_seen, geometry_changed = calibration.update(found, w)
        if map_seen:
            if geometry_changed or now - last_map > DWELL_RETURN_SECONDS:
                cursor = filt.t = None
                dwell.reset()
            last_map = now
        raw2map = calibration.transform
        verifying_geometry = calibration.agreement > 0
        map_recent = now - last_map <= TRACKING_GRACE_SECONDS
        cam2map = raw2map  # shown pixel -> map pixel
        if mirror:
            frame = cv2.flip(frame, 1)
            if raw2map is not None:
                cam2map = raw2map @ np.array([[-1, 0, w - 1], [0, 1, 0], [0, 0, 1.0]])
        if camera_size != (w, h):
            camera_size = (w, h)
            cv2.resizeWindow("camera", UI_W, UI_W * h // w)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        res = landmarker.detect_for_video(
            mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), int((now - t0) * 1000))

        tracked = bool(res.hand_landmarks)
        entered = False
        pointing_tip = None
        raw_gesture = G.NONE
        if tracked:
            lm = res.hand_landmarks[0]
            pts = [(int(p.x * w), int(p.y * h)) for p in lm]
            for a, b in HAND_CONNECTIONS:
                cv2.line(frame, pts[a], pts[b], (0, 255, 0), 2)
            tip = lm[INDEX_TIP]
            tip_px = np.array([tip.x * w, tip.y * h])
            world_hands = getattr(res, "hand_world_landmarks", None)
            raw_gesture = G.classify(lm, world_hands[0] if world_hands else None)
            gesture, entered = tracker.update(raw_gesture)
            if raw_gesture == G.POINT:
                last_point = now
            pointing = (gesture == G.POINT and now - last_point <= POINTING_GRACE_SECONDS
                        and raw_gesture not in (G.THUMBS_DOWN, G.THUMBS_UP))
            if pointing and not verifying_geometry:
                if cam2map is not None:
                    # Filter AFTER calibration so marker jitter and fingertip jitter are
                    # both measured where the user sees the cursor on the projection.
                    tip_px = warp(pm.from_map @ cam2map, [tip_px])[0]
                    scale = pm.canvas.shape[1] / UI_W
                else:
                    scale = s
                pointing_tip = filt(tip_px / scale, now)
                cursor = pointing_tip * scale
        else:
            gesture = G.NONE
            tracker.update(G.NONE)

        uv = warp(pm.to_map, [cursor])[0] if cursor is not None and cam2map is not None else None
        on_map = uv is not None and pm.inside(uv)
        if navigation:
            receipt = navigation.poll()
            if receipt is not None:
                count, state, message = receipt
                delivered_pin_count += count
                print(message, flush=True)
                delivery_message = message.split(" (m):")[0]
                delivery_color = RED if state in ("failed", "offline", "canceled") else GREEN
                toast = (delivery_message, now, delivery_color)
        route_busy = navigation is not None and navigation.busy
        can_pin = on_map and map_recent and not route_busy
        if verifying_geometry:
            progress, pinned = dwell.progress, False
        else:
            progress, pinned = dwell.update(pointing_tip if can_pin else None, now)
        ring = progress if can_pin and (pointing_tip is not None or verifying_geometry) else None
        if pinned:
            pins.append((float(uv[0]), float(uv[1])))
            toast = (f"GOAL PINNED map px ({uv[0]:.0f}, {uv[1]:.0f})", now, BLUE)
        if entered:
            if gesture in (G.THUMBS_DOWN, G.THUMBS_UP):
                dwell.reset()
            if gesture == G.THUMBS_DOWN:
                returning = navigation is not None and navigation.return_to_view()
                pins.clear()
                confirmed_pin_count = delivered_pin_count = 0
                delivery_message = "Stopping for return to the projection" if returning else ""
                delivery_color = BLUE
                toast = (delivery_message or "GOALS CLEARED", now, RED)
            elif gesture == G.THUMBS_UP and navigation:
                new_pins = pins[delivered_pin_count:]
                if new_pins and navigation.confirm(new_pins):
                    confirmed_pin_count = len(pins)
                    delivery_message, delivery_color = "Confirmed - sending to Pi", GREEN
                    toast = (delivery_message, now, GREEN)
                elif navigation.busy:
                    toast = ("A route is already in progress", now, BLUE)
                else:
                    toast = ("No new pins to confirm", now, BLUE)
            elif gesture == G.THUMBS_UP:
                confirmed_pin_count = len(pins)
                toast = (f"CONFIRMED {confirmed_pin_count} goal(s)" if pins else "NO GOAL TO CONFIRM",
                         now, GREEN)
                print("goals (map px):", [(round(u, 1), round(v, 1)) for u, v in pins])
            print("gesture:", gesture)

        fps = 0.9 * fps + 0.1 / max(now - last, 1e-3)
        last = now

        # Camera view: the recognised map outline, the pins and the cursor, in camera pixels.
        color = GESTURE_COLOR[gesture]
        show_cursor = cursor is not None and tracked and gesture in (G.POINT, G.FIST)
        map2cam = np.linalg.inv(cam2map) if cam2map is not None else None
        if show_cursor:
            camera_cursor = warp(map2cam, [uv])[0] if uv is not None else cursor
            draw_cursor(frame, camera_cursor, color, ring, s)
        if map2cam is not None:
            outline = warp(map2cam, [(0, 0), (pm.w, 0), (pm.w, pm.h), (0, pm.h)])
            cv2.polylines(frame, [np.int32(outline)], True,
                          (0, 255, 0) if map_seen else (0, 165, 255), px(3, s))
            for i, xy in enumerate(warp(map2cam, pins)):
                draw_pin(frame, xy, GREEN if i < confirmed_pin_count else BLUE, s)
        cv2.putText(frame, f"FPS {fps:.0f}  {'tracking' if tracked else 'no hand'}",
                    (px(20, s), px(40, s)), FONT, 0.9 * s, (255, 255, 255), px(2, s))
        cv2.putText(frame, f"Gesture: {gesture}", (px(20, s), px(80, s)), FONT, 0.9 * s, color,
                    px(2, s))
        map_state = "tracking" if map_seen else "held" if raw2map is not None else "not found"
        cv2.putText(frame, f"Map: {map_state}", (px(20, s), px(120, s)), FONT, 0.9 * s,
                    (255, 255, 255), px(2, s))
        if tracked and gesture == G.POINT and ring is None:
            if route_busy:
                hint = "Wait for the route to finish"
            elif not map_recent or verifying_geometry:
                hint = "Keep the corner markers in view"
            else:
                hint = "Point inside the projected map"
            cv2.putText(frame, hint, (px(20, s), px(154, s)), FONT, 0.85 * s,
                        (255, 255, 255), px(2, s))
        if now - toast[1] < 1.5:
            cv2.putText(frame, toast[0], (px(20, s), h - px(30, s)), FONT, 1.1 * s, toast[2],
                        px(3, s))
        if now - toast[1] < 0.25:  # brief flash border on every action
            cv2.rectangle(frame, (0, 0), (w - 1, h - 1), toast[2], px(8, s))

        # Projector view: the map and markers, plus the pins and the cursor when it is on the map.
        proj = pm.canvas.copy()
        x, y, width, height = pm.map_rect
        overlay = proj[y:y + height, x:x + width]
        offset = (x, y)
        k = proj.shape[1] / UI_W
        if on_map and show_cursor:
            draw_cursor(overlay, cursor - offset, color, ring, k)
        for i, xy in enumerate(warp(pm.from_map, pins)):
            draw_pin(overlay, xy - offset, GREEN if i < confirmed_pin_count else BLUE, k)

        robot_marker = navigation.robot_marker if navigation else None
        if robot_marker is not None:
            robot_uv, stale = robot_marker
            if pm.inside(robot_uv):
                center = warp(pm.from_map, [robot_uv])[0] - offset
                draw_dog(overlay, center, k, stale)
                if stale:
                    cv2.putText(overlay, "Last known dog position", (8, height - 12),
                                FONT, 0.50, (255, 255, 255), 3, cv2.LINE_AA)
                    cv2.putText(overlay, "Last known dog position", (8, height - 12),
                                FONT, 0.50, (0, 0, 0), 1, cv2.LINE_AA)

        if delivery_message:
            # Keep the route status inside the map, clear of the calibration markers.
            text_w = cv2.getTextSize(delivery_message, FONT, 1, 2)[0][0]
            text_scale = min(0.7, max(1, width - 16) / max(1, text_w))
            cv2.putText(overlay, delivery_message, (8, 24), FONT, text_scale, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(overlay, delivery_message, (8, 24), FONT, text_scale, delivery_color, 1, cv2.LINE_AA)
        cv2.imshow("camera", frame)
        cv2.imshow("projection", proj)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("n") and len(cameras) > 1:
            nxt = cameras[(cameras.index(cam_index) + 1) % len(cameras)] \
                if cam_index in cameras else cameras[0]
            new = open_camera(nxt)
            if new is not None:
                cap.release()
                cap, cam_index = new, nxt
                calibration.reset()
                cursor = raw2map = None
                last_map = last_point = -math.inf
                filt.t = None
                tracker = G.GestureTracker()
                dwell.reset()
                print("Switched to camera", cam_index)
        if key == ord("m"):
            mirror = not mirror
            if cursor is not None and raw2map is None:
                cursor[0] = w - 1 - cursor[0]
            filt.t = None
            dwell.reset()
        if key == ord("f"):
            fullscreen = not fullscreen
            cv2.setWindowProperty("projection", cv2.WND_PROP_FULLSCREEN,
                                  cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL)


if __name__ == "__main__":
    main()
