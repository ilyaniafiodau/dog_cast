"""Finger-as-cursor demo: pin goals on a projected map with your index fingertip.

The "projection" window (the map between four markers) goes on the projector. Hold your
index fingertip steady over a map location for two seconds to pin a goal in map pixels.

Usage: finger_cursor.py [--camera N | --camera-url URL] [--list]
                        [--map IMAGE | --map-yaml YAML | --map-url SNAPSHOT_URL]
                        [--map-bounds XMIN YMIN XMAX YMAX] [--map-resolution M]
                        [--send print|udp://HOST:PORT|ros2]
Keys: q/ESC quit, f fullscreen projection, m mirror, n next camera.
Gestures: point=move, fist=freeze cursor, thumbs-down=clear, thumbs-up=confirm.
"""
import argparse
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
from goal_link import make_sink
from lidar_map_publisher import DEFAULT_BOUNDS, DEFAULT_RESOLUTION
from map_meta import load_map_yaml, map_to_bgr, meta_from_bounds
from map_snapshots import MapSnapshots, fetch_snapshot
from projected_map import ProjectedMap, warp

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, "hand_landmarker.task")
DEFAULT_MAP = os.path.join(HERE, "resources", "DogCast-map-ArUco.png")
UI_W = 1280  # overlay sizes are given for a frame this wide and scaled to the real one
FONT = cv2.FONT_HERSHEY_SIMPLEX
INDEX_TIP = 8
DWELL_SECONDS = 2.0
DWELL_RETURN_SECONDS = 1.0
# Fingertip movement tolerance grows between these radii in camera pixels at UI_W width.
DWELL_START_RADIUS = 20
DWELL_END_RADIUS = 30
HAND_CONNECTIONS = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8),
                    (5, 9), (9, 10), (10, 11), (11, 12), (9, 13), (13, 14), (14, 15),
                    (15, 16), (13, 17), (17, 18), (18, 19), (19, 20), (0, 17)]


class OneEuro:
    """One Euro filter: smooth when slow, responsive when fast."""

    def __init__(self, min_cutoff=1.5, beta=0.02, d_cutoff=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.x = self.dx = self.t = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x, t):
        if self.t is None:
            self.x, self.dx, self.t = x, np.zeros_like(x), t
            return x
        dt = max(t - self.t, 1e-3)
        self.t = t
        a_d = self._alpha(self.d_cutoff, dt)
        self.dx = a_d * (x - self.x) / dt + (1 - a_d) * self.dx
        cutoff = self.min_cutoff + self.beta * float(np.linalg.norm(self.dx))
        a = self._alpha(cutoff, dt)
        self.x = a * x + (1 - a) * self.x
        return self.x


class DwellTracker:
    """Track a steady hold and preserve its progress during brief interruptions."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor = self.started = None
        self.progress = 0.0
        self.interrupted = None  # saved anchor, progress, and return deadline

    @staticmethod
    def _within_radius(fingertip, anchor, progress):
        radius = DWELL_START_RADIUS + (DWELL_END_RADIUS - DWELL_START_RADIUS) * progress
        return fingertip is not None and math.dist(fingertip, anchor) <= radius

    def update(self, fingertip, now):
        """Return the active hold's progress and whether it just completed."""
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
                completed = self.progress < 1.0 and progress == 1.0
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


def draw_pin(img, xy, color, k):
    p = round(xy[0]), round(xy[1])
    cv2.drawMarker(img, p, color, cv2.MARKER_TILTED_CROSS, px(36, k), px(2, k), cv2.LINE_AA)
    cv2.circle(img, p, px(14, k), color, px(2, k))


def draw_cursor(img, xy, color, progress, k):
    p = round(xy[0]), round(xy[1])
    cv2.circle(img, p, px(18, k), color, -1)
    cv2.circle(img, p, px(26, k), (255, 255, 255), px(2, k))
    if progress > 0:
        radius = px(32, k)
        stroke = px(8, k)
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


def load_map(path, meta=None):
    """Read the map image to project; a grey map_server image is recoloured for projection."""
    img = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise SystemExit(f"Cannot read map image: {path}")
    if img.ndim == 2:
        return map_to_bgr(img, meta)
    return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR) if img.shape[2] == 4 else img


def fmt_m(xy):
    return f"({xy[0]:.2f} m, {xy[1]:.2f} m)"


def main():
    ap = argparse.ArgumentParser()
    camera_source = ap.add_mutually_exclusive_group()
    camera_source.add_argument("--camera", type=int, default=0, help="local camera index (default 0)")
    camera_source.add_argument("--camera-url", metavar="URL", help="network video stream URL")
    ap.add_argument("--list", action="store_true", help="list working cameras and exit")
    map_source = ap.add_mutually_exclusive_group()
    map_source.add_argument("--map", help="map image to project (default: DogCast-map-ArUco.png)")
    map_source.add_argument("--map-yaml", help="map_server yaml (e.g. mymap.yaml): goals in metres")
    map_source.add_argument("--map-url", help="LiDAR map HTTP snapshot URL (fixed map coordinates)")
    ap.add_argument("--map-interval", type=float, default=5.0, metavar="SECONDS",
                    help="refresh the LiDAR background every SECONDS (default 5)")
    ap.add_argument("--map-bounds", type=float, nargs=4, default=DEFAULT_BOUNDS,
                    metavar=("XMIN", "YMIN", "XMAX", "YMAX"),
                    help="--map-url viewport in map metres, as given to lidar_map_publisher.py")
    ap.add_argument("--map-resolution", type=float, default=DEFAULT_RESOLUTION, metavar="M",
                    help="--map-url metres per pixel, as given to lidar_map_publisher.py")
    ap.add_argument("--send", default="print",
                    help="where confirmed goals go: print | udp://HOST:PORT | ros2")
    args = ap.parse_args()
    if not math.isfinite(args.map_interval) or args.map_interval <= 0:
        ap.error("--map-interval must be a positive, finite number")
    xmin, ymin, xmax, ymax = args.map_bounds
    if (not all(math.isfinite(v) for v in [*args.map_bounds, args.map_resolution])
            or xmax <= xmin or ymax <= ymin or args.map_resolution <= 0):
        ap.error("--map-bounds must increase and --map-resolution must be positive")
    if args.list:
        print("Working cameras:", list_cameras() or "none")
        return
    meta = None  # map pixels -> metres; without it goals stay in map pixels
    if args.map_url:
        try:
            initial_map = fetch_snapshot(args.map_url)
        except (OSError, ValueError, HTTPException, cv2.error) as exc:
            ap.error(f"cannot open LiDAR snapshot: {exc}")
        pm = ProjectedMap(initial_map, live=True)
        meta = meta_from_bounds(args.map_bounds, args.map_resolution)
        if (pm.w, pm.h) != (meta.width, meta.height):
            print(f"warning: the LiDAR map is {pm.w}x{pm.h} px but --map-bounds and "
                  f"--map-resolution describe {meta.width}x{meta.height} px. Pass the values "
                  "given to lidar_map_publisher.py. Goals stay in map pixels.")
            meta = None
    else:
        meta = load_map_yaml(args.map_yaml) if args.map_yaml else None
        map_path = args.map or (meta.image_path if meta else DEFAULT_MAP)
        is_dogcast_map = os.path.realpath(map_path) == os.path.realpath(DEFAULT_MAP)
        pm = ProjectedMap(load_map(map_path, meta), replace_embedded_markers=is_dogcast_map)
        if meta and (pm.w, pm.h) != (meta.width, meta.height):
            raise SystemExit(f"{map_path} is {pm.w}x{pm.h} px but {args.map_yaml} describes "
                             f"{meta.width}x{meta.height} px")
    sink = make_sink(args.send)
    if meta is None and args.send != "print":
        print("warning: the map has no metres, so goals will not be sent")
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
        if args.map_url:
            snapshots = MapSnapshots(args.map_url, args.map_interval, initial_map.shape)
            resources.callback(snapshots.close)
        resources.callback(cv2.destroyAllWindows)
        run_projection(args, pm, meta, sink, landmarker, snapshots, resources)


def run_projection(args, pm, meta, sink, landmarker, snapshots, resources):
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
    pins = []  # map pixels, in placement order
    confirmed_pin_count = 0
    toast = ("", 0.0, (255, 255, 255))
    cursor = None  # camera-frame pixels, set by the first pointing gesture
    raw2map = None  # camera pixel -> map pixel; kept while a hand hides the markers
    mirror, fullscreen = False, False
    t0 = last = time.monotonic()
    fps = 0.0
    camera_size = None

    while True:
        ok, frame = cap.read()
        if not ok:
            if args.camera_url:
                print("Camera stream ended. Check the connection and restart DogCast.")
            break
        if snapshots is not None:
            image = snapshots.take()
            if image is not None:
                pm.update_image(image)
        h, w = frame.shape[:2]
        s = w / UI_W  # overlay scale
        found = pm.locate(frame)  # before mirroring: a mirrored marker is unreadable
        map_seen = found is not None
        if map_seen:
            raw2map = found
        cam2map = raw2map  # shown pixel -> map pixel
        if mirror:
            frame = cv2.flip(frame, 1)
            if raw2map is not None:
                cam2map = raw2map @ np.array([[-1, 0, w - 1], [0, 1, 0], [0, 0, 1.0]])
        if camera_size != (w, h):
            camera_size = (w, h)
            cv2.resizeWindow("camera", UI_W, UI_W * h // w)
        now = time.monotonic()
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
            raw_gesture = G.classify(lm)
            gesture, entered = tracker.update(raw_gesture)
            if raw_gesture == gesture == G.POINT:
                # filtered in UI_W units so the tuning holds at any camera resolution
                cursor = filt(tip_px / s, now) * s
                pointing_tip = tip_px / s
            else:
                filt.t = None
        else:
            filt.t = None  # re-init filter when hand reappears
            gesture = G.NONE
            tracker.update(G.NONE)

        uv = warp(cam2map, [cursor])[0] if cursor is not None and cam2map is not None else None
        on_map = uv is not None and pm.inside(uv)
        progress, pinned = dwell.update(pointing_tip if on_map else None, now)
        if pinned:
            pins.append((float(uv[0]), float(uv[1])))
            where = fmt_m(meta.px_to_world(*uv)) if meta else f"map px ({uv[0]:.0f}, {uv[1]:.0f})"
            toast = (f"GOAL PINNED {where}", now, BLUE)
        if entered:
            if gesture in (G.THUMBS_DOWN, G.THUMBS_UP):
                dwell.reset()
            if gesture == G.THUMBS_DOWN:
                pins.clear()
                confirmed_pin_count = 0
                toast = ("GOALS CLEARED", now, (0, 0, 255))
                sink.clear()
            elif gesture == G.THUMBS_UP:
                confirmed_pin_count = len(pins)
                toast = (f"CONFIRMED {confirmed_pin_count} goal(s)" if pins else "NO GOAL TO CONFIRM",
                         now, GREEN)
                print("goals (map px):", [(round(u, 1), round(v, 1)) for u, v in pins])
                if meta and pins:
                    goals_m = [meta.px_to_world(u, v) for u, v in pins]
                    print("goals (map m):", [(round(x, 2), round(y, 2)) for x, y in goals_m])
                    sink.send_goals(goals_m)
            print("gesture:", gesture)
        for st in sink.poll_status():
            print("robot:", st)
            toast = (f"ROBOT: {st.get('state')}", now, (255, 255, 255))

        fps = 0.9 * fps + 0.1 / max(now - last, 1e-3)
        last = now

        # Camera view: the recognised map outline, the pins and the cursor, in camera pixels.
        color = GESTURE_COLOR[gesture]
        show_cursor = cursor is not None and raw_gesture == gesture and gesture in (G.POINT, G.FIST)
        if show_cursor:
            cv2.circle(frame, pts[INDEX_TIP], px(10, s), color, -1)
            draw_cursor(frame, cursor, color, progress, s)
        if cam2map is not None:
            map2cam = np.linalg.inv(cam2map)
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
            draw_cursor(overlay, warp(pm.from_map, [uv])[0] - offset, color, progress, k)
        for i, xy in enumerate(warp(pm.from_map, pins)):
            draw_pin(overlay, xy - offset, GREEN if i < confirmed_pin_count else BLUE, k)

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
                cursor = raw2map = None  # the old camera's pixels mean nothing in the new one
                filt.t = None
                tracker = G.GestureTracker()
                dwell.reset()
                print("Switched to camera", cam_index)
        if key == ord("m"):
            mirror = not mirror
            if cursor is not None:
                cursor[0] = w - 1 - cursor[0]
            filt.t = None
            dwell.reset()
        if key == ord("f"):
            fullscreen = not fullscreen
            cv2.setWindowProperty("projection", cv2.WND_PROP_FULLSCREEN,
                                  cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL)


if __name__ == "__main__":
    main()
