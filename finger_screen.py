"""Point at a map on the laptop screen with the laptop webcam: DogCast without a projector.

finger_cursor.py needs a camera that sees the projected map and its four ArUco markers, so
the fingertip lands on the map point it covers. A laptop webcam faces the user instead. Here
the map is drawn on the screen, and a box in the middle of the mirrored camera image stands
for the whole map, like an air mouse. Gestures, dwell, confirmation and goal sending are
those of finger_cursor.py. Use this to test the pipeline (pins -> metres -> robot); its
pointing accuracy says nothing about the projected interface.

Usage: finger_screen.py [--camera N] [--map IMAGE | --map-yaml YAML | --map-url SNAPSHOT_URL]
                        [--map-bounds XMIN YMIN XMAX YMAX] [--map-resolution M]
                        [--map-interval SECONDS] [--active X0 Y0 X1 Y1]
                        [--send print|udp://HOST:PORT|ros2]
Keys: q/ESC quit, f fullscreen, m mirror.
Gestures: point=move, hold 2 s=pin, fist=freeze cursor, thumbs-down=clear, thumbs-up=confirm.
Self-check: finger_screen.py --selfcheck
"""
import argparse
from contextlib import ExitStack
from http.client import HTTPException
import math
import os
import time

import cv2
import numpy as np

import gestures as G
from finger_cursor import (BLUE, DEFAULT_MAP, FONT, GESTURE_COLOR, GREEN, GREY,
                           HAND_CONNECTIONS, INDEX_TIP, MODEL, UI_W, DwellTracker, OneEuro,
                           draw_cursor, draw_pin, fmt_m, load_map, open_camera, px)
from goal_link import make_sink
from lidar_map_publisher import DEFAULT_BOUNDS, DEFAULT_RESOLUTION
from map_meta import load_map_yaml, meta_from_bounds
from map_snapshots import MapSnapshots, fetch_snapshot

DEFAULT_ACTIVE = (0.2, 0.15, 0.8, 0.75)  # x0, y0, x1, y1 of the camera image, normalized
VIEW_W, VIEW_H = 1100, 760  # largest map view on screen, pixels
PANEL_W = 360  # side panel with the camera view and status
WHITE = (255, 255, 255)


def camera_to_map(xy, frame_size, active, map_size):
    """Camera pixel (as shown) -> map pixel. The active box spans the whole map; points
    outside it land outside the map."""
    (x, y), (w, h), (x0, y0, x1, y1), (mw, mh) = xy, frame_size, active, map_size
    return np.array([(x / w - x0) / (x1 - x0) * mw, (y / h - y0) / (y1 - y0) * mh])


def inside(uv, map_size):
    return 0 <= uv[0] < map_size[0] and 0 <= uv[1] < map_size[1]


def mirror_x(xy, width):
    """The same point after the image is flipped left-right."""
    return np.array([width - 1 - xy[0], xy[1]])


def open_map(args, ap):
    """The map image and its metres (or None), as finger_cursor.py builds them."""
    if args.map_url:
        try:
            image = fetch_snapshot(args.map_url)
        except (OSError, ValueError, HTTPException, cv2.error) as exc:
            ap.error(f"cannot open LiDAR snapshot: {exc}")
        meta = meta_from_bounds(args.map_bounds, args.map_resolution)
        if image.shape[1::-1] != (meta.width, meta.height):
            print(f"warning: the LiDAR map is {image.shape[1]}x{image.shape[0]} px but "
                  f"--map-bounds and --map-resolution describe {meta.width}x{meta.height} px. "
                  "Pass the values given to lidar_map_publisher.py. Goals stay in map pixels.")
            meta = None
        return image, meta
    meta = load_map_yaml(args.map_yaml) if args.map_yaml else None
    path = args.map or (meta.image_path if meta else DEFAULT_MAP)
    image = load_map(path, meta)
    if meta and image.shape[1::-1] != (meta.width, meta.height):
        raise SystemExit(f"{path} is {image.shape[1]}x{image.shape[0]} px but {args.map_yaml} "
                         f"describes {meta.width}x{meta.height} px")
    return image, meta


class MapView:
    """The map scaled up to fit the screen; map pixel <-> view pixel."""

    def __init__(self, image):
        self.mh, self.mw = image.shape[:2]
        self.k = min(VIEW_W / self.mw, VIEW_H / self.mh)
        self.size = (round(self.mw * self.k), round(self.mh * self.k))
        self.update(image)

    def update(self, image):
        method = cv2.INTER_NEAREST if self.k >= 1 else cv2.INTER_AREA
        self.base = cv2.resize(image, self.size, interpolation=method)

    def to_view(self, uv):
        return np.asarray(uv, float) * self.k


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--selfcheck", action="store_true", help="run the self-check and exit")
    ap.add_argument("--camera", type=int, default=0, help="laptop camera index (default 0)")
    map_source = ap.add_mutually_exclusive_group()
    map_source.add_argument("--map", help="map image (default: DogCast-map-ArUco.png)")
    map_source.add_argument("--map-yaml", help="map_server yaml (e.g. mymap.yaml): goals in metres")
    map_source.add_argument("--map-url", help="LiDAR map HTTP snapshot URL (fixed map coordinates)")
    ap.add_argument("--map-interval", type=float, default=5.0, metavar="SECONDS",
                    help="refresh the LiDAR map every SECONDS (default 5)")
    ap.add_argument("--map-bounds", type=float, nargs=4, default=DEFAULT_BOUNDS,
                    metavar=("XMIN", "YMIN", "XMAX", "YMAX"),
                    help="--map-url viewport in map metres, as given to lidar_map_publisher.py")
    ap.add_argument("--map-resolution", type=float, default=DEFAULT_RESOLUTION, metavar="M",
                    help="--map-url metres per pixel, as given to lidar_map_publisher.py")
    ap.add_argument("--active", type=float, nargs=4, default=DEFAULT_ACTIVE,
                    metavar=("X0", "Y0", "X1", "Y1"),
                    help="camera box that spans the map, as fractions of the image "
                         f"(default {' '.join(map(str, DEFAULT_ACTIVE))})")
    ap.add_argument("--send", default="print",
                    help="where confirmed goals go: print | udp://HOST:PORT | ros2")
    args = ap.parse_args()
    if args.selfcheck:
        _selfcheck()
        return
    if not math.isfinite(args.map_interval) or args.map_interval <= 0:
        ap.error("--map-interval must be a positive, finite number")
    xmin, ymin, xmax, ymax = args.map_bounds
    if (not all(math.isfinite(v) for v in [*args.map_bounds, args.map_resolution])
            or xmax <= xmin or ymax <= ymin or args.map_resolution <= 0):
        ap.error("--map-bounds must increase and --map-resolution must be positive")
    x0, y0, x1, y1 = args.active
    if not (0 <= x0 < x1 <= 1 and 0 <= y0 < y1 <= 1):
        ap.error("--active needs 0 <= X0 < X1 <= 1 and 0 <= Y0 < Y1 <= 1")

    image, meta = open_map(args, ap)
    sink = make_sink(args.send)
    if meta is None and args.send != "print":
        print("warning: the map has no metres, so goals will not be sent")
    if not os.path.exists(MODEL):
        raise SystemExit(f"Missing model file: {MODEL}")
    from mediapipe.tasks import python as mp_python
    from mediapipe.tasks.python import vision
    options = vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=MODEL),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=1,
    )
    with ExitStack() as resources:
        landmarker = resources.enter_context(vision.HandLandmarker.create_from_options(options))
        snapshots = None
        if args.map_url:
            snapshots = MapSnapshots(args.map_url, args.map_interval, image.shape)
            resources.callback(snapshots.close)
        cap = open_camera(args.camera)
        if cap is None:
            raise SystemExit(f"Cannot open camera {args.camera}.")
        resources.callback(cap.release)
        resources.callback(cv2.destroyAllWindows)
        run(args, MapView(image), meta, sink, landmarker, snapshots, cap)


def run(args, view, meta, sink, landmarker, snapshots, cap):
    import mediapipe as mp
    map_size = (view.mw, view.mh)
    cv2.namedWindow("map", cv2.WINDOW_NORMAL)
    filt, tracker, dwell = OneEuro(), G.GestureTracker(), DwellTracker()
    pins = []  # map pixels, in placement order
    confirmed_pin_count = 0
    toast = ("", 0.0, WHITE)
    robot = "-"  # last status from the robot
    cursor = None  # shown camera pixels
    mirror, fullscreen = True, False
    t0 = last = time.monotonic()
    fps = 0.0

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if snapshots is not None:
            update = snapshots.take()
            if update is not None:
                view.update(update)
        if mirror:
            frame = cv2.flip(frame, 1)
        h, w = frame.shape[:2]
        s = w / UI_W  # overlay scale
        now = time.monotonic()
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        res = landmarker.detect_for_video(
            mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), int((now - t0) * 1000))

        entered, pointing_tip, raw_gesture = False, None, G.NONE
        if res.hand_landmarks:
            lm = res.hand_landmarks[0]
            pts = [(int(p.x * w), int(p.y * h)) for p in lm]
            for a, b in HAND_CONNECTIONS:
                cv2.line(frame, pts[a], pts[b], (0, 255, 0), 2)
            tip_px = np.array([lm[INDEX_TIP].x * w, lm[INDEX_TIP].y * h])
            raw_gesture = G.classify(lm)
            gesture, entered = tracker.update(raw_gesture)
            if raw_gesture == gesture == G.POINT:
                cursor = filt(tip_px / s, now) * s  # filtered in UI_W units, as finger_cursor
                pointing_tip = tip_px / s
            else:
                filt.t = None
        else:
            filt.t = None
            gesture = G.NONE
            tracker.update(G.NONE)

        uv = camera_to_map(cursor, (w, h), args.active, map_size) if cursor is not None else None
        on_map = uv is not None and inside(uv, map_size)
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
            robot = f"{st.get('state')}: {st.get('detail', '')}"
            toast = (f"ROBOT: {st.get('state')}", now, WHITE)

        fps = 0.9 * fps + 0.1 / max(now - last, 1e-3)
        last = now

        # Map view: pins, and the cursor while it is on the map.
        color = GESTURE_COLOR[gesture]
        show_cursor = cursor is not None and raw_gesture == gesture and gesture in (G.POINT, G.FIST)
        board = view.base.copy()
        k = board.shape[1] / UI_W
        for i, uv_pin in enumerate(pins):
            draw_pin(board, view.to_view(uv_pin), GREEN if i < confirmed_pin_count else BLUE, k)
        if on_map and show_cursor:
            draw_cursor(board, view.to_view(uv), color, progress, k)

        # Camera view: the hand, the active box and the cursor.
        x0, y0, x1, y1 = args.active
        cv2.rectangle(frame, (int(x0 * w), int(y0 * h)), (int(x1 * w), int(y1 * h)),
                      (255, 200, 0), px(3, s))
        if show_cursor:
            draw_cursor(frame, cursor, color, progress, s)

        canvas = compose(board, frame, [
            (f"FPS {fps:.0f}  {'hand' if res.hand_landmarks else 'no hand'}", WHITE),
            (f"Gesture: {gesture}", color),
            (f"Pins: {len(pins)} ({confirmed_pin_count} confirmed)", WHITE),
            (f"Goals in: {'metres' if meta else 'map pixels (not sent)'}", WHITE),
            (f"Send: {args.send}", WHITE),
            (f"Robot: {robot}"[:40], WHITE),
        ])
        if now - toast[1] < 1.5:
            cv2.putText(canvas, toast[0], (20, canvas.shape[0] - 25), FONT, 0.9, toast[2], 2)
        if now - toast[1] < 0.25:  # brief flash border on every action
            cv2.rectangle(canvas, (0, 0), (canvas.shape[1] - 1, canvas.shape[0] - 1), toast[2], 8)
        cv2.imshow("map", canvas)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("m"):
            mirror = not mirror
            if cursor is not None:
                cursor = mirror_x(cursor, w)
            filt.t = None
            dwell.reset()
        if key == ord("f"):
            fullscreen = not fullscreen
            cv2.setWindowProperty("map", cv2.WND_PROP_FULLSCREEN,
                                  cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL)


def compose(board, frame, lines):
    """The map view with a side panel: the camera picture, then status lines."""
    cam_w = PANEL_W - 20
    cam = cv2.resize(frame, (cam_w, round(frame.shape[0] * cam_w / frame.shape[1])))
    height = max(board.shape[0], cam.shape[0] + 40 + 30 * len(lines) + 60)
    canvas = np.full((height, board.shape[1] + PANEL_W, 3), 40, np.uint8)
    canvas[:board.shape[0], :board.shape[1]] = board
    x = board.shape[1] + 10
    canvas[10:10 + cam.shape[0], x:x + cam_w] = cam
    y = cam.shape[0] + 45
    for text, color in lines:
        cv2.putText(canvas, text, (x, y), FONT, 0.6, color, 1, cv2.LINE_AA)
        y += 30
    cv2.putText(canvas, "q quit  f fullscreen  m mirror", (x, y + 10), FONT, 0.5, GREY, 1,
                cv2.LINE_AA)
    return canvas


def _selfcheck():
    frame, active, size = (640, 480), DEFAULT_ACTIVE, (140, 100)
    assert np.allclose(camera_to_map((128, 72), frame, active, size), (0, 0)), "box top-left"
    assert np.allclose(camera_to_map((512, 360), frame, active, size), (140, 100)), "bottom-right"
    assert np.allclose(camera_to_map((320, 216), frame, active, size), (70, 50)), "box centre"
    assert inside(camera_to_map((320, 216), frame, active, size), size)
    assert not inside(camera_to_map((20, 20), frame, active, size), size), "outside the box"
    assert not inside(camera_to_map((512, 360), frame, active, size), size), "far edge excluded"
    assert np.allclose(mirror_x(mirror_x((100.5, 7), 640), 640), (100.5, 7)), "mirror twice"
    assert np.allclose(mirror_x((0, 7), 640), (639, 7)), "left edge -> right edge"
    view = MapView(np.zeros((100, 140, 3), np.uint8))
    assert view.size[0] <= VIEW_W and view.size[1] <= VIEW_H and max(
        view.size[0] / VIEW_W, view.size[1] / VIEW_H) > 0.99, "fills the view"
    assert np.allclose(view.to_view((140, 100)), view.size, atol=1), "map corner -> view corner"
    canvas = compose(view.base, np.zeros((480, 640, 3), np.uint8), [("x", WHITE)] * 6)
    assert canvas.shape[1] == view.size[0] + PANEL_W
    print("finger_screen self-check ok")


if __name__ == "__main__":
    main()
