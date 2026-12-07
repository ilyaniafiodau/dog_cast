"""A map projected between four corner markers, and its recognition in a camera image.

The projector shows ProjectedMap.canvas. A camera that sees the projection finds the ArUco
markers, which gives the transform from camera pixels to map pixels. Map pixels are
continuous: (0, 0) is the top-left corner of the map image and (w, h) its bottom-right.
Project an image: python projected_map.py IMAGE
Self-check: python projected_map.py
"""
import argparse

import cv2
import numpy as np

PROJ_W, PROJ_H = 1280, 720  # projected image, pixels
MARKER, QUIET = 120, 20     # marker side and the white margin around it
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
_params = cv2.aruco.DetectorParameters()
_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
DETECTOR = cv2.aruco.ArucoDetector(DICT, _params)


def warp(H, pts):
    """Apply a 3x3 transform to (x, y) points; returns an (N, 2) array."""
    if len(pts) == 0:
        return np.empty((0, 2))
    return cv2.perspectiveTransform(np.float64(pts).reshape(-1, 1, 2), H).reshape(-1, 2)


def _marker_corners(image, marker_ids):
    corners, ids, _ = DETECTOR.detectMarkers(image)
    return {} if ids is None else {int(i): c.reshape(4, 2) for i, c in zip(ids.ravel(), corners)
                                   if int(i) in marker_ids}


class ProjectedMap:
    def __init__(self, map_img, *, replace_embedded_markers=False, live=False):
        """map_img: the map as a BGR image."""
        self.h, self.w = map_img.shape[:2]
        embedded = {} if live else _marker_corners(map_img, range(4))
        if len(embedded) == 4 and not replace_embedded_markers:
            self.canvas = map_img.copy()
            self.map_rect = (0, 0, self.w, self.h)
            self.marker_pts = embedded
            # Map coordinates start at the outer edge of the first pixel.
            self.to_map = np.array([[1, 0, 0.5], [0, 1, 0.5], [0, 0, 1]])
            self.from_map = np.linalg.inv(self.to_map)
            return

        if replace_embedded_markers and embedded:
            map_img = map_img.copy()
            for corners in embedded.values():
                pixels = np.rint(corners).astype(np.int32)
                x, y, width, height = cv2.boundingRect(pixels)
                margin = round(min(width, height) / 5)  # include DogCast's white marker border
                left, right = max(0, x - margin), x + width + margin
                top, bottom = max(0, y - margin), y + height + margin
                map_img[top:bottom, left:right] = 0

        pad = MARKER + 2 * QUIET
        self.canvas = np.zeros((PROJ_H, PROJ_W, 3), np.uint8)
        self.marker_pts = {}  # id -> its 4 corners on the canvas; ids 0..3 = TL, TR, BR, BL
        far_x, far_y = PROJ_W - QUIET - MARKER, PROJ_H - QUIET - MARKER
        for i, (x, y) in enumerate([(QUIET, QUIET), (far_x, QUIET), (far_x, far_y), (QUIET, far_y)]):
            self.canvas[y - QUIET:y + MARKER + QUIET, x - QUIET:x + MARKER + QUIET] = 255
            self.canvas[y:y + MARKER, x:x + MARKER] = \
                cv2.aruco.generateImageMarker(DICT, i, MARKER)[..., None]
            a, b = -0.5, MARKER - 0.5  # outer edges of the marker's first and last pixel
            self.marker_pts[i] = np.float64(
                [(x + a, y + a), (x + b, y + a), (x + b, y + b), (x + a, y + b)])
        # The map fills the space between the marker columns, keeping its aspect ratio.
        k = min((PROJ_W - 2 * pad) / self.w, PROJ_H / self.h)
        sw, sh = round(self.w * k), round(self.h * k)
        ox, oy = (PROJ_W - sw) // 2, (PROJ_H - sh) // 2
        self.map_rect = (ox, oy, sw, sh)
        self.update_image(map_img)
        self.to_map = np.array([[self.w / sw, 0, (0.5 - ox) * self.w / sw],
                                [0, self.h / sh, (0.5 - oy) * self.h / sh],
                                [0, 0, 1]])  # canvas pixel -> map pixel
        self.from_map = np.linalg.inv(self.to_map)

    def update_image(self, image):
        """Refresh the map inside the generated border, preserving calibration."""
        x, y, w, h = self.map_rect
        area = self.canvas[y:y + h, x:x + w]
        method = cv2.INTER_AREA if w < self.w else cv2.INTER_NEAREST
        cv2.resize(image, (w, h), dst=area, interpolation=method)

    def locate(self, frame, reference=None):
        """Recover the map, or verify its previous geometry with two visible tags."""
        seen = _marker_corners(frame, self.marker_pts)
        inlier_radius = max(3.0, frame.shape[1] * 0.006)
        if len(seen) >= 3:
            # Fit in camera pixels so the outlier threshold tracks the observed marker edges.
            canvas = np.concatenate([self.marker_pts[i] for i in seen])
            camera = np.concatenate(list(seen.values()))
            H, inliers = cv2.findHomography(canvas, camera, cv2.RANSAC, inlier_radius)
            if H is not None and np.count_nonzero(inliers.reshape(-1, 4).sum(axis=1) >= 3) >= 3:
                try:
                    return self.to_map @ np.linalg.inv(H)
                except np.linalg.LinAlgError:
                    pass

        # A partially covered projection can confirm the old transform without fitting a new one.
        if reference is not None and len(seen) >= 2:
            map_to_camera = np.linalg.inv(reference) @ self.to_map
            agreeing = 0
            for marker_id, observed in seen.items():
                expected = warp(map_to_camera, self.marker_pts[marker_id])
                errors = np.linalg.norm(expected - observed, axis=1)
                agreeing += np.count_nonzero(errors <= inlier_radius) >= 3
            if agreeing >= 2:
                return reference
        return None

    def inside(self, uv):
        return 0 <= uv[0] < self.w and 0 <= uv[1] < self.h


class StableCalibration:
    """Smooth small marker variations and require three agreeing frames for a large change."""

    def __init__(self, width, height):
        self.map_corners = np.float32([(0, 0), (width, 0), (width, height), (0, height)])
        self.reset()

    def reset(self):
        self.transform = self.corners = self.candidate = None
        self.agreement = 0

    @staticmethod
    def within_shift(a, b, tolerance):
        return np.linalg.norm(a - b, axis=1).max() <= tolerance

    def update(self, found, width):
        """Return whether this frame tracked the map and whether the geometry changed."""
        if found is None:
            self.agreement = 0
            return False, False
        try:
            corners = warp(np.linalg.inv(found), self.map_corners).astype(np.float32)
        except np.linalg.LinAlgError:
            self.agreement = 0
            return False, False
        if not np.isfinite(corners).all() or not cv2.isContourConvex(corners):
            self.agreement = 0
            return False, False

        tolerance = width * 0.025
        changed = self.corners is None or not self.within_shift(self.corners, corners, tolerance)
        if changed and self.corners is not None:
            if self.agreement and self.within_shift(self.candidate, corners, tolerance):
                self.agreement += 1
            else:
                self.candidate, self.agreement = corners, 1
            if self.agreement < 3:
                return False, False

        smoothed = corners if changed else 0.65 * self.corners + 0.35 * corners
        self.corners = smoothed
        self.transform = cv2.getPerspectiveTransform(smoothed, self.map_corners)
        self.agreement = 0
        return True, changed


def _selfcheck():
    pm = ProjectedMap(np.full((300, 400, 3), 200, np.uint8))
    # A camera sees the whole projection as a tilted quad inside a 640x480 frame.
    quad = np.float32([(90, 60), (560, 40), (600, 430), (50, 400)])
    P = cv2.getPerspectiveTransform(
        np.float32([(0, 0), (PROJ_W, 0), (PROJ_W, PROJ_H), (0, PROJ_H)]), quad)
    frame = cv2.warpPerspective(pm.canvas, P, (640, 480))
    points = [(0, 0), (400, 300), (200, 150), (37, 251)]
    seen_at = warp(P, warp(pm.from_map, points))  # where those map points land in the camera

    def worst_error(img):
        return np.abs(warp(pm.locate(img), seen_at) - points).max()

    assert worst_error(frame) < 1, "map points recovered to within a map pixel"
    frame[300:, :300] = 0  # a hand hides the bottom-left marker
    assert worst_error(frame) < 1, "still works with three markers"
    reference = pm.locate(frame)
    frame[:, :300] = 0  # ... and the top-left one
    assert pm.locate(frame) is None, "two markers cannot initialize calibration"
    assert pm.locate(frame, reference) is reference, "two matching markers can verify calibration"
    moved = cv2.warpAffine(frame, np.float32([[1, 0, 25], [0, 1, 0]]), (640, 480))
    assert pm.locate(moved, reference) is None, "two displaced markers cannot verify calibration"
    print("projected_map self-check ok")


def main():
    parser = argparse.ArgumentParser(description="Project an image with ArUco corner markers.")
    parser.add_argument("image", nargs="?", help="image to display (omit to run the self-check)")
    args = parser.parse_args()
    if args.image is None:
        _selfcheck()
        return

    image = cv2.imread(args.image)
    if image is None:
        parser.error(f"Cannot read image: {args.image}")

    canvas = ProjectedMap(image).canvas
    window = "projection"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    try:
        cv2.imshow(window, canvas)
        cv2.resizeWindow(window, canvas.shape[1] // 2, canvas.shape[0] // 2)
        while True:
            key = cv2.waitKey(25) & 0xFF
            if key in (ord("q"), 27) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) == 0:
                break
            if key == ord("f"):
                fullscreen = cv2.getWindowProperty(window, cv2.WND_PROP_FULLSCREEN)
                mode = cv2.WINDOW_NORMAL if fullscreen == cv2.WINDOW_FULLSCREEN else cv2.WINDOW_FULLSCREEN
                cv2.setWindowProperty(window, cv2.WND_PROP_FULLSCREEN, mode)
    finally:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
