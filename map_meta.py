"""ROS map_server maps (.yaml + .pgm): map pixels <-> metres in the map frame.

Map pixels are continuous, as in projected_map: (0, 0) is the top-left corner of the image
and (width, height) its bottom-right. The yaml origin is the pose of the image's
bottom-left corner in the map frame, so
    x = origin_x + u * res,   y = origin_y + (height - v) * res    (when origin yaw is 0).
Self-check: python map_meta.py
"""
import math
import os
from dataclasses import dataclass

import cv2
import numpy as np
import yaml


@dataclass
class MapMeta:
    resolution: float  # metres per pixel
    origin_x: float
    origin_y: float
    origin_yaw: float  # radians
    width: int  # pixels
    height: int
    image_path: str = ""
    free_thresh: float = 0.196  # map_server: occupancy p = (255 - v) / 255 (negate: 0)
    occupied_thresh: float = 0.65
    negate: int = 0

    def px_to_world(self, u, v):
        """Map pixel (u, v) -> (x, y) metres in the map frame."""
        dx, dy = u * self.resolution, (self.height - v) * self.resolution
        c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        return self.origin_x + c * dx - s * dy, self.origin_y + s * dx + c * dy

    def world_to_px(self, x, y):
        """(x, y) metres in the map frame -> map pixel (u, v)."""
        x, y = x - self.origin_x, y - self.origin_y
        c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        dx, dy = c * x + s * y, -s * x + c * y
        return dx / self.resolution, self.height - dy / self.resolution


def load_map_yaml(path):
    """Read a map_server yaml; the image path is resolved relative to the yaml."""
    with open(path) as f:
        doc = yaml.safe_load(f)
    try:
        here = os.path.dirname(os.path.abspath(path))
        image = os.path.join(here, doc["image"])
        if not os.path.exists(image):
            # map_saver often writes an absolute path from the robot or VM
            # (e.g. /home/yahboom/...); use the file of that name beside the yaml.
            image = os.path.join(here, os.path.basename(doc["image"]))
        res = float(doc["resolution"])
        ox, oy, oyaw = (float(a) for a in doc["origin"])
    except (KeyError, TypeError, ValueError) as e:
        raise SystemExit(f"Bad map yaml {path}: {e!r}")
    img = cv2.imread(image, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise SystemExit(f"Cannot read map image {image} (from {path})")
    h, w = img.shape[:2]
    return MapMeta(res, ox, oy, oyaw, w, h, image,
                   float(doc.get("free_thresh", 0.196)), float(doc.get("occupied_thresh", 0.65)),
                   int(doc.get("negate", 0)))


def meta_from_bounds(bounds, resolution):
    """The image lidar_map_publisher.py renders for a fixed viewport, as a MapMeta.
    Its pixel row v is at y = ymax - v * resolution, and its size is rounded up."""
    xmin, ymin, xmax, ymax = bounds
    w = math.ceil((xmax - xmin) / resolution)
    h = math.ceil((ymax - ymin) / resolution)
    return MapMeta(resolution, xmin, ymax - h * resolution, 0.0, w, h)


def map_to_bgr(img, meta=None):
    """A map_server grey image -> BGR for projection: free white, occupied black,
    unknown dark grey (so the unexplored area does not glare on the wall).
    Classified like map_server does, so it also works for Cartographer's continuous grey
    maps (cartographer_pbstream_to_ros_map), not only map_saver's 0/205/254."""
    if img.ndim == 3:
        return img
    m = meta or MapMeta(0.05, 0, 0, 0, img.shape[1], img.shape[0])
    p = img.astype(np.float32) / 255.0
    if not m.negate:
        p = 1.0 - p  # dark = occupied
    out = np.full(img.shape, 60, np.uint8)  # unknown
    out[p < m.free_thresh] = 255
    out[p > m.occupied_thresh] = 0
    return cv2.cvtColor(out, cv2.COLOR_GRAY2BGR)


def write_test_map(stem):
    """A 6 x 4 m room with a box inside, 0.05 m/px, origin (-1.0, -0.5): stem.pgm + stem.yaml."""
    res, w, h = 0.05, 140, 100  # 7 x 5 m image incl. unknown border
    img = np.full((h, w), 205, np.uint8)
    img[10:90, 10:130] = 254  # room interior
    cv2.rectangle(img, (10, 10), (129, 89), 0, 2)  # walls
    cv2.rectangle(img, (80, 30), (95, 45), 0, -1)  # box
    cv2.imwrite(stem + ".pgm", img)
    with open(stem + ".yaml", "w") as f:
        f.write(f"image: {os.path.basename(stem)}.pgm\nresolution: {res}\n"
                "origin: [-1.0, -0.5, 0.0]\nnegate: 0\noccupied_thresh: 0.65\n"
                "free_thresh: 0.196\n")


def _selfcheck():
    m = MapMeta(0.05, -1.0, -0.5, 0.0, 140, 100)
    assert np.allclose(m.px_to_world(0, 100), (-1.0, -0.5)), "bottom-left corner is the origin"
    assert np.allclose(m.px_to_world(140, 0), (-1.0 + 7.0, -0.5 + 5.0)), "top-right corner"
    assert np.allclose(m.px_to_world(20, 100), (0.0, -0.5)), "u grows with x"
    assert np.allclose(m.px_to_world(0, 90), (-1.0, 0.0)), "v grows against y"
    r = MapMeta(0.1, 2.0, 3.0, math.pi / 2, 50, 40)
    assert np.allclose(r.px_to_world(10, 40), (2.0, 4.0)), "yaw rotates the image about the origin"
    for meta in (m, r):
        for uv in [(0, 0), (12.5, 77.25), (139, 1)]:
            assert np.allclose(meta.world_to_px(*meta.px_to_world(*uv)), uv), "round trip"
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        write_test_map(os.path.join(d, "t"))
        loaded = load_map_yaml(os.path.join(d, "t.yaml"))
        assert (loaded.width, loaded.height, loaded.resolution) == (140, 100, 0.05)
        assert np.allclose((loaded.origin_x, loaded.origin_y), (-1.0, -0.5))
    v = meta_from_bounds((-10, -7.5, 10, 7.5), 0.05)
    assert (v.width, v.height) == (400, 300), "the publisher's default viewport"
    assert np.allclose(v.px_to_world(0, 0), (-10, 7.5)), "top-left is (xmin, ymax)"
    assert np.allclose(v.px_to_world(200, 150), (0, 0)), "centre of the default viewport"
    grey = np.uint8([[254, 205, 0, 230, 100, 60]])  # map_saver values + Cartographer greys
    assert map_to_bgr(grey)[0, :, 0].tolist() == [255, 60, 0, 255, 60, 0], "map_server classes"
    print("map_meta self-check ok")


if __name__ == "__main__":
    _selfcheck()
