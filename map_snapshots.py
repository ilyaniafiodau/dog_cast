"""Read the latest LiDAR snapshot without blocking the camera loop."""
from http.client import HTTPException
from xml.parsers.expat import ExpatError
from xmlrpc.client import Error as RPCError
import logging
import threading
from urllib.request import urlopen

import cv2
import numpy as np


def fetch_snapshot(url):
    with urlopen(url, timeout=3) as response:
        data = response.read()
    if data:
        image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if image is not None:
            return image
    raise ValueError("the map endpoint did not return an image")


class MapSnapshots:
    def __init__(self, url, interval, shape, *, fetch=None):
        self.fetch = fetch or (lambda: fetch_snapshot(url))
        self.interval = interval
        self.shape = shape
        self._lock = threading.Lock()
        self._pending = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        last_error = None
        while not self._stop.wait(self.interval):
            try:
                image = self.fetch()
                if image.shape != self.shape:
                    raise ValueError("map size changed; use the fixed-viewport map publisher")
            except (OSError, ValueError, HTTPException, RPCError, ExpatError, cv2.error) as exc:
                if str(exc) != last_error:
                    logging.warning("Keeping previous LiDAR map: %s", exc)
                    last_error = str(exc)
                continue
            last_error = None
            with self._lock:
                self._pending = image

    def take(self):
        with self._lock:
            image, self._pending = self._pending, None
            return image

    def close(self):
        self._stop.set()
        self._thread.join(timeout=3.5)
