"""Access the DogCast map and navigation service through an SSH port forward."""
from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPException
from uuid import uuid4
from xml.parsers.expat import ExpatError
from xmlrpc.client import Error, Fault, ServerProxy, Transport

import cv2
import numpy as np


class TimedTransport(Transport):
    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = 3
        return conn


class NavigationClient:
    def __init__(self, url):
        self.url = url
        self.session = self.frame = None
        self.batch = self.future = None
        self.worker = ThreadPoolExecutor(max_workers=1)

    def connect(self):
        return ServerProxy(self.url, transport=TimedTransport(use_builtin_types=True))

    def snapshot(self):
        with self.connect() as server:
            session, frame, png = server.snapshot()
        if self.session is not None and (session, frame) != (self.session, self.frame):
            raise ValueError("navigation map changed. Restart DogCast and select new pins.")
        image = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError("invalid navigation map image")
        self.session, self.frame = session, frame
        return image

    def _submit(self, token, pins):
        with self.connect() as server:
            return server.submit(self.session, self.frame, token, pins)

    def confirm(self, pins):
        if self.future is not None:
            return
        if self.batch is None:
            self.batch = (uuid4().hex, list(pins))
        self.future = self.worker.submit(self._submit, *self.batch)

    def poll(self):
        """Return (number acknowledged, message) when a submission finishes."""
        if self.future is None or not self.future.done():
            return None
        future, self.future = self.future, None
        try:
            message = future.result()
        except Fault as exc:
            self.batch = None
            return 0, exc.faultString
        except (OSError, HTTPException, Error, ExpatError) as exc:
            # The robot might have received the request. Retry with the identical ID.
            print(f"Navigation connection: {exc}", flush=True)
            return 0, "Receipt unknown. Thumbs up to retry the same pins."
        count = len(self.batch[1])
        self.batch = None
        return count, message

    def close(self):
        self.worker.shutdown(wait=True)
