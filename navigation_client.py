"""Access the DogCast map and navigation service through an SSH port forward."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from http.client import HTTPException
import time
from uuid import uuid4
from xml.parsers.expat import ExpatError
from xmlrpc.client import Error, Fault, ServerProxy, Transport

import cv2
import numpy as np

ACTIVE_STATES = frozenset({"queued", "moving", "stopping", "returning"})
DELIVERED_STATES = ACTIVE_STATES | {"preview", "arrived"}
REQUEST_ERRORS = (OSError, HTTPException, Error, ExpatError)
POLL_INTERVAL = 0.4


class TimedTransport(Transport):
    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = 2
        return conn


@dataclass
class Batch:
    session: str
    frame: str
    pins: list
    token: str
    state: str | None = None


class NavigationClient:
    def __init__(self, url):
        self.url = url
        self.session = self.frame = None
        self.pose_sample = None
        self.batch = self.future = self.operation = None
        self.return_requested = False
        self.next_poll = 0.0
        self.last_report = None
        self.worker = ThreadPoolExecutor(max_workers=1)

    @property
    def busy(self):
        return bool(self.return_requested or (self.batch and
                    (self.batch.state is None or self.batch.state in ACTIVE_STATES)))

    @property
    def robot_marker(self):
        sample = self.pose_sample
        if sample is None:
            return None
        location, received_at = sample
        stale = received_at is None or time.monotonic() - received_at >= 1.5
        return location, stale

    def connect(self):
        return ServerProxy(self.url, transport=TimedTransport(use_builtin_types=True))

    def snapshot(self):
        with self.connect() as server:
            session, frame, png, location = server.projection()
        if self.session is not None and (session, frame) != (self.session, self.frame):
            self.pose_sample = None
            raise ValueError("navigation map changed. Restart DogCast and select new pins.")
        image = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError("invalid navigation map image")
        if location:
            self.pose_sample = (tuple(location), time.monotonic())
        elif self.pose_sample is not None:
            self.pose_sample = (self.pose_sample[0], None)
        self.session, self.frame = session, frame
        return image

    def initial_snapshot(self):
        announced = False
        while True:
            try:
                return self.snapshot()
            except Fault as exc:
                if exc.faultCode != 503:
                    raise
                if not announced:
                    print(f"Connected to the Pi. {exc.faultString}. "
                          "Waiting for the first occupancy grid (Ctrl-C to quit).", flush=True)
                    announced = True
                time.sleep(1.0)

    def request(self, operation, batch):
        with self.connect() as server:
            if operation == "submit":
                return server.submit(batch.session, batch.frame, batch.token, batch.pins)
            return getattr(server, operation)(batch.session, batch.token)

    def start_request(self, operation):
        self.operation = operation
        self.future = self.worker.submit(self.request, operation, self.batch)

    def confirm(self, pins):
        if self.future is not None or self.return_requested:
            return False
        if self.batch is None or not self.busy:
            self.batch = Batch(self.session, self.frame, list(pins), uuid4().hex)
        elif self.batch.state is not None:
            return False
        self.start_request("submit")
        return True

    def return_to_view(self):
        if self.batch is None or self.batch.state not in ACTIVE_STATES | {None, "arrived"}:
            return False
        if self.return_requested:
            return True
        self.return_requested = True
        self.next_poll = 0.0
        if self.future is None:
            self.start_request("return_home")
        return True

    def poll(self):
        """Return (newly acknowledged pins, state, message) when the route changes."""
        if self.future is None:
            if self.busy and time.monotonic() >= self.next_poll:
                if self.return_requested:
                    self.start_request("return_home")
                elif self.batch.state is not None:
                    self.start_request("status")
            return None
        if not self.future.done():
            return None

        operation = self.operation
        future, self.future = self.future, None
        self.next_poll = time.monotonic() + POLL_INTERVAL
        # The clear gesture owns the UI once requested, including if a submit was in flight.
        if self.return_requested and operation != "return_home":
            self.start_request("return_home")
            return None

        try:
            state, message = future.result()
        except Fault as exc:
            self.batch = None
            self.return_requested = False
            return 0, "failed", exc.faultString
        except REQUEST_ERRORS as exc:
            print(f"Navigation connection: {exc}", flush=True)
            if operation == "submit":
                return 0, "offline", "Receipt unknown. Thumbs up to retry these pins."
            return self.report(0, "offline", "Pi connection lost. Waiting for the service.")

        count = len(self.batch.pins) if operation == "submit" and state in DELIVERED_STATES else 0
        self.batch.state = state
        self.return_requested = False
        return self.report(count, state, message)

    def report(self, count, state, message):
        previous, self.last_report = self.last_report, (state, message)
        if count or (state, message) != previous:
            return count, state, message
        return None

    def close(self):
        if self.busy:
            self.worker.submit(self.request, "cancel", self.batch)
        self.worker.shutdown(wait=True)
