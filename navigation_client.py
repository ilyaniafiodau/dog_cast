"""Access the DogCast map and route service through an SSH port forward."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from http.client import HTTPException
import time
from uuid import uuid4
from xml.parsers.expat import ExpatError
from xmlrpc.client import Error, Fault, ServerProxy, Transport

import cv2
import numpy as np

TERMINAL_STATES = frozenset({"preview", "arrived", "canceled", "aborted"})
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
    received: bool = False


class NavigationClient:
    def __init__(self, url):
        self.url = url
        self.session = self.frame = None
        self.batch = self.future = None
        self.operation = None
        self.cancel_requested = False
        self.next_poll = 0.0
        self.last_report = None
        self.worker = ThreadPoolExecutor(max_workers=1)

    def connect(self):
        return ServerProxy(self.url, transport=TimedTransport(use_builtin_types=True))

    def snapshot(self):
        with self.connect() as server:
            session, frame, png = server.snapshot()
        if self.session is not None and (session, frame) != (self.session, self.frame):
            raise ValueError("navigation map changed. Reopen DogCast and select new pins.")
        image = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError("invalid navigation map image")
        self.session, self.frame = session, frame
        return image

    def request(self, operation, batch):
        with self.connect() as server:
            if operation == "submit":
                return server.submit(batch.session, batch.frame, batch.token, batch.pins)
            return getattr(server, operation)(batch.session, batch.token)

    def start_request(self, operation):
        self.operation = operation
        self.future = self.worker.submit(self.request, operation, self.batch)

    def confirm(self, pins):
        if self.future is not None or self.cancel_requested:
            return False
        if self.batch is None:
            self.batch = Batch(self.session, self.frame, list(pins), uuid4().hex)
        elif self.batch.received:
            return False
        self.start_request("submit")
        return True

    def cancel(self):
        if self.batch is None:
            return False
        self.cancel_requested = True
        self.next_poll = 0.0
        return True

    def reset(self):
        self.batch = None
        self.cancel_requested = False
        self.last_report = None

    def poll(self):
        """Return (newly acknowledged pin count, state, message) when the UI changes."""
        if self.batch is None:
            return None
        if self.future is None:
            if time.monotonic() >= self.next_poll:
                if self.cancel_requested:
                    self.start_request("cancel")
                elif self.batch.received:
                    self.start_request("status")
            return None
        if not self.future.done():
            return None
        operation = self.operation
        future, self.future = self.future, None
        self.next_poll = time.monotonic() + POLL_INTERVAL
        try:
            state, message = future.result()
        except Fault as exc:
            self.reset()
            return 0, "aborted", exc.faultString
        except REQUEST_ERRORS as exc:
            print(f"Navigation connection: {exc}", flush=True)
            if operation == "submit" and not self.cancel_requested:
                return 0, "offline", "Receipt unknown. Thumbs up to retry the same pins."
            report = ("offline", "Connection lost. Waiting for the navigation service.")
            if report != self.last_report:
                self.last_report = report
                return 0, *report
            return None

        if operation == "submit" and self.cancel_requested:
            self.next_poll = 0.0
            return None
        count = len(self.batch.pins) if operation == "submit" and state in {
            "preview", "queued", "moving", "arrived"
        } else 0
        self.batch.received = True
        previous = self.last_report
        self.last_report = (state, message)
        if state in TERMINAL_STATES:
            self.reset()
        if count or (state, message) != previous:
            return count, state, message
        return None

    def close(self):
        if self.batch is not None:
            # Queue cancel behind any in-flight submit, even when its receipt was lost.
            self.worker.submit(self.request, "cancel", self.batch)
        self.worker.shutdown(wait=True)
