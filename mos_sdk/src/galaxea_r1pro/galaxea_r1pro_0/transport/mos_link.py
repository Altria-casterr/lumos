"""Shared heartbeat for the one-command MOS workers."""
import json
import os
import select
import sys
import time


class UserCancel(Exception):
    pass


class Link:
    """A one-shot session receives heartbeat bytes only after the JSON handshake."""
    def __init__(self):
        self.last = time.monotonic()
        self.received = False

    def poll(self):
        if select.select([sys.stdin], [], [], 0)[0]:
            buf = os.read(sys.stdin.fileno(), 4096)
            if not buf:
                raise ConnectionError("Control stream closed")
            if b"!" in buf:
                raise UserCancel("Cancellation requested")
            if buf.strip(b"."):
                raise ConnectionError("Invalid control stream")
            self.last = time.monotonic()
            self.received = True
        if time.monotonic() - self.last > 1.2:
            raise ConnectionError("Command heartbeat lost")

    def report(self, phase, **metrics):
        print(json.dumps(dict(event=phase, metrics=metrics), allow_nan=False), flush=True)
