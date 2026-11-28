"""Requester-side helpers: send requests to the supervisor, read its status."""
import json
import socket
import time

from pd_safety.messages import Request


class RequestSender:
    def __init__(self, port, source):
        self.addr = ('127.0.0.1', port)
        self.source = source
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # time-based start so a restarted requester never reuses old sequence numbers
        self.seq = int(time.time() * 1000)

    def send(self, frame, vx, vy, alt=None, note=''):
        self.seq += 1
        req = Request(self.seq, time.monotonic(), self.source, frame, float(vx), float(vy),
                      None if alt is None else float(alt), note)
        self.sock.sendto(req.to_bytes(), self.addr)
        return req


class StatusReader:
    """Keeps the newest supervisor status; `get()` returns None when it is stale."""
    def __init__(self, port, stale_after=0.5):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', port))
        self.sock.setblocking(False)
        self.stale_after = stale_after
        self.latest, self.at = None, 0.0

    def poll(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(65536)
            except BlockingIOError:
                break
            try:
                self.latest, self.at = json.loads(data.decode()), time.monotonic()
            except ValueError:
                pass
        return self.get()

    def get(self):
        if self.latest is None or time.monotonic() - self.at > self.stale_after:
            return None
        return self.latest

    def wait(self, predicate, timeout, interval=0.02):
        """Poll until predicate(status) is true; returns the status or None on timeout."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            s = self.poll()
            if s is not None and predicate(s):
                return s
            time.sleep(interval)
        return None
