"""Short-lived VR targets on IPv4 loopback. Only the standard library runs in Kit."""

import json
import math
import socket
import time

LOOPBACK = "127.0.0.1"
DEFAULT_PORT = 47621
TIMEOUT = 0.25  # seconds of real time, independent of the physics clock
MAX_PACKET = 2048
BASE_LIMITS = (0.65, 0.45, 0.90)
LIFT_LIMIT = 0.10


def _number(value, limit):
    return type(value) in (float, int) and -limit <= value <= limit


def _vector(values, limits):
    return isinstance(values, list) and len(values) == 3 and all(
        _number(x, limit) for x, limit in zip(values, limits)
    )


def valid(command):
    """Reject incomplete, non-finite or out-of-range commands as a unit."""
    if not isinstance(command, dict) or set(command) != {"left", "right", "base", "lift"}:
        return False
    for side in ("left", "right"):
        hand = command[side]
        if not isinstance(hand, dict) or set(hand) != {"delta_m", "rotvec", "grip"}:
            return False
        if not _vector(hand["delta_m"], [2.0] * 3) or not _vector(hand["rotvec"], [math.pi] * 3):
            return False
        if math.hypot(*hand["rotvec"]) > math.pi + 1e-7:
            return False
        if not _number(hand["grip"], 1.0) or hand["grip"] < 0:
            return False
    return _vector(command["base"], BASE_LIMITS) and _number(command["lift"], LIFT_LIMIT)


def packet(command):
    """Use one host's monotonic clock to detect old packets queued during pauses."""
    if command is not None and not valid(command):
        raise ValueError("Invalid VR command")
    return json.dumps({"v": 1, "t": time.monotonic_ns(), "cmd": command}, allow_nan=False).encode()


class VRReceiver:
    """Return the newest fresh target, or None before input and after stop or timeout."""

    def __init__(self, port=DEFAULT_PORT):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._sock.bind((LOOPBACK, port))
            self._sock.setblocking(False)
        except Exception:
            self._sock.close()
            raise
        self.port = self._sock.getsockname()[1]
        self._command = None
        self._stamp = 0
        self._stats = dict(received=0, accepted=0, rejected=0, stops=0, timeouts=0)

    def _accept(self, data):
        if len(data) > MAX_PACKET:
            return False
        try:
            msg = json.loads(data)
        except (ValueError, RecursionError):
            return False
        if not isinstance(msg, dict) or msg.get("v") != 1 or "cmd" not in msg:
            return False
        stamp, command = msg.get("t"), msg["cmd"]
        if type(stamp) is not int or stamp <= self._stamp:
            return False
        if not 0 <= time.monotonic_ns() - stamp < TIMEOUT * 1e9:
            return False
        if command is not None and not valid(command):
            return False
        self._stamp = stamp
        self._command = command
        self._stats["accepted" if command is not None else "stops"] += 1
        return True

    def _expire(self):
        if self._command is not None and time.monotonic_ns() - self._stamp >= TIMEOUT * 1e9:
            self._command = None
            self._stats["timeouts"] += 1

    def poll(self):
        self._expire()
        if self._sock.fileno() < 0:
            return None
        for _ in range(128):  # bound the work of a single physics step
            try:
                data = self._sock.recv(MAX_PACKET + 1)
            except BlockingIOError:
                break
            self._stats["received"] += 1
            if not self._accept(data):
                self._stats["rejected"] += 1
        self._expire()
        return self._command

    def summary(self):
        self._expire()
        return dict(self._stats, port=self.port, active=self._command is not None)

    def close(self):
        self._sock.close()
        self._command = None
