"""Read the VR_record1 Quest controller wire format from an already running APK."""

import math
import os
import select
import subprocess
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .receiver import BASE_LIMITS, LIFT_LIMIT, TIMEOUT, valid
from .tracking import Hand

# Original tracking frame to robot forward, left and up.
QUEST_AXES = Rotation.from_matrix([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])
MARKER = "wE9ryARX:"


def parse_frame(payload):
    """Decode BOTH 4x4 transforms and controls before mutating any target."""
    matrices, separator, controls = payload.partition("&")
    if not separator:
        raise ValueError("Missing Quest controller data")
    poses = {}
    for item in matrices.split("|"):
        hand, _, data = item.strip().partition(":")
        if hand not in ("l", "r"):
            continue
        transform = np.asarray(data.split(), dtype=float).reshape(4, 4)
        axes = transform[:3, :3]
        if (not np.isfinite(transform).all() or not np.allclose(transform[3], [0, 0, 0, 1], atol=0.001)
                or not np.allclose(axes.T @ axes, np.eye(3), atol=0.02) or np.linalg.det(axes) < 0):
            raise ValueError("Invalid controller transform")
        poses[hand] = (transform[:3, 3], Rotation.from_matrix(axes))
    fields = {}
    for field in controls.split(","):
        words = field.split()
        if words:
            fields[words[0]] = words[1:]
    if len(poses) != 2 or not {"L", "R"}.issubset(fields):
        raise ValueError("Both controllers must be tracked")

    def axes(name, count, minimum):
        values = [float(x) for x in fields.get(name, [])]
        if len(values) != count or not all(minimum <= v <= 1 for v in values):
            raise ValueError(f"Invalid or missing {name}")
        return values

    triggers = [axes(k + "Trig", 1, 0)[0] for k in ("left", "right")]
    sticks = axes("leftJS", 2, -1) + axes("rightJS", 2, -1)
    return poses, triggers, sticks, set(fields)


class QuestController:
    def __init__(self, yaw_deg):
        axes = Rotation.from_euler("z", yaw_deg, degrees=True) * QUEST_AXES
        self.hands = {name: Hand(axes) for name in ("left", "right")}
        self.last = None
        self.velocity = np.zeros(3)

    def update(self, payload, now):
        poses, triggers, (lx, ly, rx, ry), buttons = parse_frame(payload)
        if self.last is None or now - self.last >= TIMEOUT:
            for hand in self.hands.values():
                hand.release()
            self.velocity[:] = 0
            self.last = now
        dt = min(0.1, now - self.last)
        self.last = now
        for (name, hand), trigger in zip(self.hands.items(), triggers):
            if name[0].upper() + "G" in buttons:
                hand.track(*poses[name[0]])
            else:
                hand.release()
            if trigger <= 0.02 or trigger >= 0.98:
                hand.grip = float(trigger >= 0.98)
            else:
                hand.grip += 0.25 * (trigger - hand.grip)

        # Both sticks use a centre dead zone. Holding RJ reserves the right stick for lift.
        lift_mode = "RJ" in buttons
        demand = np.array([ly, lx, 0 if lift_mode else rx])
        demand = np.sign(demand) * np.maximum(0, np.abs(demand) - 0.12) / 0.88
        demand[:2] /= max(1, math.hypot(*demand[:2]))
        target = demand * BASE_LIMITS
        for group, accel, brake in ((slice(0, 2), 0.6, 0.9), (slice(2, 3), 1.2, 1.8)):
            v, goal = self.velocity[group], target[group]
            if np.dot(v, goal) < 0:
                goal = np.zeros_like(v)
            change = goal - v
            rate = brake if np.linalg.norm(goal) < np.linalg.norm(v) else accel
            v += change * min(1.0, rate * dt / max(1e-9, np.linalg.norm(change)))
        if lift_mode:
            self.velocity[2] = 0
        command = {side: hand.command() for side, hand in self.hands.items()}
        command["base"] = self.velocity.tolist()
        command["lift"] = LIFT_LIMIT * ry if lift_mode and abs(ry) >= 0.12 else 0.0
        return command


def stream(send, end, yaw_deg, serial):
    """Process only new log frames. Silence must never renew a stale drive command."""
    controller = QuestController(yaw_deg)
    cmd = ["adb"] + (["-s", serial] if serial else [])
    cmd += ["logcat", "-v", "threadtime", "-T", "1", "-s", "wE9ryARX:V", "Unity:V"]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    seen = 0
    pending = b""
    try:
        while time.monotonic() < end:
            if not select.select([proc.stdout], [], [], 0.05)[0]:
                continue
            chunk = os.read(proc.stdout.fileno(), 65536)
            if not chunk:
                raise RuntimeError("Quest log stream ended. Check the authorized ADB device.")
            *lines, pending = (pending + chunk).split(b"\n")
            # Avoid playing queued historical stick movements after a slow read.
            for line in reversed(lines):
                _, marker, payload = line.decode(errors="replace").partition(MARKER)
                if not marker:
                    continue
                seen += 1
                if seen == 1:  # logcat -T 1 may replay the final pre-connection entry
                    break
                try:
                    target = controller.update(payload, time.monotonic())
                except ValueError:
                    break
                if valid(target):
                    send(target)
                break
    finally:
        if proc.poll() is None:
            proc.terminate()
        try:
            proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        proc.stdout.close()
