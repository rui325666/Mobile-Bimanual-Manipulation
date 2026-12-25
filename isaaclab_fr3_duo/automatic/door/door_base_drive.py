"""Steer and roller targets for the door robot's two powered wheel modules."""
from __future__ import annotations

import math

MODULE_XY = ((.30, -.20), (-.30, .20))
WHEEL_RADIUS = .05


def _wrap(angle):
    return (angle + math.pi) % math.tau - math.pi


def wheel_target(current, vx, vy, reverse_last=None):
    """Return an equivalent steer target, alignment-scaled wheel rate and drive sign."""
    speed = math.hypot(vx, vy)
    delta = _wrap(math.atan2(vy, vx) - current) if speed > 1e-6 else 0.
    flip_threshold = math.pi / 2.
    if reverse_last is not None:
        # Two equivalent wheel orientations exist near transverse travel. Retain
        # the previous branch within a 4-degree band against joystick noise.
        flip_threshold += math.radians(-2. if reverse_last else 2.)
    reverse = abs(delta) > flip_threshold
    if reverse:
        delta = _wrap(delta + math.pi)
        speed = -speed
    target = current + delta
    # The PhysX steering joints accept position targets within one revolution.
    if abs(target) > math.tau:
        target -= math.copysign(math.tau, target)
    return target, speed * max(0., math.cos(delta)) / WHEEL_RADIUS, reverse
