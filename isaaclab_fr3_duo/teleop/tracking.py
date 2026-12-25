"""Convert tracked hand poses to world-axis offsets from the simulation reset pose."""

import numpy as np
from scipy.spatial.transform import Rotation


class Hand:
    """Re-clutch without a jump. The last commanded pose is the next anchor."""

    def __init__(self, axes):
        self.axes = axes
        self.release()
        self.position = np.zeros(3)
        self.rotation = Rotation.identity()
        self.grip = 0.0

    def release(self):
        self.anchor = None

    def track(self, position, rotation):
        position = self.axes.apply(position)
        rotation = self.axes * rotation
        if self.anchor is None:
            self.anchor = (position, rotation, self.position, self.rotation)
        p0, r0, held_position, held_rotation = self.anchor
        self.position = held_position + (position - p0)
        # World-frame rotation pre-multiplies the held target, including on re-grasp.
        self.rotation = (rotation * r0.inv()) * held_rotation

    def command(self):
        return {"delta_m": self.position.tolist(), "rotvec": self.rotation.as_rotvec().tolist(),
                "grip": self.grip}
