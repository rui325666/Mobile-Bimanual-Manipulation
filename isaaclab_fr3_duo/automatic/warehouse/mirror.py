"""Mirror both FR3 postures in the Mobile FR3 Duo's base_link XZ plane."""

import numpy as np


class MirrorPosture:
    """Keep the reference arm and reflect its full chain onto the other mount.

    The two FR3 installations are physically mirrored. Reflecting every joint
    axis (an axial vector), center and tool basis gives the alternating signs
    below, with zero joint offsets. In tool coordinates the reflection reverses
    local Y and exchanges the left/right fingers of a Robotiq gripper.
    """

    joint_signs = np.array([-1., 1., -1., 1., -1., 1., -1.])

    def __init__(self, reference):
        if reference not in ("left", "right"):
            raise ValueError(f"Expected left or right reference arm, got {reference!r}")
        self.reference = reference
        self.follower = "right" if reference == "left" else "left"

    def targets(self, pair):
        q = np.asarray(pair[self.reference], dtype=float)
        if q.shape[-1:] != (7,) or not np.isfinite(q).all():
            raise ValueError("Reference FR3 posture must contain seven finite joint angles")
        return {self.reference: q.copy(), self.follower: q * self.joint_signs}
