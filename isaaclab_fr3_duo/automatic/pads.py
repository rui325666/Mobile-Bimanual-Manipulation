"""Restore the reference ordering and float32 geometry before PhysX initialization."""


def restore_pad_order(stage):
    """Keep case, pad order on each finger as in the original physics stages.

    The packed robot authored pad before case. PhysX enumerates these rigid
    bodies in traversal order, affecting constraint solving during contacts.
    """
    from ..tactile.gelsight import HANDS

    for arm, path in HANDS.items():
        hand = stage.GetPrimAtPath(path)
        names = hand.GetChildrenNames()
        sensors = [f"gelsight_mini_{part}_{arm}_{side}finger"
                   for side in ("left", "right") for part in ("case", "gelpad")]
        order = [x for x in names if x not in sensors] + sensors
        if set(order) != set(names):
            raise ValueError(f"Missing a physical GelSight case or pad under {path}")
        if names != order:
            hand.SetChildrenReorder(order)
            if hand.GetChildrenNames() != order:
                raise RuntimeError(f"Unable to restore the original body order at {path}")


def restore_pad_precision(stage):
    """Undo the float32 rounding left by the portable v1 pad fit.

    The corrections are signed float32 bit-pattern increments for points and
    the two bounds. Only apply to the exact source layouts, before cooking
    convex hulls. Do not substitute this data into a different sensor model.
    """
    import hashlib
    from pathlib import Path

    import numpy as np
    from pxr import UsdGeom, Vt

    from ..tactile.gelsight import PADS, _paths

    with np.load(Path(__file__).with_name("pad_precision.npz"), allow_pickle=False) as data:
        for key in PADS:
            mesh = UsdGeom.Mesh.Get(stage, _paths(key)[1] + "/mesh")
            points, bounds = mesh.GetPointsAttr(), mesh.GetExtentAttr()
            xyz = np.vstack((np.asarray(points.Get()), np.asarray(bounds.Get())))
            current = hashlib.sha256(xyz.tobytes()).hexdigest()
            expected = data[key + "_target"].item()
            if current == expected:
                continue
            if current != data[key + "_source"].item():
                raise ValueError(f"Unsupported pad geometry for {key}. Check the original asset pack.")
            exact = (xyz.view(np.int32) + data[key]).view(np.float32)
            if hashlib.sha256(exact.tobytes()).hexdigest() != expected:
                raise ValueError(f"Unable to restore the original pad precision for {key}")
            points.Set(Vt.Vec3fArray.FromNumpy(exact[:-2]))
            bounds.Set(Vt.Vec3fArray.FromNumpy(exact[-2:]))
