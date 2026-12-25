"""Check the full right gripper against the moving top of the upper dishwasher rack."""
import math

import numpy as np
from scipy.spatial import ConvexHull, QhullError


RACK = "/World/Kitchen/Dishwasher054_01/Dishwasher054_Container001"
MIN_GAP_M = .07


def _body_supports(stage, path):
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    root = stage.GetPrimAtPath(path)
    if not root:
        raise ValueError(f"Missing rack clearance geometry {path}")
    transforms = UsdGeom.XformCache()
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy", "guide"],
                              useExtentsHint=False, ignoreVisibility=True)
    by_body = {}
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        coll = UsdPhysics.CollisionAPI(prim)
        if not coll or coll.GetCollisionEnabledAttr().Get() is False:
            continue
        if prim.IsA(UsdGeom.Mesh):
            points = np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get())
            if points.ndim != 2 or not len(points):
                raise ValueError(f"No collider vertices at {prim.GetPath()}")
            mat = np.asarray(transforms.GetLocalToWorldTransform(prim))
            world = points @ mat[:3, :3] + mat[3, :3]
        else:
            # For a primitive collider its box is a conservative envelope.
            box = bounds.ComputeWorldBound(prim).ComputeAlignedBox()
            if box.IsEmpty():
                raise ValueError(f"Empty collision bounds at {prim.GetPath()}")
            world = np.array([box.GetCorner(i) for i in range(8)])
        rigid = prim
        while rigid and not rigid.HasAPI(UsdPhysics.RigidBodyAPI):
            rigid = rigid.GetParent()
        if not rigid:
            raise ValueError(f"Collider outside a rigid body: {prim.GetPath()}")
        mat = transforms.GetLocalToWorldTransform(rigid)
        rot = np.asarray(Gf.Matrix3d(Gf.Rotation(mat.RemoveScaleShear().ExtractRotationQuat())))
        # Store distances in metres in a scale-free PhysX body frame.
        local = (world - np.asarray(mat.ExtractTranslation())) @ rot.T
        by_body.setdefault(str(rigid.GetPath()), []).append(local)

    result = {}
    for body, pieces in by_body.items():
        points = np.unique(np.vstack(pieces), axis=0)
        if len(points) > 4:
            try:
                points = points[ConvexHull(points).vertices]
            except QhullError:
                pass  # Planar surface; all vertices still yield the exact Z extrema.
        result[body] = points
    if not result:
        raise ValueError(f"No active gripper/rack collision shapes in {path}")
    return result


class RackPullClearance:
    def __init__(self, stage, robot_root, sample_index):
        from omni.physx import get_physx_interface

        self.physics = get_physx_interface()
        self.sample_index = sample_index
        self.gripper = _body_supports(stage, robot_root + "/right_Robotiq_2F_85")
        self.rack = _body_supports(stage, RACK)

    @classmethod
    def from_plan(cls, stage, robot_root, plan, times):
        if "rack_pull_start_s" not in plan:
            return None
        value = plan["rack_pull_start_s"]
        if value.shape != () or value.dtype.kind not in "iuf" or not math.isfinite(float(value)):
            raise ValueError("rack_pull_start_s must be a finite scalar in simulation seconds")
        matches = np.flatnonzero(np.isclose(times, value, rtol=0., atol=1e-6))
        if len(matches) != 1 or matches[0] == 0:
            raise ValueError("rack_pull_start_s must mark an outward trajectory sample after the hold sample")
        return cls(stage, robot_root, int(matches[0]))

    def _height(self, bodies, lowest):
        reduce = np.min if lowest else np.max
        levels = []
        for body, vertices in bodies.items():
            frame = self.physics.get_rigidbody_transformation(body)
            if not frame["ret_val"]:
                raise RuntimeError(f"Cannot read live collision pose for {body}")
            x, y, z, w = frame["rotation"]
            up = np.array([2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)])
            levels.append(frame["position"][2] + reduce(vertices @ up))
        return float(reduce(levels))

    def measure(self):
        """Return right gripper's minimum Z and upper rack's maximum Z in world metres."""
        return self._height(self.gripper, lowest=True), self._height(self.rack, lowest=False)
