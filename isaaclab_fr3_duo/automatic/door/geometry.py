"""GelSight pad geometry in the authored frame, reprojected using live rigid-body poses."""
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics


def array(value):
    return np.asarray(value.detach().cpu().numpy() if hasattr(value, "detach") else value, dtype=float)


def rotation(q):
    w, x, y, z = array(q) / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


class BodyGeometry:
    """Authored shape points + live PhysX rigid pose (including authored scale)."""
    def __init__(self, stage, dc, path, mesh_path=None):
        self.dc, self.path = dc, path
        self.handle = dc.get_rigid_body(path)
        if not self.handle:
            raise RuntimeError(f"Missing live rigid body: {path}")
        cache = UsdGeom.XformCache()
        prim = stage.GetPrimAtPath(path)
        world = cache.GetLocalToWorldTransform(prim)
        rigid = Gf.Matrix4d(1.0)
        rigid.SetRotate(world.ExtractRotationQuat())
        rigid.SetTranslateOnly(world.ExtractTranslation())
        meshes = [stage.GetPrimAtPath(mesh_path)] if mesh_path else [
            p for p in Usd.PrimRange(prim) if p.IsA(UsdGeom.Mesh) and p.HasAPI(UsdPhysics.CollisionAPI)
        ]
        if not meshes and prim.IsA(UsdGeom.Mesh):
            meshes = [prim]
        points = []
        for mesh in meshes:
            transform = cache.GetLocalToWorldTransform(mesh) * rigid.GetInverse()
            points.extend(transform.Transform(p) for p in UsdGeom.Mesh(mesh).GetPointsAttr().Get())
        points = np.asarray(points, dtype=float)
        if not len(points):
            raise RuntimeError(f"No collision mesh for body {path}")
        lo, hi = points.min(0), points.max(0)
        self.points = points
        self.center = (lo + hi) / 2
        self.corners = np.array([[x,y,z] for x in (lo[0],hi[0]) for y in (lo[1],hi[1]) for z in (lo[2],hi[2])])

    def pose(self):
        pose = self.dc.get_rigid_body_pose(self.handle)
        return np.array([pose.p.x,pose.p.y,pose.p.z]), np.array([pose.r.w,pose.r.x,pose.r.y,pose.r.z])

    def world_geometry(self):
        p, q = self.pose()
        r = rotation(q)
        return p + r @ self.center, self.corners @ r.T + p

    def world_surface(self):
        p, q = self.pose()
        return self.points @ rotation(q).T + p
