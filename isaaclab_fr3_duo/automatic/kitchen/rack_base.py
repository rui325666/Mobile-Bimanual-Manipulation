"""Advance the two powered kitchen base modules for upper-rack approach trials."""
import math


class RackBaseDrive:
    def __init__(self, stage, root, advance_m):
        from omni.physx import get_physx_interface
        from pxr import UsdPhysics

        self.physics = get_physx_interface()
        self.base_path = root + "/base_link"
        self.advance_m = advance_m
        self.start_x = None
        self.base_command = (0., 0., 0.)
        joint_path = root + "/joints/tmrv0_2_joint_"
        wheels = [UsdPhysics.DriveAPI.Get(stage.GetPrimAtPath(joint_path + str(i)), "angular")
                  for i in range(4)]
        if not all(wheels):
            raise ValueError("The kitchen mobile base requires two powered steer-and-roller modules")
        self.steers = tuple(wheels[i].GetTargetPositionAttr() for i in (0, 2))
        self.rollers = tuple(wheels[i].GetTargetVelocityAttr() for i in (1, 3))
        for steer in self.steers:
            steer.Set(0.)

    @classmethod
    def from_plan(cls, stage, root, plan):
        if "base_advance_m" not in plan:
            return None
        value = plan["base_advance_m"]
        if value.shape != () or value.dtype.kind not in "iuf":
            raise ValueError("base_advance_m must be a scalar distance in metres")
        advance = float(value)
        if not math.isfinite(advance) or advance < 0.:
            raise ValueError("base_advance_m must be finite and nonnegative")
        return cls(stage, root, advance) if advance else None

    def step(self, physics_tick):
        frame = self.physics.get_rigidbody_transformation(self.base_path)
        if not frame["ret_val"]:
            raise RuntimeError(f"No live mobile base at {self.base_path}")
        x = frame["position"][0]
        if self.start_x is None:
            self.start_x = x
        remaining = self.advance_m - (x - self.start_x)
        # 60 Hz physics; settle for half a second, then use the driven wheels
        # to track the forward station throughout the reach and rack pull.
        speed = min(.045, max(-.020, 1.6 * remaining)) if physics_tick >= 30 else 0.
        self.base_command = (float(speed), 0., 0.)
        degrees_per_second = math.degrees(speed / .05)  # 5 cm roller radius
        for roller in self.rollers:
            roller.Set(degrees_per_second)
