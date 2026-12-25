"""Track the two 10 Hz joint plans on a 60 Hz clock, gated by measured clearance."""
import math
from pathlib import Path

import numpy as np

from .rack_base import RackBaseDrive
from .rack_clearance import MIN_GAP_M, RackPullClearance

PLANS = Path(__file__).with_name("plans")
JOINTS = [f"{side}_fr3v2_joint{i}" for side in ("left", "right") for i in range(1, 8)]
JOINTS += ["franka_spine_vertical_joint", "left_right_finger_joint", "right_right_finger_joint"]


class DoorSkill:
    def __init__(self, stage, root, plan_path, *, initialize_state):
        from pxr import PhysxSchema, Usd, UsdPhysics

        self.intro_right_q = None
        self.clearance_wait_ticks = 0
        self.clearance_granted_at = None
        self.clearance_at_grant_m = None
        with np.load(plan_path) as data:
            self.base_drive = RackBaseDrive.from_plan(stage, root, data)
            times, self.targets = data["times"], data["y"]
            self.rack_clearance = RackPullClearance.from_plan(stage, root, data, times)
            if "intro_right_q" in data:
                self.intro_right_q = np.asarray(data["intro_right_q"], dtype=float)
        if (self.targets.shape != (len(times), len(JOINTS)) or not np.isfinite(self.targets).all()
                or not np.allclose(np.diff(times), .1)):
            raise ValueError(f"Expected 17 finite joint commands at 10 Hz in {plan_path.name}")
        self.steps_per_target = 6
        self.start_step = 60
        if self.intro_right_q is not None:
            expected = (self.start_step + self.steps_per_target, 7)
            if self.intro_right_q.shape != expected or not np.isfinite(self.intro_right_q).all():
                raise ValueError(f"intro_right_q must contain {expected} finite joint targets")
            if not np.allclose(self.intro_right_q[0], self.targets[0, 7:14], atol=1e-6):
                raise ValueError("The right-arm introduction must begin at the opening endpoint")
        self.end_step = self.start_step + len(times) * self.steps_per_target + 120

        robot = stage.GetPrimAtPath(root)
        joints = {p.GetName(): p for p in Usd.PrimRange(robot) if p.IsA(UsdPhysics.Joint)}
        self.drives = []
        for i, name in enumerate(JOINTS):
            joint = joints[name]
            is_linear = name == "franka_spine_vertical_joint"
            kind = "linear" if is_linear else "angular"
            factor = 1. if is_linear else 180. / math.pi
            drive = UsdPhysics.DriveAPI.Get(joint, kind)
            value = float(self.targets[0, i] * factor)
            drive.GetTargetPositionAttr().Set(value)
            if initialize_state:
                state = PhysxSchema.JointStateAPI.Apply(joint, kind)
                state.CreatePositionAttr().Set(value)
                state.CreateVelocityAttr().Set(0.)
            if i < 14:
                # Joint-space tracking gains apply only during this demonstration.
                drive.CreateStiffnessAttr(max(drive.GetStiffnessAttr().Get() or 0., 1500.))
                drive.CreateDampingAttr(max(drive.GetDampingAttr().Get() or 0., 75.))
            self.drives.append((drive.GetTargetPositionAttr(), factor))

    def step(self, frame):
        if self.base_drive is not None:
            self.base_drive.step(frame)
        elapsed = frame - self.clearance_wait_ticks
        guard = self.rack_clearance
        if guard is not None and self.clearance_granted_at is None:
            pull_start = self.start_step + guard.sample_index * self.steps_per_target
            if elapsed >= pull_start:
                gripper_z, rack_z = guard.measure()
                gap = gripper_z - rack_z
                if gap < MIN_GAP_M:
                    if self.clearance_wait_ticks % 60 == 0:
                        print(f"[UPPER RACK] Right clearance {gap:.3f} m, waiting for {MIN_GAP_M:.3f} m",
                              flush=True)
                    if self.clearance_wait_ticks >= 300:
                        raise RuntimeError(f"Right gripper did not clear upper basket after 5 s (gap {gap:.3f} m)")
                    self.clearance_wait_ticks += 1
                    self.end_step += 1
                    return
                self.clearance_granted_at = frame / 60.
                self.clearance_at_grant_m = (gripper_z, rack_z)
                print(f"[UPPER RACK] Pull released at {frame/60:.3f} s, right gripper {gripper_z:.3f} m, "
                      f"rack top {rack_z:.3f} m", flush=True)
        intro = self.intro_right_q is not None and frame < len(self.intro_right_q)
        if intro:
            for target, (attr, factor) in zip(self.intro_right_q[frame], self.drives[7:14]):
                attr.Set(float(target * factor))
        if elapsed % self.steps_per_target or frame > self.end_step:
            return
        i = max(0, min(len(self.targets) - 1, (elapsed - self.start_step) // self.steps_per_target))
        for j, (target, (attr, factor)) in enumerate(zip(self.targets[i], self.drives)):
            if not intro or not 7 <= j < 14:
                attr.Set(float(target * factor))
