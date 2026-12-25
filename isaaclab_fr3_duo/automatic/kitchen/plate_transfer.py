"""Track the plate transfer using the two arms, spine, finger motors and drive wheels."""
import math

import numpy as np

from ..door.door_base_drive import MODULE_XY, wheel_target
from .door_skill import JOINTS, PLANS


PLATE = "/World/TaskAssets/Plate01/Kitchen_Disk001_01"
COUNTER = "/World/Kitchen/Kitchen_Cabinet002/Kitchen_Cabinet002/Collisions/Kitchen_Cabinet002_C021_Shape"
DOOR = "/World/Kitchen/Dishwasher054_01/Dishwasher054_Door001"


def yaw_of(quaternion):
    x, y, z, w = quaternion
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class PlateTransfer:
    def __init__(self, stage, root, slot):
        from omni.physx import get_physx_interface, get_physx_simulation_interface
        from pxr import Usd, UsdPhysics, PhysxSchema, PhysicsSchemaTools

        with np.load(PLANS / "transfer.npz") as plan:
            if slot != 5 or int(plan["slot"]) != slot:
                raise ValueError("This transfer plan starts from slot 5 in the upper rack")
            if not np.allclose(np.diff(plan["times"]), 1 / 60):
                raise ValueError("The transfer trajectory requires a 60 Hz simulation")
            self.joint_targets = plan["y"]
            self.base_route = plan["base"]
            self.trim_samples = plan["trim_ticks"]
            self.trim_jacobian = plan["trim_jacobian"]
            self.normals = plan["normal_targets"]
            self.phases = dict(zip(plan["phase_ticks"].tolist(), plan["phase_labels"].tolist()))
        start = {label: tick for tick, label in self.phases.items()}
        self.level_from = start["close door from below"]
        self.leave_dishwasher = start["tuck hands and raise spine"]
        self.move_at = start["turn towards counter"]
        self.lower_at = start["lower to countertop"]
        self.release_at = start["release and withdraw"]
        self.end_step = len(self.joint_targets)
        self.physics = get_physx_interface()
        self.contacts = get_physx_simulation_interface()
        self.base_path = root + "/base_link"
        self.base_command = (0., 0., 0.)
        self.reverse = [None, None]
        joints = {p.GetName(): p for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.IsA(UsdPhysics.Joint)}
        self.drives = []
        for index, name in enumerate(JOINTS):
            drive = UsdPhysics.DriveAPI.Get(joints[name], "linear" if index == 14 else "angular")
            if index < 14:
                drive.CreateStiffnessAttr(max(1500., drive.GetStiffnessAttr().Get() or 0.))
                drive.CreateDampingAttr(max(75., drive.GetDampingAttr().Get() or 0.))
            self.drives.append(drive.GetTargetPositionAttr())
        drive_joints = [joints[f"tmrv0_2_joint_{i}"] for i in range(4)]
        self.wheels = [UsdPhysics.DriveAPI.Get(j, "angular") for j in drive_joints]
        self.steering_paths = [(str(j.GetBody0Rel().GetTargets()[0]), str(j.GetBody1Rel().GetTargets()[0]))
                               for prim in drive_joints[::2] for j in [UsdPhysics.Joint(prim)]]
        for path in (PLATE, COUNTER):
            if not stage.GetPrimAtPath(path):
                raise RuntimeError(f"Missing plate-transfer contact surface {path}")
        PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(PLATE)).CreateThresholdAttr(0.)
        self.plate_id, self.counter_id = [
            PhysicsSchemaTools.sdfPathToInt(stage.GetPrimAtPath(p).GetPath()) for p in (PLATE, COUNTER)
        ]
        self.events = []
        self.trim = np.zeros(3)
        self.seat_ticks = 0
        self.first_table_touch = None

    def body(self, path):
        result = self.physics.get_rigidbody_transformation(path)
        if not result["ret_val"]:
            raise RuntimeError(f"Missing live body {path}")
        return result

    def drive_base(self, goal):
        pose = self.body(self.base_path)
        theta = yaw_of(pose["rotation"])
        dx, dy = goal[:2] - np.asarray(pose["position"])[:2]
        c, s = math.cos(theta), math.sin(theta)
        vx = np.clip(1.75 * (c*dx + s*dy), -.29, .29)
        vy = np.clip(1.75 * (-s*dx + c*dy), -.29, .29)
        omega = np.clip(2.4 * wrap(goal[2]-theta), -.69, .69)
        self.base_command = (float(vx), float(vy), float(omega))
        for i, (x, y) in enumerate(MODULE_XY):
            a, b = vx - omega*y, vy + omega*x
            fixed, steer = self.steering_paths[i]
            current = wrap(yaw_of(self.body(steer)["rotation"]) - yaw_of(self.body(fixed)["rotation"]))
            rate = 0.
            if math.hypot(a, b) >= .001:
                angle, rate, self.reverse[i] = wheel_target(current, a, b, self.reverse[i])
                self.wheels[i*2].GetTargetPositionAttr().Set(math.degrees(angle))
            self.wheels[i*2+1].GetTargetVelocityAttr().Set(math.degrees(rate))

    def countertop_supports_plate(self):
        headers, points = self.contacts.get_contact_report()
        for item in headers:
            if {item.collider0, item.collider1} != {self.plate_id, self.counter_id}:
                continue
            for j in range(item.contact_data_offset, item.contact_data_offset + item.num_contact_data):
                if np.linalg.norm(points[j].impulse) > 1.e-5:
                    return True
        return False

    def step(self, frame):
        idx = min(len(self.joint_targets)-1, frame - self.seat_ticks)
        if self.lower_at <= idx <= self.release_at and self.first_table_touch is None:
            if self.countertop_supports_plate():
                self.first_table_touch = frame
                print(f"[PLATE TRANSFER] Counter supports the dish at {frame/60:.2f}s", flush=True)
            elif idx == self.release_at:
                # Wait with the gripper closed. Lower the contacted rim at 10 mm/s.
                if self.seat_ticks >= 120:
                    raise RuntimeError("The held plate did not touch the target countertop within 20 mm of descent")
                self.seat_ticks += 1
                self.end_step += 1
                idx -= 1
                self.trim[2] -= .010 / 60.
        if idx in self.phases and (not self.events or self.events[-1][1] != self.phases[idx]):
            self.events.append((frame, self.phases[idx]))
            print(f"[PLATE TRANSFER] {frame/60:.1f}s {self.phases[idx]}", flush=True)
        if idx == self.level_from and self.body(PLATE)["position"][2] < .62:
            raise RuntimeError("Dish failed to clear the upper rack in the right gripper")
        if idx == self.leave_dishwasher:
            x, y, _, _ = self.body(DOOR)["rotation"]
            if 1 - 2*(x*x+y*y) < math.cos(math.radians(5.)):
                raise RuntimeError("The left arm did not finish closing the dishwasher")
        if idx >= self.move_at:
            if idx == self.move_at:
                for wheel in self.wheels[1::2]:
                    wheel.GetStiffnessAttr().Set(0.)
            self.drive_base(self.base_route[idx])
        if frame >= self.end_step:
            return
        if frame == self.end_step - 1:
            plate = self.body(PLATE)
            x, y, _, _ = plate["rotation"]
            tilt = math.degrees(math.acos(np.clip(1 - 2*(x*x+y*y), -1., 1.)))
            xyz = ", ".join(f"{axis:.4f}" for axis in plate["position"])
            release = next((tick for tick, phase in self.events if phase == "release and withdraw"), None)
            touch_time = "unobserved" if self.first_table_touch is None else f"{self.first_table_touch/60:.3f}s"
            release_time = "unobserved" if release is None else f"{release/60:.3f}s"
            print(f"[PLATE TRANSFER] Finished at {frame/60:.3f}s | dish xyz ({xyz}) m | "
                  f"tilt {tilt:.2f} deg | first countertop support {touch_time} | "
                  f"release {release_time} | extra seating {self.seat_ticks} ticks", flush=True)
        target = self.joint_targets[idx]
        if self.level_from <= idx < self.release_at:
            # Integrate measured tilt in robot axes. The precomputed arm Jacobian
            # rotates about the held plate center and keeps the grasp point on its rim.
            x, y, z, w = self.body(PLATE)["rotation"]
            normal = [2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y)]
            ax, ay, _ = np.cross(normal, self.normals[idx])
            heading = yaw_of(self.body(self.base_path)["rotation"])
            c, s = math.cos(heading), math.sin(heading)
            err = np.array([c*ax + s*ay, -s*ax + c*ay])
            self.trim[:2] = np.clip(self.trim[:2] + np.clip(2.2*err, -.28, .28)/60., -.38, .38)
        if idx >= self.level_from:
            sample = max(0, np.searchsorted(self.trim_samples, idx, side="right") - 1)
            target = target.copy()
            target[7:14] += self.trim_jacobian[sample] @ self.trim
        for i, (attr, value) in enumerate(zip(self.drives, target)):
            attr.Set(float(value) if i == 14 else math.degrees(value))
