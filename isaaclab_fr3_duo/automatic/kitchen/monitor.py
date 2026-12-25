"""Measure the same loaded contacts and nine outcomes as the original slot-five cycle."""
import hashlib
import json
from pathlib import Path

import numpy as np

from ...view_stage import BASE
from .plate_transfer import COUNTER, DOOR, PLATE
from .rack_clearance import RACK


def compare_reference(summary):
    """Compare against measured results from episode_result.json and physics.npz."""
    reference = json.loads(Path(__file__).with_name("reference.json").read_text(encoding="utf-8"))
    phases = reference["phases"]
    actual = summary["phases"]
    in_order = [name for _, name in actual] == [name for _, name in phases]
    reference["same_phase_order"] = in_order
    reference["phase_delta_steps"] = [a[0] - b[0] for a, b in zip(actual, phases)] if in_order else None
    differences = {}
    for key, expected in reference["metrics"].items():
        measured = summary[key]
        if isinstance(expected, list):
            differences[key] = [x - y for x, y in zip(measured, expected)]
        else:
            differences[key] = None if measured is None else measured - expected
    reference["delta"] = differences
    return reference


class CycleMonitor:
    """Capture the initial sample and one sample per completed 60 Hz physics step."""

    def __init__(self, skill, gels):
        from omni.isaac.dynamic_control import _dynamic_control
        from omni.physx import get_physx_simulation_interface
        from pxr import PhysicsSchemaTools, Sdf, Usd, UsdPhysics

        self.skill = skill
        self.dc = _dynamic_control.acquire_dynamic_control_interface()
        self.interface = get_physx_simulation_interface()
        robot = self.dc.get_articulation(BASE)
        if not robot:
            raise RuntimeError(f"No live articulation at {BASE}")
        self.spine_dof = self.dc.find_articulation_dof(robot, "franka_spine_vertical_joint")
        if not self.spine_dof:
            raise RuntimeError("Missing FR3 spine motor")

        def id_for(path):
            return PhysicsSchemaTools.sdfPathToInt(Sdf.Path(path))

        self.plate_id = id_for(PLATE)
        self.counter_id = id_for(COUNTER)
        self.pad_ids = [id_for(path) for path in gels[2:]]
        self.left_pads = [id_for(path) for path in gels[:2]]
        handle = skill.stage.GetPrimAtPath(RACK + "/UpperRackPullHandle/OriginalPull")
        self.grip_colliders = {
            id_for(p.GetPath()) for p in Usd.PrimRange(handle)
            if p.HasAPI(UsdPhysics.CollisionAPI)
            and UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get() is not False
        }
        if not self.grip_colliders:
            raise RuntimeError("No active collision shapes on the upper basket grip")
        # Preserve the original physics.npz order, including both hands and both racks.
        bodies = [DOOR, RACK, RACK.replace("Container001", "Container002"), PLATE, BASE, *gels]
        self.handles = [self.dc.get_rigid_body(path) for path in bodies]
        if not all(self.handles):
            missing = [p for p, handle in zip(bodies, self.handles) if not handle]
            raise RuntimeError(f"Missing full-cycle bodies: {missing}")
        self.poses = []
        self.hits = []
        self.handle_forces = []
        self.spine = []
        self.phase_changes = []
        self.sample(0)

    def sample(self, tick):
        poses = []
        for handle in self.handles:
            pose = self.dc.get_rigid_body_pose(handle)
            poses.append((*pose.p, *pose.r))
        self.poses.append(poses)
        self.spine.append(self.dc.get_dof_position(self.spine_dof))
        # Columns represent the two right GelSight pads and the target countertop.
        hits = [False, False, False]
        grip_impulse = np.zeros((2, 3))
        headers, contacts = self.interface.get_contact_report()
        for item in headers:
            if not item.num_contact_data:
                continue
            indices = range(item.contact_data_offset, item.contact_data_offset + item.num_contact_data)
            if item.collider0 in self.grip_colliders:
                pad, sign = item.actor1, -1.
            elif item.collider1 in self.grip_colliders:
                pad, sign = item.actor0, 1.
            else:
                pad, sign = None, 0.
            if pad in self.left_pads:
                i = self.left_pads.index(pad)
                for j in indices:
                    grip_impulse[i] += sign * np.asarray(contacts[j].impulse)
            if self.plate_id not in (item.actor0, item.actor1):
                continue
            side = item.actor0 == self.plate_id
            body = item.actor1 if side else item.actor0
            collider = item.collider1 if side else item.collider0
            if body in self.pad_ids:
                index = self.pad_ids.index(body)
            elif collider == self.counter_id:
                index = 2
            else:
                continue
            if any(np.linalg.norm(contacts[j].impulse) > 1e-5 for j in indices):
                hits[index] = True
        self.hits.append(hits)
        self.handle_forces.append(60. * np.linalg.norm(grip_impulse, axis=1))
        phase = self.skill.phase
        if not self.phase_changes or phase != self.phase_changes[-1][1]:
            self.phase_changes.append((tick, phase))

    @staticmethod
    def inclination(poses):
        """Inclination of local Z from world Z for xyz, xyzw poses."""
        return np.rad2deg(np.arccos(np.clip(1 - 2 * (poses[:, 3]**2 + poses[:, 4]**2), -1., 1.)))

    def verify(self):
        arr = np.asarray(self.poses)
        contact = np.asarray(self.hits, dtype=bool)
        plate = arr[:, 3]
        angle = self.inclination(arr[:, 0])
        tilt = self.inclination(plate)
        extension = arr[0, 1, 0] - arr[:, 1, 0]
        start = self.skill.transfer_start
        transfer = self.skill.transfer
        support = release = None
        if start is not None and transfer.first_table_touch is not None:
            support = start + transfer.first_table_touch
            # A cut-short run must never count a planned release as an actual one.
            for frame, label in transfer.events:
                if label == "release and withdraw":
                    release = start + frame
                    break

        open_ticks = np.flatnonzero(angle >= 77)
        rack_ticks = np.flatnonzero(extension > .24)
        lifted = (plate[:, 2] > plate[0, 2] + .12) & (angle > 65)
        lifted &= np.arange(len(plate)) >= (len(plate) if start is None else start)
        held_clear = np.flatnonzero(lifted & (tilt < 15) & contact[:, :2].all(axis=1))
        table_ticks = np.flatnonzero(contact[:, 2])
        drift = np.linalg.norm(plate[-120:, :3] - plate[-1, :3], axis=1).max()
        radius = np.linalg.norm(plate[-1, :2] - [1.27, 1.99])
        max_gap = None
        if len(held_clear) and support is not None and held_clear[0] <= support:
            pad_center = arr[:, 7:9, :3].mean(axis=1)
            gap = np.linalg.norm(pad_center - plate[:, :3], axis=1)
            max_gap = float(np.max(gap[held_clear[0]:support + 1]))
        ok = {
            "closed_start": angle[0] < 3,
            "opened": len(open_ticks) > 0,
            "rack_extended": len(rack_ticks) > 0 and len(open_ticks) > 0 and rack_ticks[0] > open_ticks[0],
            "level_plate_in_gripper_before_closing": len(held_clear) > 5,
            "door_closed_and_rack_returned": angle[-1] < 4 and abs(extension[-1]) < .025,
            "waist_040": abs(self.spine[-1] - .40) < .025,
            "supported_before_release": release is not None and len(table_ticks) > 0
                                        and table_ticks[0] <= release and support <= release,
            "stable_on_target": radius < .12 and abs(plate[-1, 2] - .802) < .006 and tilt[-1] < 1 and drift < .001,
            "held_through_transport": max_gap is not None and max_gap < .10,
        }
        return {
            "body_poses_sha256": hashlib.sha256(arr.astype("<f8", copy=False).tobytes()).hexdigest(),
            "passed": all(ok.values()),
            "checks": {key: bool(value) for key, value in ok.items()},
            "steps": len(plate) - 1,
            "duration_s": (len(plate) - 1) / 60,
            "initial_door_deg": float(angle[0]),
            "peak_door_deg": float(angle.max()),
            "final_door_deg": float(angle[-1]),
            "peak_upper_travel_m": float(extension.max()),
            "final_upper_travel_m": float(extension[-1]),
            "plate_slot": self.skill.plate_slot,
            "plate_start_world_m": plate[0, :3].tolist(),
            "plate_final_world_m": plate[-1, :3].tolist(),
            "plate_final_tilt_deg": float(tilt[-1]),
            "final_2s_drift_mm": float(drift * 1000),
            "final_spine_m": float(self.spine[-1]),
            "support_time_s": None if support is None else support / 60,
            "release_time_s": None if release is None else release / 60,
            # Shared task format uses completed steps. The historical field uses seconds.
            "phases": [(int(tick), phase) for tick, phase in self.phase_changes],
            "phase_changes": [(int(tick) / 60, phase) for tick, phase in self.phase_changes],
            "level_held_frames": len(held_clear),
            "max_pad_to_plate_gap_m": max_gap,
            "peak_upper_handle_pad_force_N": np.max(self.handle_forces, axis=0).tolist(),
            "extra_seating_steps": transfer.seat_ticks,
        }
