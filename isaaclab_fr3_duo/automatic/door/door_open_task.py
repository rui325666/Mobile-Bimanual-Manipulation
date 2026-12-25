"""Coordinate two physical arms and the powered wheels in the widened push-door scene."""
from __future__ import annotations

from collections import Counter
from functools import lru_cache
import json
from omni.isaac.dynamic_control import _dynamic_control

import numpy as np
import omni.physx
from pxr import PhysicsSchemaTools, PhysxSchema, Usd, UsdGeom, UsdPhysics

from ...view_stage import ROOT as ROBOT

SHORT_RETURN_WAIST_M = 0.50
SMOOTH_APPROACH_WAIST_M = 0.60


def prepare_door_contacts(stage, gate):
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        bodies = [stage.GetPrimAtPath(gate + "/" + name)
                  for name in ("E_leaf_2", "E_handle_4", "E_bodyM1_1")]
        bodies.extend(p for p in Usd.PrimRange(stage.GetPrimAtPath(ROBOT))
                      if p.HasAPI(UsdPhysics.RigidBodyAPI))
        for p in bodies:
            PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr(0.)


@lru_cache(maxsize=4096)
def _path(token):
    return str(PhysicsSchemaTools.intToSdfPath(token))


class DoorMeasurements:
    def __init__(self, stage, dc, gate, dt):
        self.dc, self.dt, self.gate = dc, dt, gate
        self.forces = Counter()
        self.pad_impulses = np.zeros((4, 3))
        self.sample_pad_forces = np.zeros(4)
        self.sample_contacts = {}
        self.peak = Counter()
        self.touch_steps = Counter()
        self.obstruction = None
        self.subscription = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(self._contacts)
        purposes = [UsdGeom.Tokens.default_, UsdGeom.Tokens.proxy, UsdGeom.Tokens.render]
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), purposes)
        frame = stage.GetPrimAtPath(gate + "/E_bodyM1_1")
        self.far_face_x = float(bounds.ComputeWorldBound(frame).ComputeAlignedRange().GetMax()[0])
        # Body-local mesh bounds allow evaluation of the entire moving robot,
        # including fingers, cameras, rear wheels and elbows after each joint moves.
        self.body_boxes = []
        for prim in Usd.PrimRange(stage.GetPrimAtPath(ROBOT)):
            if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                continue
            body = dc.get_rigid_body(str(prim.GetPath()))
            box = bounds.ComputeUntransformedBound(prim).ComputeAlignedRange()
            if box.IsEmpty():
                continue
            if not body:
                raise RuntimeError(f"Missing live body for passage measurement: {prim.GetPath()}")
            self.body_boxes.append((body, np.array(box.GetMidpoint()), np.array(box.GetSize()) * .5))
        if not self.body_boxes:
            raise RuntimeError("No robot geometry for clearance measurement")

    def _contacts(self, headers, data):
        for header in headers:
            if not header.num_contact_data:
                continue
            a, b = _path(header.actor0), _path(header.actor1)
            robot_second = b.startswith(ROBOT + "/")
            if robot_second:
                a, b = b, a
            if not a.startswith(ROBOT + "/") or b.startswith(ROBOT + "/"):
                continue
            if b == self.gate + "/E_handle_4":
                target = "handle"
            elif b == self.gate + "/E_leaf_2":
                target = "leaf"
            elif b == self.gate + "/E_bodyM1_1" or any("/walls/" in path.lower() for path in
                    (b, _path(header.collider0), _path(header.collider1))):
                target = "frame_or_wall"
            else:
                continue
            start = header.contact_data_offset
            force = sum(np.linalg.norm(data[i].impulse) for i in range(start, start + header.num_contact_data)) / self.dt
            if force <= 1e-5:
                continue
            if target == "frame_or_wall" and force > .5:
                self.obstruction = f"{a} contacted {b} ({force:.1f} N)"
            for side in ("left", "right"):
                if "/" + side + "_Robotiq_" in a:
                    self.forces[side + "_gripper_" + target] += force
                    body = a.rsplit("/", 1)[-1]
                    is_tip = (body.endswith("_inner_finger") or body.startswith("gelsight_mini_gelpad_")
                              or body.startswith("gelsight_mini_case_"))
                    if is_tip:
                        self.forces[side + "_tip_" + target] += force
                        self.forces[side + "_tip_" + body + "_" + target] += force
                    for finger in ("left", "right"):
                        if a.endswith("gelpad_" + side + "_" + finger + "finger"):
                            self.forces[side + "_" + finger + "_" + target] += force
                            if target in ("handle", "leaf"):
                                pad = (2 if side == "right" else 0) + (1 if finger == "right" else 0)
                                for i in range(start, start + header.num_contact_data):
                                    impulse = np.asarray(data[i].impulse)
                                    self.pad_impulses[pad] += -impulse if robot_second else impulse
                    break
            else:
                self.forces["other_robot_" + target] += force
                if target in ("leaf", "handle") and force > 5.:
                    self.obstruction = f"{a} pushed the {target} outside the intended gripper contact ({force:.1f} N)"

    def begin_tick(self):
        self.sample_pad_forces = np.linalg.norm(self.pad_impulses, axis=1) / self.dt
        self.pad_impulses.fill(0.)
        self.sample_contacts = dict(self.forces)
        for k, v in self.forces.items():
            self.peak[k] = max(self.peak[k], v)
            self.touch_steps[k] += 1

    def far_clearance(self):
        minimum = float("inf")
        for body, center, half in self.body_boxes:
            p = self.dc.get_rigid_body_pose(body)
            x, y, z, w = p.r.x, p.r.y, p.r.z, p.r.w
            row = np.array([1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)])
            minimum = min(minimum, p.p.x + row @ center - np.abs(row) @ half)
        return float(minimum - self.far_face_x)


class DoorOpenTask:
    def __init__(self, stage, dc, robot, gate, dt, *, compact_return=False, bilateral_grasp=False,
                 front_waist_return=False, short_return_050=False, short_return_060=False):
        if short_return_050 and short_return_060:
            raise ValueError("Choose a single door waist height.")
        height_options = {}
        self.spine_target = 0.40
        if short_return_050:
            height_options["short_return_050"] = True
            self.spine_target = SHORT_RETURN_WAIST_M
        elif short_return_060:
            height_options["short_return_060"] = True
            self.spine_target = SMOOTH_APPROACH_WAIST_M
        front_waist_return = front_waist_return or bool(height_options)
        bilateral_grasp = bilateral_grasp or front_waist_return
        compact_return = compact_return or bilateral_grasp
        if compact_return:
            from .door_compact_passage import CompactDoorPassage as DoorPassage
            from .door_compact_right import DoorCompactRightArm as DoorRightArm
        else:
            from .door_passage import DoorPassage
            from .door_right_arm import DoorRightArm

        self.dt = dt
        self.monitor = DoorMeasurements(stage, dc, gate, dt)
        passage_options = {"reference_tuck": True} if front_waist_return else {}
        self.passage = DoorPassage(stage, dc, robot, ROBOT, gate, dt, **passage_options, **height_options)
        right_options = {"bilateral_grasp": True} if bilateral_grasp else {}
        if front_waist_return:
            right_options["front_waist_return"] = True
        self.right = DoorRightArm(stage, dt, gate, dc=dc, **right_options, **height_options)
        self.right.handle_contacts = lambda: [self.monitor.forces["right_" + f + "_handle"]
                                              for f in ("left", "right")]
        self.passage.left_contact = lambda: self.monitor.forces["left_gripper_leaf"]
        self.passage.left_tip_contact = lambda: self.monitor.forces["left_tip_leaf"]
        self.passage.far_clearance = self.monitor.far_clearance
        self.base = dc.get_rigid_body(ROBOT + "/base_link")
        self.dc = dc
        self.spine = dc.find_articulation_dof(robot, "franka_spine_vertical_joint")
        self.parameters = {"waist_target_m": self.spine_target, "door_root": gate, "physics_dt_s": dt,
                           "compact_return": compact_return, "bilateral_grasp": bilateral_grasp,
                           "front_waist_return": front_waist_return, **height_options}
        self.spine_height = dc.get_dof_state(self.spine, _dynamic_control.STATE_POS).pos
        self.spine_min = self.spine_max = self.spine_height
        self.staged = False
        self.steps = 0
        self.phase = "settle"
        self.failure = None
        self.success = False
        self.history = []
        self.milestones = {}
        self._last_phase = None
        self._result = None

    @property
    def terminal(self):
        return self.failure is not None or self.success

    def step(self):
        if self.terminal:
            self.monitor.begin_tick()
            self.passage.drive(0., 0., 0.)
            self.monitor.forces.clear()
            return
        self.steps += 1
        self.monitor.begin_tick()
        try:
            self.dc.set_dof_position_target(self.spine, self.spine_target)
            self.spine_height = self.dc.get_dof_state(self.spine, _dynamic_control.STATE_POS).pos
            self.spine_min = min(self.spine_min, self.spine_height)
            self.spine_max = max(self.spine_max, self.spine_height)
            if not self.staged and self.steps > 90 and abs(self.spine_height - self.spine_target) < .010:
                self.staged = True
            if self.monitor.obstruction:
                self.failure = self.monitor.obstruction
            elif not self.staged:
                self.passage.drive(0., 0., 0.)
                if self.steps*self.dt > 15.:
                    self.failure = f"Spine did not reach {self.spine_target:.2f} m camera work height ({self.spine_height:.3f} m)"
            else:
                if self.right.ready or self.phase.startswith("passage/"):
                    self.passage.step()
                    self.right.step(release=self.passage.release_right)
                    self.phase = "passage/" + self.passage.phase
                else:
                    self.passage.drive(0., 0., 0.)
                    self.right.step()
                    self.phase = "right/" + self.right.phase
                self.failure = self.right.failure or self.passage.failure
                if self.passage.done and not self.failure and self.right.released:
                    self.success = True
                if self.steps * self.dt > 180. and not self.success:
                    self.failure = "Door sequence exceeded 180 simulated seconds"
            if self.terminal:
                self.passage.drive(0., 0., 0.)
            if self.phase != self._last_phase:
                self.history.append([self.steps, self.phase])
                if self.phase in ("right/push", "right/hold", "passage/left_push", "passage/passed"):
                    self.milestones[self.phase] = dict(step=self.steps,
                        right_handle_deg=round(self.right.turn, 2),
                        leaf_deg=round(self.passage.angle if self.phase.startswith("passage/") else self.right.opening, 2),
                        right_pad_forces_N=self.right.hand_force.round(2).tolist(),
                        left_hand_leaf_N=round(self.monitor.forces["left_gripper_leaf"], 2))
                self._last_phase = self.phase
                print("[DOOR PHASE]", self.steps, self.phase, flush=True)
            if self.terminal:
                self._result = self.report()
            if self.steps % 120 == 0 or self.terminal:
                print("[DOOR STATUS] " + json.dumps(self.report()), flush=True)
        finally:
            self.monitor.forces.clear()

    def report(self):
        if self._result is not None:
            return self._result
        p = self.dc.get_rigid_body_pose(self.base).p
        return dict(phase=self.phase, success=self.success, failure=self.failure, steps=self.steps,
                    elapsed_s=round(self.steps*self.dt, 3), phases=self.history, milestones=self.milestones,
                    right=self.right.report(), passage=self.passage.telemetry(),
                    spine_m=dict(target=self.spine_target, measured=self.spine_height,
                                 minimum=self.spine_min, maximum=self.spine_max),
                    base_xyz=[p.x,p.y,p.z], far_clearance_m=round(self.monitor.far_clearance(), 4),
                    peak_contact_N={k: round(v,2) for k,v in self.monitor.peak.items()},
                    contact_ticks=dict(self.monitor.touch_steps))

    def close(self):
        self.passage.drive(0., 0., 0.)
        self.monitor.subscription = None
