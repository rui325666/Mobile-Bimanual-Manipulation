"""PhysX observations for a randomized source-bin pickup."""
from pxr import PhysicsSchemaTools

from .place import BOX, SIDES, gripper

GRIPPERS = tuple(gripper(side) for side in SIDES)
PADS = {f"{gripper(side)}/gelsight_mini_gelpad_{side}_{finger}finger": (side, finger)
        for side in SIDES for finger in SIDES}


def prepare_pickup_contacts(stage):
    from pxr import PhysxSchema, Usd, UsdPhysics

    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for root in (*GRIPPERS, BOX):
            for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
                if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)


class PickupContacts:
    def __init__(self, shelf):
        from omni.physx import get_physx_simulation_interface

        self.shelf = shelf
        self.phase = None
        self.pads_this_step = set()
        self.grasp = {}
        self.extract = None
        self.subscription = get_physx_simulation_interface().subscribe_contact_report_events(self._on_contacts)

    def begin_step(self, phase):
        self.phase = phase
        self.pads_this_step.clear()
        if phase in ("pick_close", "pick_lift") and phase not in self.grasp:
            self.grasp[phase] = dict(pads_seen={side: [] for side in SIDES},
                                     both_hands_same_step=False, all_four_pads_same_step=False)
        elif phase == "pick_extract" and self.extract is None:
            self.extract = dict(box_touched_source_rack=False, gripper_touched_source_rack=False)

    def _on_contacts(self, headers, data):
        if self.phase not in ("pick_close", "pick_lift", "pick_extract"):
            return
        for header in headers:
            if not header.num_contact_data:
                continue
            paths = tuple(str(PhysicsSchemaTools.intToSdfPath(actor)) for actor in (header.actor0, header.actor1))
            if self.phase == "pick_extract":
                # Static shelves can be reported by collider path instead of actor path.
                colliders = tuple(str(PhysicsSchemaTools.intToSdfPath(c)) for c in (header.collider0, header.collider1))
                if not any(p == self.shelf or p.startswith(self.shelf + "/") for p in paths + colliders):
                    continue
            elif BOX not in paths or not any(p in PADS for p in paths):
                continue
            start = header.contact_data_offset
            # PhysX also reports separated pairs in the contact-offset shell.
            if not any(data[i].separation <= 0 or any(data[i].impulse)
                       for i in range(start, start + header.num_contact_data)):
                continue
            if self.phase == "pick_extract":
                if BOX in paths:
                    self.extract["box_touched_source_rack"] = True
                if any(p.startswith(tuple(root + "/" for root in GRIPPERS)) for p in paths + colliders):
                    self.extract["gripper_touched_source_rack"] = True
            else:
                record = self.grasp[self.phase]
                for p in paths:
                    if p in PADS:
                        side, finger = PADS[p]
                        self.pads_this_step.add((side, finger))
                        if finger not in record["pads_seen"][side]:
                            record["pads_seen"][side].append(finger)
                record["both_hands_same_step"] |= len({s for s, _ in self.pads_this_step}) == 2
                record["all_four_pads_same_step"] |= len(self.pads_this_step) == 4

    def report(self):
        return dict(**self.grasp, pick_extract=self.extract)

    def close(self):
        self.subscription = None
