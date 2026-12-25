"""Open the loaded dishwasher and take its plate to the stove-side counter in one run."""
import math

from .door_skill import DoorSkill, PLANS
from .plate_transfer import DOOR, PLATE, PlateTransfer
from .rack_clearance import RACK


class FullPlateCycle:
    def __init__(self, stage, root):
        self.stage = stage
        self.root = root
        self.plate_slot = 5
        self.opening = DoorSkill(stage, root, PLANS / "opening.npz", initialize_state=True)
        self.transfer = PlateTransfer(stage, root, self.plate_slot)
        self.rack = None
        self.rack_start = None
        self.transfer_start = None
        self.initial_rack_x = None
        self.phase = "open dishwasher"
        self.events = [(0, self.phase)]
        # The reference rack trial started at the 29 s opening endpoint.
        self.opening_frames = self.opening.end_step + 12
        self.rack_frames = 1422
        self.end_step = self.opening_frames + self.rack_frames + self.transfer.end_step + 120

    @property
    def base_command(self):
        if self.transfer_start is not None:
            return self.transfer.base_command
        if self.rack is not None:
            return self.rack.base_drive.base_command
        return (0., 0., 0.)

    def mark(self, frame, phase):
        if self.phase != phase:
            self.phase = phase
            self.events.append((frame, phase))
            print(f"[FULL CYCLE] {frame/60:.2f}s {phase}", flush=True)

    def door_angle(self):
        x, y, _, _ = self.transfer.body(DOOR)["rotation"]
        return math.degrees(math.acos(max(-1., min(1., 1-2*(x*x+y*y)))))

    def park(self):
        """Engage the two roller brakes at their measured positions."""
        from omni.isaac.dynamic_control import _dynamic_control

        dc = _dynamic_control.acquire_dynamic_control_interface()
        art = dc.get_articulation(self.root+"/base_link")
        for index in (1, 3):
            wheel = self.transfer.wheels[index]
            dof = dc.find_articulation_dof(art, f"tmrv0_2_joint_{index}")
            if not dof:
                raise RuntimeError("Could not read the powered wheel while parking")
            wheel.GetTargetVelocityAttr().Set(0.)
            wheel.GetTargetPositionAttr().Set(math.degrees(dc.get_dof_position(dof)))
            wheel.GetStiffnessAttr().Set(400000.)

    def step(self, frame):
        if self.initial_rack_x is None:
            self.initial_rack_x = self.transfer.body(RACK)["position"][0]
        if frame < self.opening_frames:
            self.opening.step(frame)
            if frame == 660:
                self.mark(frame, "left gripper nudges the door")
            if frame == 1212:
                self.mark(frame, "right gripper opens the door")
            return
        if self.rack is None:
            angle = self.door_angle()
            if not 76 <= angle <= 84:
                raise RuntimeError(f"Cannot begin pulling the upper rack at door angle {angle:.2f} deg")
            self.rack_start = frame
            self.rack = DoorSkill(self.stage, self.root, PLANS / "rack.npz", initialize_state=False)
            self.mark(frame, "reach upper rack handle")
        rack_time = frame - self.rack_start
        if rack_time < self.rack.end_step:
            self.rack.step(rack_time)
            self.end_step = self.rack_start + self.rack.end_step + self.transfer.end_step + 120
            if self.rack.clearance_granted_at is not None:
                self.mark(frame, "pull upper rack")
            return
        if self.transfer_start is None:
            xyz = self.transfer.body(PLATE)["position"]
            rack_x = self.transfer.body(RACK)["position"][0]
            extension = self.initial_rack_x - rack_x
            base = self.transfer.body(self.transfer.base_path)["position"]
            print(f"[FULL CYCLE] Handoff | upper rail {extension:.4f} m | dish {xyz} | base {base}", flush=True)
            if extension < .24 or not .39 < xyz[2] < .49:
                raise RuntimeError("Upper rack and dish did not reach the pickup area")
            self.park()
            self.transfer_start = frame
        local = frame-self.transfer_start
        self.transfer.step(local)
        if self.transfer.events:
            self.mark(frame, self.transfer.events[-1][1])
        self.end_step = self.transfer_start + self.transfer.end_step + 120
