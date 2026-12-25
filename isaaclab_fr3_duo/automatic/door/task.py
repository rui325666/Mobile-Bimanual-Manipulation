"""Run the recorded 0.40 m lift, bilateral grasp and compact arm return experiment.

All motion is commanded through the live PhysX articulation. Only the comparison
in report() reads the historic result. No recorded states are replayed.
"""
import json
from pathlib import Path


def prepare(stage):
    """Enable contact reports on the existing stage before PhysX parses it."""
    from ...scenes.door import GATE
    from .door_open_task import prepare_door_contacts

    prepare_door_contacts(stage, GATE)
    return GATE


def compare_reference(report):
    """Compare the original phase order and signed measurement differences."""
    reference = json.loads(Path(__file__).with_name("reference.json").read_text(encoding="utf-8"))
    measured = {
        "steps": report["steps"],
        "elapsed_s": report["elapsed_s"],
        "handle_travel_deg": report["right"]["handle_travel_deg"],
        "handoff_angle_deg": report["passage"]["handoff_angle_deg"],
        "max_leaf_deg": report["right"]["max_leaf_deg"],
        "far_clearance_m": report["far_clearance_m"],
        "base_x_m": report["base_xyz"][0],
        "base_y_m": report["base_xyz"][1],
    }
    expected = [name for _, name in reference["phases"]]
    actual = [name for _, name in report["phases"]]
    reference["same_phase_order"] = actual == expected
    reference["delta"] = {
        key: None if value is None else round(value - reference["metrics"][key], 6)
        for key, value in measured.items()
    }
    return reference


class Task:
    def __init__(self, scene, prepared, dt):
        from omni.isaac.dynamic_control import _dynamic_control

        from ...view_stage import BASE
        from .door_open_task import DoorOpenTask

        dc = _dynamic_control.acquire_dynamic_control_interface()
        robot = dc.get_articulation(BASE)
        if not robot:
            raise RuntimeError(f"Missing live door robot articulation at {BASE}")
        self.controller = DoorOpenTask(
            scene.stage, dc, robot, prepared, dt, compact_return=True, bilateral_grasp=True
        )

    @property
    def done(self):
        return self.controller.terminal

    @property
    def phase(self):
        return self.controller.phase

    @property
    def base_command(self):
        return tuple(self.controller.passage.cmd_vel)

    def step(self, frame):
        self.controller.step()

    def after_step(self, frame):
        """Contact callbacks accumulate impulses for the next controller tick."""

    def report(self):
        # Keep the controller's terminal snapshot immutable.
        result = dict(self.controller.report())
        result["parameters"] = self.controller.parameters
        # These come from the live state transitions, independently of the
        # reference measurements. The controller owns the success decision.
        result["checks"] = {
            "right_pad_grasp": result["right"]["grasped"],
            "lever_turned": "right/push" in result["milestones"],
            "leaf_opened": result["right"]["ready"],
            "left_contact_handoff": result["passage"]["release_right"],
            "right_released": result["right"]["released"],
            "base_stopped_beyond_jamb": result["passage"]["done"],
            "no_obstruction": self.controller.monitor.obstruction is None,
        }
        result["reference"] = compare_reference(result)
        if not self.done:
            result["failure"] = f"Stopped before completion in {self.phase}"
        return result

    def close(self):
        self.controller.close()
