"""Run the 40 cm warehouse experiment on a composed WarehouseSceneCfg.

The input is the original box spawn and the left-arm joint waypoints. PhysX
provides the motion of the loose box and the wheel-driven base. Reference
measurements are read only when reporting the result.
"""

import json
import math
from pathlib import Path


def prepare(stage):
    """Layer the reflected arm and initial offsets without editing warehouse.usda."""
    from pxr import Gf, Usd, UsdGeom

    from .contacts import prepare_pickup_contacts
    from .place import BOX, ROOT
    from .transfer import SOURCE

    session = stage.GetSessionLayer()
    # The original source_bin scene is already composed by warehouse.usda.
    # Only the 'over' opinions for the opposite arm belong in this layer.
    layer = str(Path(__file__).resolve().with_name("left_reference.usda"))
    session.subLayerPaths.insert(0, layer)
    spawn = json.loads(Path(__file__).with_name("spawn.json").read_text(encoding="utf-8"))
    cache = UsdGeom.XformCache()
    rack = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(SOURCE)).ExtractRotation()
    with Usd.EditContext(stage, session):
        for name, path in (("box", BOX), ("base", ROOT)):
            prim = stage.GetPrimAtPath(path)
            coords = spawn[name]
            offset = rack.TransformDir(Gf.Vec3d(coords["lateral_cm"] / 100, coords["depth_cm"] / 100, 0))
            parent = cache.GetParentToWorldTransform(prim)
            translation = prim.GetAttribute("xformOp:translate")
            translation.Set(translation.Get() + parent.GetInverse().TransformDir(offset))
            if name == "box":
                rotation = prim.GetAttribute("xformOp:rotateXYZ")
                rotation.Set(rotation.Get() + Gf.Vec3d(0, 0, coords["yaw_deg"]))
            else:
                orientation = prim.GetAttribute("xformOp:orient")
                delta = Gf.Rotation(Gf.Vec3d.ZAxis(), coords["yaw_deg"]).GetQuat()
                orientation.Set(delta * orientation.Get())
    prepare_pickup_contacts(stage)
    return spawn


def measure_spawn(pose):
    """First 30 Hz sample, expressed relative to the original fixed-start poses."""
    from .drive import yaw
    from .place import BOX, ROOT

    measured = {}
    for name, path, x0, y0, yaw0 in (
        ("base", ROOT + "/base_link", -4.0, -2.44555, 90.0),
        ("box", BOX, -3.998, -1.036, -0.1357),
    ):
        (x, y, _), quat = pose(path)
        measured[name] = dict(
            lateral_cm=100 * (x - x0),
            depth_cm=100 * (y - y0),
            yaw_deg=(math.degrees(yaw(quat)) - yaw0 + 180) % 360 - 180,
        )
    return measured


def spawn_matches(measured, requested):
    """Same strict 2 mm / 0.15 degree limits as the recording batch."""
    return measured is not None and all(
        abs(measured[part][key] - value) < (0.15 if key == "yaw_deg" else 0.2)
        for part, coords in requested.items()
        for key, value in coords.items()
    )


def acceptance(report):
    """Combine the controller's physical gates with the original batch checks."""
    contacts = report["pickup_contacts"]
    extract = contacts["pick_extract"] or {}
    return {
        "first_frame_spawn": spawn_matches(report["measured_spawn"], report["warehouse_spawn"]),
        "left_reference_40cm": report["reference_side"] == "left" and report["waist_target_m"] == 0.4,
        "retargeted_source_pick": bool(report["pickup_retarget"]) and report["source_pick_complete"],
        "bilateral_close": contacts.get("pick_close", {}).get("both_hands_same_step") is True,
        "four_pad_lift": contacts.get("pick_lift", {}).get("all_four_pads_same_step") is True,
        "source_rack_clear": all(extract.get(key) is False for key in
                                 ("box_touched_source_rack", "gripper_touched_source_rack")),
        "extracted_over_44cm": report["measured_extraction_m"] > 0.44,
        "release_stable": (
            report["release_started"]
            and report["max_box_bottom_error_after_open_m"] <= 0.008
            and report["max_box_planar_shift_after_open_m"] <= 0.015
        ),
        "settled_on_second_deck_hands_clear": report["settle_time_s"] >= 1.0,
        "controller_completed": report["success"] and not report["failure"] and report["phase"] == "done",
    }


def compare_reference(report):
    """Report signed differences separately from the physical success criteria."""
    reference = json.loads(Path(__file__).with_name("reference.json").read_text(encoding="utf-8"))
    measured = dict(report)
    for axis, value in zip("xyz", report["box_origin_world_m"], strict=True):
        measured[f"box_{axis}_m"] = value
    reference["same_phase_order"] = [name for _, name in report["phases"]] == [
        name for _, name in reference["phases"]
    ]
    reference["delta"] = {
        key: None if measured[key] is None else round(measured[key] - expected, 6)
        for key, expected in reference["metrics"].items()
    }
    return reference


class Task:
    def __init__(self, scene, prepared, dt):
        from .transfer import ShelfTransfer

        if not math.isclose(dt, 1 / 60, rel_tol=1e-6):
            raise ValueError("The calibrated warehouse controller requires 60 Hz physics.")
        self.controller = ShelfTransfer(scene.stage, dt, prepared)
        self.steps = 0
        self.phases = []
        self.measured_spawn = None

    @property
    def done(self):
        return self.controller.terminal

    @property
    def phase(self):
        return self.controller.phase

    @property
    def base_command(self):
        return tuple(self.controller.drive.command)

    def step(self, frame):
        self.controller.step()
        self.steps = frame + 1
        if not self.phases or self.phases[-1][1] != self.phase:
            self.phases.append([self.steps, self.phase])

    def after_step(self, frame):
        if frame == 1:
            self.measured_spawn = measure_spawn(self.controller.pose)
            if not spawn_matches(self.measured_spawn, self.controller.spawn):
                self.controller.fail(f"First-frame spawn outside tolerance: {self.measured_spawn}")

    def report(self):
        result = self.controller.report()
        result.update(
            steps=self.steps,
            phases=self.phases,
            measured_spawn=self.measured_spawn,
            release_started=self.controller.release_xy is not None,
            settle_time_s=self.controller.settle_time,
        )
        if not self.done:
            result["failure"] = f"Stopped before completion in {self.phase}"
        result["checks"] = acceptance(result)
        result["success"] = all(result["checks"].values())
        if not result["success"] and not result["failure"]:
            result["failure"] = "Failed checks: " + ", ".join(k for k, v in result["checks"].items() if not v)
        result["reference"] = compare_reference(result)
        return result

    def close(self):
        self.controller.close()
