"""Run the closed-door slot-five experiment on the composed KitchenSceneCfg."""
import math

from ...view_stage import ROOT
from .full_cycle import FullPlateCycle
from .monitor import CycleMonitor, compare_reference


def configure_render(render):
    """Match the rendered Lab reset that preceded the historical kitchen rollout."""
    render.dlss_mode = 2
    render.enable_ambient_occlusion = True
    render.samples_per_pixel = 2
    render.carb_settings = {"/rtx/post/histogram/enabled": False}


def prepare_viewport():
    # The offscreen viewport has to update during sim.reset() even when
    # no RGB observations are recorded. No extra physics steps are added.
    from omni.kit.viewport.utility import get_active_viewport

    viewport = get_active_viewport()
    if viewport:
        viewport.resolution = (256, 144)
        viewport.updates_enabled = True


def prepare(stage):
    """Author initial drives and contact reporting before PhysX parses the stage."""
    import carb
    from pxr import PhysxSchema, Usd, UsdGeom, UsdPhysics

    from ...tactile.gelsight import PADS, _paths

    # Keep the authored slot-five plate pose and all existing contact materials.
    # The physical pad bodies are required even when optical rendering is off.
    gels = tuple(_paths(key)[1] for key in PADS)
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for path in gels:
            body = stage.GetPrimAtPath(path)
            if not body or not body.HasAPI(UsdPhysics.RigidBodyAPI):
                raise RuntimeError(f"Missing physical GelSight pad at {path}")
            for prim in Usd.PrimRange(body):
                if prim.IsA(UsdGeom.Mesh) and not prim.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI.Apply(prim)
                    UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("convexHull")
            PhysxSchema.PhysxContactReportAPI.Apply(body).CreateThresholdAttr(0.)
        carb.settings.get_settings().set_bool("/physics/disableContactProcessing", False)
        return FullPlateCycle(stage, ROOT), gels


class Task:
    """Send drive targets before physics and score live bodies after physics."""

    def __init__(self, scene, prepared, dt):
        if not math.isclose(dt, 1 / 60, rel_tol=1e-6):
            raise ValueError("The dishwasher motor plans require exactly 60 physics ticks per second")
        self.skill, gels = prepared
        if self.skill.stage != scene.stage:
            raise RuntimeError("The kitchen task must run on the prepared USD stage")
        self.monitor = CycleMonitor(self.skill, gels)
        # Adjacent plate guides are 68 mm apart. Refuse an open-rack or wrong-slot
        # scene instead of resetting or pinning the freely moving plate.
        xyz = self.monitor.poses[0][3][:3]
        if math.dist(xyz, (2.13428, .47001, .44328)) > .02 or self.skill.door_angle() >= 3:
            raise RuntimeError(f"Expected a closed dishwasher with the plate in slot 5, got plate at {xyz}")
        self.done = False
        self.failure = None

    @property
    def phase(self):
        return self.skill.phase

    @property
    def base_command(self):
        return self.skill.base_command

    def step(self, frame):
        try:
            self.skill.step(frame)
        except RuntimeError as exc:
            # Preserve the partial trajectory and rejection reason for the report.
            self.failure = str(exc)

    def after_step(self, frame):
        tick = frame + 1
        self.monitor.sample(tick)
        self.done = self.failure is not None or tick >= self.skill.end_step

    def report(self):
        result = self.monitor.verify()
        failed = [name for name, passed in result["checks"].items() if not passed]
        reason = self.failure
        if not self.done:
            reason = f"Stopped before completion in {self.phase}"
        elif not reason and failed:
            reason = "Failed checks: " + ", ".join(failed)
        result.update(
            success=self.done and self.failure is None and result["passed"],
            failure=reason,
            phase=self.phase,
            reference=compare_reference(result),
        )
        return result

    def close(self):
        """No callbacks to unregister. Contact reports are polled after each step."""
