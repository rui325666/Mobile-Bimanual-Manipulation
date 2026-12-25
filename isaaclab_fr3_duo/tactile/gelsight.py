"""Four existing GelSight Mini cameras → calibrated depth → TacEx Taxim RGB."""
from dataclasses import dataclass
import math
import os

import numpy as np
import torch
from pxr import Gf, Usd, UsdGeom

import isaaclab.sim as sim_utils
from isaaclab.assets import RigidObjectCfg
from isaaclab.sensors import ContactSensorCfg, TiledCameraCfg

from .optics import optical_model, render_depth


HANDS = {
    "left": "/mobile_fr3_duo_v0_2/left_Robotiq_2F_85/left__Robotiq_2F_85",
    "right": "/mobile_fr3_duo_v0_2/right_Robotiq_2F_85/right_Robotiq_2F_85",
}
PADS = tuple(f"{arm}_{finger}" for arm in HANDS for finger in ("left", "right"))
WIDTH, HEIGHT = 160, 120
PROBE_PATH = "/World/GelSightProbe"
PARK = (0., 0., 9.)


def _paths(key):
    arm, finger = key.split("_")
    hand = HANDS[arm]
    case = f"{hand}/gelsight_mini_case_{key}finger"
    gel = f"{hand}/gelsight_mini_gelpad_{key}finger"
    covers = (case + "/case", case + "/plate", f"{hand}/{finger}_inner_finger/visuals")
    return case + "/Camera", gel, covers


def _device():
    return "cuda" if torch.cuda.is_available() else "cpu"


def add_gelsight(cfg, probe=False):
    """Add depth sensors to the populated scene configuration BEFORE InteractiveScene(cfg)."""
    import omni.usd

    if cfg.num_envs != 1:
        raise ValueError("The FR3 Duo USD has one robot and four fixed camera paths.")
    if probe is True:
        probe = "right_left"
    if probe and probe not in PADS:
        raise ValueError(f"Choose a probe pad from {PADS}")
    optical_model(_device())  # fail early on missing calibration or incompatible torch-scatter
    stage = omni.usd.get_context().get_stage()
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for key in PADS:
            path, _, _ = _paths(key)
            camera = UsdGeom.Camera.Get(stage, path)
            if not camera:
                raise RuntimeError(f"Missing GelSight camera at {path}")
            # Preserve the authored camera pose. Values match the task optical calibration.
            camera.GetFocalLengthAttr().Set(1.05)
            camera.GetFocusDistanceAttr().Set(0.028)
            camera.GetHorizontalApertureAttr().Set(0.02525 * 0.85 / 0.028)
            camera.GetVerticalApertureAttr().Set(0.02075 * 0.85 / 0.028)
            camera.GetClippingRangeAttr().Set(Gf.Vec2f(0.024, 0.034))
            sensor = TiledCameraCfg(
                prim_path=path, spawn=None, width=WIDTH, height=HEIGHT,
                data_types=["depth"], update_period=0., depth_clipping_behavior="none",
            )
            setattr(cfg, "gs_" + key, sensor)

    if probe:
        if stage.GetPrimAtPath(PROBE_PATH):
            raise RuntimeError(f"Probe path already occupied: {PROBE_PATH}")
        cfg.gs_probe = RigidObjectCfg(
            prim_path=PROBE_PATH,
            init_state=RigidObjectCfg.InitialStateCfg(pos=PARK),
            spawn=sim_utils.SphereCfg(
                radius=0.004, rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=True),
                collision_props=sim_utils.CollisionPropertiesCfg(), activate_contact_sensors=True,
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.9, 0.25, 0.05)),
            ),
        )
        cfg.gs_contact = ContactSensorCfg(
            prim_path=PROBE_PATH, filter_prim_paths_expr=[_paths(probe)[1]], update_period=0.,
        )


def _capture_depth(scene):
    """Hide 12 visual covers for the optical pass only. Keep all collisions active."""
    stage, sim = scene.stage, scene.sim
    before = sim.current_time_step_index
    saved = []
    frames = []
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        try:
            for key in PADS:
                for path in _paths(key)[2]:
                    visibility = UsdGeom.Imageable(stage.GetPrimAtPath(path)).GetVisibilityAttr()
                    saved.append((visibility, visibility.Get()))
                    visibility.Set(UsdGeom.Tokens.invisible)
            # Allow the visibility edits to reach RTX without advancing the physics clock.
            sim.render()
            sim.render()
            for key in PADS:
                sensor = scene.sensors["gs_" + key]
                # scene.update(dt) has already advanced the sensor clock.
                sensor.update(dt=0.0, force_recompute=True)
                depth = sensor.data.output["depth"]
                if depth.shape != (1, HEIGHT, WIDTH, 1) or not (depth > 0).any():
                    raise RuntimeError(f"No usable depth frame from {key}: {tuple(depth.shape)}")
                frames.append(depth[0, ..., 0].clone())
        finally:
            for attr, value in saved:
                attr.Set(value)
            if sim.has_gui():
                sim.render()
                sim.render()
    if before != sim.current_time_step_index:
        raise RuntimeError("A physics step occurred during tactile capture")
    return torch.stack(frames)


@dataclass
class _Probe:
    pad: str
    baseline: np.ndarray
    samples: int = 0
    peak_mm: float = 0.
    peak_force_n: float = 0.
    changed_pixels: int = 0
    contact_frames: int = 0
    distance_m: float = 0.031
    recorded_contact: bool = False

    def update(self, scene, image, indentation):
        self.samples += 1
        forces = scene.sensors["gs_contact"].data.force_matrix_w
        force = float(torch.linalg.vector_norm(forces))
        if not math.isfinite(force):
            raise RuntimeError("Nonfinite probe contact force")
        if self.samples <= 2:
            self.baseline = image.copy()
        elif self.samples <= 5:
            self.peak_mm = max(self.peak_mm, indentation)
            self.peak_force_n = max(self.peak_force_n, force)
            if indentation > 0 and force > 0:
                changed = int(np.any(self.baseline != image, axis=2).sum())
                if changed:
                    self.contact_frames += 1
                    if self.samples == 4:
                        self.recorded_contact = True
                    self.changed_pixels = max(self.changed_pixels, changed)

        # Brief contact with a real collider. The extra render pass never steps physics.
        if 2 <= self.samples <= 4:
            path = _paths(self.pad)[0]
            camera = scene.stage.GetPrimAtPath(path)
            transform = UsdGeom.XformCache().GetLocalToWorldTransform(camera)
            eye = transform.ExtractTranslation()
            axis = transform.TransformDir(Gf.Vec3d(0, 0, -1)).GetNormalized()
            # The finger can move away as the hand settles. If the first
            # approach missed, advance the physical sphere by one extra mm.
            if self.samples == 3 and self.contact_frames == 0:
                self.distance_m -= 0.001
            point = eye + axis * self.distance_m
        elif self.samples == 5:
            point = PARK
        else:
            return
        pose = torch.tensor([[*point, 1., 0., 0., 0.]], dtype=torch.float32, device=scene.device)
        scene.rigid_objects["gs_probe"].write_root_pose_to_sim(pose)
        # CPU PhysX does not mirror a kinematic tensor write back to USD.
        # Sync the same pose for RTX, otherwise it still renders the parked sphere.
        with Usd.EditContext(scene.stage, scene.stage.GetSessionLayer()):
            translation = scene.stage.GetPrimAtPath(PROBE_PATH).GetAttribute("xformOp:translate")
            if not translation or not translation.Set(Gf.Vec3d(*point)):
                raise RuntimeError("Cannot sync the probe's kinematic pose to RTX")


def read_gelsight(scene, dt):
    """After scene.update(dt) and the full-visual render, return four independent HWC RGB8 frames."""
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("Expected a positive sample interval")
    depth = _capture_depth(scene)
    images, press = render_depth(depth, _device())
    result = {name: frame.copy() for name, frame in zip(PADS, images)}
    scene._gs_mm = dict(zip(PADS, map(float, np.abs(press))))
    if "gs_contact" in scene.sensors:
        if not hasattr(scene, "_gs_test"):
            gel = scene.cfg.gs_contact.filter_prim_paths_expr[0]
            key = next(k for k in PADS if _paths(k)[1] == gel)
            scene._gs_test = _Probe(key, result[key])
        key = scene._gs_test.pad
        if os.getenv("FR3_PROBE_DEBUG") == "1" and scene._gs_test.samples < 9:
            cache = UsdGeom.XformCache()
            camera = scene.stage.GetPrimAtPath(_paths(key)[0])
            probe = scene.stage.GetPrimAtPath(PROBE_PATH)
            camera_inv = cache.GetLocalToWorldTransform(camera).GetInverse()
            probe_xyz = cache.GetLocalToWorldTransform(probe).ExtractTranslation()
            local = camera_inv.Transform(probe_xyz)
            frames = depth.reshape(4, -1)
            print("[probe]", scene._gs_test.samples + 1,
                  "probe_local_mm", tuple(round(x*1000,3) for x in local),
                  "force", float(torch.linalg.vector_norm(scene.sensors["gs_contact"].data.force_matrix_w)),
                  "min_mm", (frames.amin(1)*1000).tolist(),
                  "finite_px", frames.isfinite().sum(1).tolist(),
                  "center_mm", (depth[:, HEIGHT//2, WIDTH//2]*1000).tolist(), flush=True)
        scene._gs_test.update(scene, result[key], scene._gs_mm[key])
    return result


def indentation_mm(scene):
    """Peak optical indentation in millimetres for each pad in the last read."""
    return dict(scene._gs_mm)


def verify_probe(scene):
    """Require an optical response and actual filtered PhysX contact on the test pad."""
    test = getattr(scene, "_gs_test", None)
    if test is None or test.samples < 6:
        raise RuntimeError("Enable the probe and sample at least six times, once per physics step.")
    report = {"pad": test.pad, "peak_mm": test.peak_mm, "peak_force_n": test.peak_force_n,
              "changed_pixels": test.changed_pixels, "samples": test.samples,
              "contact_frames": test.contact_frames, "contact_at_step_4": test.recorded_contact}
    if not test.recorded_contact:
        raise RuntimeError(f"No confirmed optical and physical probe response: {report}")
    return report
