"""Open a composed Mobile FR3 Duo USD stage in Isaac Lab 2.3 and check its physics.

A single scene opens interactively unless --headless or --steps is specified.
--scene all runs six isolated checks. Each prints one JSON result amid Kit logs.
"""

import argparse
import json
from pathlib import Path
import subprocess
import sys
import traceback


ROOT = "/mobile_fr3_duo_v0_2"
BASE = ROOT + "/base_link"
SCENES = ("robot", "door", "warehouse", "kitchen", "kitchen_vr", "kitchen_plate_vr_ready")
VIEWS = {
    "robot": ((2.0, 2.0, 2.0), (0.0, 0.0, 0.8)),
    "door": ((-0.68, -2.9, 1.85), (0.65, -0.75, 0.83)),
    "warehouse": ((-10.0, -4.65, 4.0), (-4.0, -2.75, 1.22)),
    "kitchen": ((-0.12, -1.06, 2.20), (1.44, 1.03, 0.69)),
    "kitchen_vr": ((-2.2, -3.4, 2.5), (0.1, -0.1, 1.0)),
    "kitchen_plate_vr_ready": ((0.95, -0.34, 1.32), (1.82, 0.59, 0.49)),
}


def emit(scene, ok, **fields):
    print(json.dumps({"event": "fr3_stage", "scene": scene, "ok": ok, **fields}, allow_nan=False), flush=True)


def prepare_stage(stage, scene):
    # Keep the files on disk intact and avoid running authored ROS command graphs.
    stage.SetEditTarget(stage.GetSessionLayer())
    for path in (ROOT + "/Graph", "/World/ROS_Cameras"):
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsActive():
            prim.SetActive(False)

    def present(path):
        prim = stage.GetPrimAtPath(path)
        return bool(prim and prim.IsActive() and prim.IsDefined() and prim.IsLoaded())

    required = [BASE]
    if scene == "door":
        hinge = "/model_door001_vali_gate_welded/E_leaf_2/RevoluteJoint_door001"
        required.append(("/World" if present("/World" + hinge) else ROOT) + hinge)
    elif scene == "warehouse":
        required.extend(("/World/LogisticBox_01", "/World/HeavyDutySteelShelving_Left",
                         "/World/HeavyDutySteelShelving_Right"))
    elif scene.startswith("kitchen"):
        dishwasher = "/World/Kitchen/Dishwasher054_01"
        required.extend((dishwasher + "/Dishwasher054_Door001", dishwasher + "/Dishwasher054_Container001",
                         "/World/TaskAssets/Plate01"))
    missing = [path for path in required if not present(path)]
    if missing:
        raise RuntimeError("Missing, inactive or unloaded prim(s): " + ", ".join(missing))
    from pxr import UsdGeom
    # Ignore a zero-instance paint tool in the sink asset that has a stale prototype.
    paint = stage.GetPrimAtPath("/World/Kitchen/Sink054_01/PaintTool/cube_03fc9/pointInstancer")
    if paint and not paint.GetAttribute("protoIndices").Get():
        paint.SetActive(False)
    # As in the original task launchers, expand only the selected visual instances.
    # This keeps wrist and chassis meshes attached to their links during RTX updates.
    body = ["base_link", "argo_drive_front_link", "caster_front_left_fixed_link",
            "caster_front_left_link", "franka_spine", "mount_link", "head_link",
            "rocker_arm_link", "argo_drive_rear_link", "caster_rear_right_fixed_link",
            "caster_rear_right_link"]
    body.extend(f"{side}_fr3v2_link{i}" for side in ("left", "right") for i in range(8))
    for side, hand in (("left", "left__Robotiq_2F_85"), ("right", "right_Robotiq_2F_85")):
        body.extend(f"{side}_Robotiq_2F_85/{hand}/{link}"
                    for link in ("base_link", "left_outer_finger", "right_outer_finger"))
        body.append(f"{side}_d405_camera_with_mount/d405_camera_link")
        gripper = f"{ROOT}/{side}_Robotiq_2F_85/{hand}"
        for finger in ("left", "right"):
            case = f"{gripper}/gelsight_mini_case_{side}_{finger}finger"
            for path in (case + "/case", case + "/plate", f"{gripper}/{finger}_inner_finger/visuals"):
                UsdGeom.Imageable(stage.GetPrimAtPath(path)).MakeVisible()
    for link in body:
        visual = stage.GetPrimAtPath(f"{ROOT}/{link}/visuals")
        if not visual:
            raise ValueError(f"Missing visual on {link}")
        if visual.IsInstanceable():
            visual.SetInstanceable(False)
        UsdGeom.Imageable(visual).MakeVisible()

    return required


def simulate(app, args, usd):
    import numpy as np
    import omni.usd
    from isaaclab.sim import SimulationCfg, SimulationContext
    from isaacsim.core.prims import SingleArticulation

    context = omni.usd.get_context()
    if not context.open_stage(str(usd)):
        raise RuntimeError(f"Could not open {usd}")
    prims = prepare_stage(context.get_stage(), args.scene)
    physics_path = "/World/PhysicsScene" if args.scene == "warehouse" else "/physicsScene"
    sim = SimulationContext(SimulationCfg(dt=1 / 60, device="cpu", use_fabric=False,
                                          physics_prim_path=physics_path))
    # Kit 5.1 can keep its own Fabric output enabled even when use_fabric=False.
    # Keep the chassis, fingertips and wrist meshes on the same USD transform path.
    from isaacsim.core.simulation_manager import SimulationManager
    SimulationManager.enable_fabric(False)
    if not args.headless:
        sim.set_camera_view(*VIEWS[args.scene])
    sim.reset()
    robot = SingleArticulation(BASE, reset_xform_properties=False)
    robot.initialize()
    expected = {f"{side}_fr3v2_joint{i}" for side in ("left", "right") for i in range(1, 8)}
    expected.update(("left_right_finger_joint", "right_right_finger_joint", "franka_spine_vertical_joint"))
    missing = expected.difference(robot.dof_names)
    if missing:
        raise RuntimeError("Missing robot DOFs: " + ", ".join(sorted(missing)))
    dofs = int(robot.num_dof)

    def check_state(step):
        q = np.asarray(robot.get_joint_positions())
        dq = np.asarray(robot.get_joint_velocities())
        pos, rot = robot.get_world_pose()
        for name, values, size in (("positions", q, dofs), ("velocities", dq, dofs),
                                   ("base position", pos, 3), ("base orientation", rot, 4)):
            data = np.asarray(values, dtype=float)
            if data.size != size or not np.isfinite(data).all():
                raise RuntimeError(f"Invalid robot {name} at step {step}")

        return np.asarray(pos, dtype=float).reshape(3).copy()

    from pxr import UsdGeom
    monitored = {
        "door": ["/World/model_door001_vali_gate_welded/E_leaf_2",
                 "/World/model_door001_vali_gate_welded/E_handle_4"],
        "warehouse": ["/World/LogisticBox_01"],
        "kitchen": ["/World/Kitchen/Dishwasher054_01/Dishwasher054_Door001",
                    "/World/Kitchen/Dishwasher054_01/Dishwasher054_Container001",
                    "/World/TaskAssets/Plate01/Kitchen_Disk001_01"],
    }.get(args.scene.split("_")[0], [])

    def body_positions():
        cache = UsdGeom.XformCache()
        values = {}
        for name in monitored:
            prim = context.get_stage().GetPrimAtPath(name)
            position = np.asarray(cache.GetLocalToWorldTransform(prim).ExtractTranslation())
            if not np.isfinite(position).all():
                raise RuntimeError(f"Invalid world position: {name}")
            values[prim.GetName()] = position.round(6).tolist()
        return values

    initial_objects = body_positions()
    initial_position = check_state(0)
    final_position = initial_position
    start = int(sim.current_time_step_index)
    steps = stalled = 0
    while app.is_running() and not sim.is_stopped() and (not args.steps or steps < args.steps):
        sim.step(render=not args.headless)
        if sim.is_stopped():
            break
        completed = int(sim.current_time_step_index) - start
        stalled = stalled + 1 if completed <= steps else 0
        if stalled >= 10:
            raise RuntimeError(f"Physics clock stalled at step {steps}")
        steps = completed
        final_position = check_state(steps)
    if steps < (args.steps or 1):
        raise RuntimeError(f"Physics stopped after {steps} steps, expected {args.steps or 1} or more")
    return dict(steps=steps, dofs=dofs, dt=float(sim.get_physics_dt()), finite=True,
                base_start_m=initial_position.round(5).tolist(), base_end_m=final_position.round(5).tolist(),
                objects_start_m=initial_objects, objects_end_m=body_positions(), prims=prims)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--assets", type=Path, default=Path(__file__).resolve().parent / "assets",
                        help="Directory containing .usda entry points")
    parser.add_argument("--mode", choices=["view"], default="view", help="Asset inspection only")
    parser.add_argument("--scene", choices=(*SCENES, "all"), default="door")
    parser.add_argument("--headless", action="store_true", help="Skip the viewport and rendering during stepping")
    parser.add_argument("--steps", type=int, help="Default 60 in headless or all mode, otherwise run until closed")
    args = parser.parse_args()
    if args.steps is None:
        args.steps = 60 if args.headless or args.scene == "all" else 0
    if args.steps < 0 or (not args.steps and (args.headless or args.scene == "all")):
        parser.error("Headless and all modes require positive --steps. Interactive mode also accepts zero.")
    args.assets = args.assets.expanduser().resolve()
    if args.scene == "all":
        failed = []
        for name in SCENES:
            cmd = [sys.executable, "-u", str(Path(__file__).resolve()), "--assets", str(args.assets),
                   "--scene", name, "--steps", str(args.steps)]
            if args.headless:
                cmd.append("--headless")
            # Kit can terminate before the script returns. Require its JSON result as well.
            passed = False
            with subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True, errors="replace") as process:
                for line in process.stdout:
                    print(line, end="", flush=True)
                    if line.startswith('{"event": "fr3_stage"'):
                        result = json.loads(line)
                        passed = result["scene"] == name and result["ok"]
            if process.returncode or not passed:
                failed.append(name)
        emit("all", not failed, failed=failed)
        return int(bool(failed))

    app = None
    try:
        usd = args.assets / (args.scene + ".usda")
        if not usd.is_file():
            raise FileNotFoundError(usd)
        from isaaclab.app import AppLauncher

        launcher = AppLauncher(headless=args.headless, device="cpu",
                               kit_args="--/app/extensions/registryEnabled=false")
        app = launcher.app
        result = simulate(app, args, usd)
        emit(args.scene, True, **result)
        return 0
    except Exception as exc:
        traceback.print_exc()
        emit(args.scene, False, error=str(exc))
        if app is not None:
            app._app.post_quit(1)
        return 1
    finally:
        if app is not None:
            # No capture or file writes are pending in this read-only viewer.
            app.close(skip_cleanup=True)


if __name__ == "__main__":
    raise SystemExit(main())
