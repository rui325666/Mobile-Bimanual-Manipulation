"""Start one isolated Isaac Lab process. All paths are relative to the install or supplied by the caller."""

import argparse
import json
import os
import sys
import traceback
from pathlib import Path


def options(task):
    parser = argparse.ArgumentParser(description=f"Mobile FR3 Duo · {task}")
    parser.add_argument("--assets", type=Path, default=Path(__file__).resolve().parent / "assets")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--steps", type=int, help="Physics steps (auto: stop at completion or this limit)")
    parser.add_argument("--control", choices=("demo", "hold", "rmpflow", "vr", "auto"), default="demo")
    if task == "kitchen":
        parser.add_argument("--start", choices=("closed", "manual", "ready"), default="closed")
    parser.add_argument("--tactile", action="store_true", help="Render four TacEx GelSight Mini sensors")
    parser.add_argument("--probe", nargs="?", const="right_left",
                        choices=("left_left", "left_right", "right_left", "right_right"),
                        help="Test contact on one pad while holding pose")
    parser.add_argument("--rgb", action="store_true", help="Render the head and both wrist cameras")
    parser.add_argument("--record", type=Path, help="New HDF5 episode at 30 Hz")
    parser.add_argument("--vr-port", type=int, default=47621)
    parser.add_argument("--report", type=Path, help="New JSON file with execution metrics")
    args = parser.parse_args()
    args.task = task
    args.scene = task
    if task == "kitchen":
        args.scene = {"closed": "kitchen", "manual": "kitchen_vr", "ready": "kitchen_plate_vr_ready"}[args.start]
    if args.control == "auto":
        from .automatic import STEP_LIMIT
        if args.scene != task:
            parser.error("Automatic kitchen starts with the dishwasher closed")
        if args.steps is None:
            args.steps = STEP_LIMIT[task]
    if args.steps is None:
        args.steps = 120 if args.headless else 0
    if args.steps < 0 or (args.headless and not args.steps):
        parser.error("Choose a positive step count for headless execution")
    if args.probe:
        if args.control not in ("demo", "hold") or (args.steps and args.steps < 8):
            parser.error("The contact probe needs a stationary robot and at least 8 steps")
        args.control, args.tactile = "hold", True
    if args.record and args.steps == 1:
        parser.error("At least two physics steps are required to record a sample")
    if not 1 <= args.vr_port <= 65535:
        parser.error("Invalid VR port")
    if args.record and args.report and args.record.resolve() == args.report.resolve():
        parser.error("Use distinct files for --record and --report")
    for out in (args.record, args.report):
        if out and out.exists():
            parser.error(f"Output already exists: {out}")
    args.usd = args.assets.resolve() / (args.scene + ".usda")
    if not args.usd.is_file():
        parser.error(f"Missing {args.usd}. Install a local pack or set FR3_ASSETS_DIR.")
    return args


def main(task):
    args = options(task)
    kitchen_cycle = args.control == "auto" and task == "kitchen"
    if kitchen_cycle:
        # Process-local settings used by the 30 Hz full-cycle launcher.
        os.environ.update(OPENBLAS_NUM_THREADS="1", OMP_NUM_THREADS="1", PXR_WORK_THREAD_LIMIT="3")
    from isaaclab.app import AppLauncher

    kit_args = "--/app/extensions/registryEnabled=false"
    settings = {}
    if kitchen_cycle:
        kit_args += " --/plugins/carb.tasking.plugin/threadCount=3"
        settings.update(multi_gpu=False, width=256 if args.headless else 1280,
                        height=144 if args.headless else 720)
    if args.control in ("rmpflow", "vr") or (args.control == "auto" and task in ("door", "kitchen")):
        kit_args += " --enable isaacsim.robot_motion.motion_generation"
    app = AppLauncher(headless=args.headless, device="cpu", enable_cameras=args.rgb or args.tactile or kitchen_cycle,
                      kit_args=kit_args, **settings).app
    failed = False
    try:
        from .runtime import run
        result = run(app, args)
        failed = "automatic" in result and not result["automatic"]["success"]
        message = json.dumps(dict(event="fr3_demo", ok=not failed, **result), allow_nan=False)
        if args.report:
            args.report.parent.mkdir(parents=True, exist_ok=True)
            with args.report.open("x") as stream:
                stream.write(message + "\n")
        print(message, flush=True)
        if failed:
            app._app.post_quit(1)
    except Exception:
        traceback.print_exc()
        failed = True
        app._app.post_quit(1)
    finally:
        app.close(skip_cleanup=True)
    if failed:
        sys.exit(1)
