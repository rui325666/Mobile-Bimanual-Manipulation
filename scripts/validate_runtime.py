"""Reproduce the FR3 Duo checks in fresh processes. No real headset or ROS bridge is used."""

import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import socket
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SCENES = ("door", "warehouse", "kitchen")


@contextmanager
def synthetic_input():
    """Send commands only to a dedicated, ephemeral loopback port."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        port = str(sock.getsockname()[1])
    sender = subprocess.Popen([sys.executable, "-B", "-m", "isaaclab_fr3_duo.teleop.sender",
                               "--source", "synthetic", "--mobile", "--port", port], cwd=ROOT)
    try:
        yield port
    finally:
        if sender.poll() is None:
            sender.terminate()
        sender.wait(timeout=10)


def tracking(path):
    """Compare post-step world TCP positions to the command associated with that step."""
    import h5py
    import numpy as np
    with h5py.File(path) as f:
        measured = f["state"][:, 15:29].reshape(-1, 2, 7)
        target = f["action"][:, :14].reshape(-1, 2, 7)
    error_mm = 1000 * np.linalg.norm(measured[:, :, :3] - target[:, :, :3], axis=2)
    rise_mm = 1000 * (measured[59, :, 2] - target[0, :, 2])
    summary = dict(mean_error_mm=error_mm.mean(axis=0).tolist(), peak_error_mm=error_mm.max(axis=0).tolist(),
                   actual_rise_at_step_120_mm=rise_mm.tolist())
    if not np.isfinite(error_mm).all() or error_mm.mean(axis=0).max() > 15 or rise_mm.min() < 15:
        raise RuntimeError(f"Free-space tracking check failed: {summary}")
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="New directory for logs, reports and episodes")
    parser.add_argument("--full", action="store_true", help="Also run RMPflow, RGB, contact probes and VR loopback")
    parser.add_argument("--all-pads", action="store_true", help="Test the other three pads on the door robot")
    args = parser.parse_args()
    if args.all_pads and not args.full:
        parser.error("Use --all-pads with --full")
    folder = args.output.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ, FR3_PYTHON=sys.executable, PYTHONDONTWRITEBYTECODE="1")
    results = {}

    def command(label, cmd):
        path = folder / (label + ".log")
        print(f"Running {label}", flush=True)
        with path.open("x") as stream:
            run = subprocess.run(cmd, cwd=ROOT, env=env, stdout=stream, stderr=subprocess.STDOUT, timeout=360)
        log = path.read_text(errors="replace")
        if run.returncode or "[Error]" in log or "Traceback (most recent call last)" in log:
            raise RuntimeError(f"{label} failed. See {path}")

    def demo(label, task, steps, *flags, record=False):
        report = folder / (label + ".json")
        cmd = ["bash", "run.sh", "demo", task, "--headless", "--steps", str(steps),
               "--report", str(report), *flags]
        if record:
            episode = folder / (label + ".h5")
            cmd.extend(["--record", str(episode)])
        command(label, cmd)
        result = json.loads(report.read_text())
        if not (result["ok"] and result["steps"] == steps and result["dofs"] == 36):
            raise RuntimeError(f"{label} did not complete")
        mode = result["control"]
        if mode == "demo":
            for name, motion in result["peak_displacement"].items():
                threshold = 0.02 if "spine" in name else 0.08
                if motion < threshold:
                    raise RuntimeError(f"{label} barely moved {name}: {motion}")
        if mode == "rmpflow":
            rmp = result["rmpflow"]
            if rmp["solves"] != steps * 2 or min(rmp["peak_fk_displacement_m"]) < 0.005:
                raise RuntimeError(f"Missing dual-arm motion: {label}")
        if mode == "vr" and (not result["vr"]["accepted"] or not result["rmpflow"]["solves"]):
            raise RuntimeError("No VR packets reached the controller")
        if record:
            if result["recorded_frames"] != steps // 2:
                raise RuntimeError("Recording lost samples")
            verify = [sys.executable, "scripts/verify_episode.py", str(episode)]
            if "--rgb" in flags and ("--tactile" in flags or "--probe" in flags):
                verify.append("--seven")
            if "--probe" in flags:
                verify.extend(["--probe", flags[flags.index("--probe") + 1]])
            command("verify_" + label, verify)
            if mode == "rmpflow":
                result["tracking"] = tracking(episode)
        results[label] = result
        (folder / "results.json").write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")
        print(f"PASS {label} · {steps} steps", flush=True)

    command("assets", ["bash", "run.sh", "check"])
    for task in SCENES:
        demo(task, task, 120)
    for start in ("manual", "ready"):
        demo("kitchen_" + start, "kitchen", 120, "--start", start)
    if args.full:
        for task in SCENES:
            demo(task + "_rmp", task, 240, "--control", "rmpflow", record=True)
        with synthetic_input() as port:
            demo("vr_synthetic", "warehouse", 60, "--control", "vr", "--vr-port", port,
                 "--tactile", "--rgb", record=True)
        for task in SCENES:
            demo(task + "_probe", task, 12, "--rgb", "--probe", "right_left", record=True)
        if args.all_pads:
            for pad in ("left_left", "left_right", "right_right"):
                demo("door_" + pad, "door", 12, "--rgb", "--probe", pad, record=True)
    print(f"Passed {len(results)} launches. Results in {folder}")


if __name__ == "__main__":
    main()
