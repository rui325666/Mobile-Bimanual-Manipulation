"""Run the three reference experiments sequentially in isolated Isaac Lab processes."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
TASKS = ("door", "warehouse", "kitchen")


def assess(task, report):
    """Physical completion, reference sequencing and timing are separate checks."""
    metrics = report["automatic"]
    reference = metrics["reference"]
    checks = metrics["checks"]
    if not (report["scene"] == task and report["control"] == "auto" and report["dofs"] == 36
            and report["ok"] and metrics["success"] and not metrics["failure"]
            and checks and all(checks.values())):
        raise ValueError(f"{task} failed its physical checks: {metrics.get('failure')}")
    if not (report["recorded_frames"] == report["steps"] // 2 and abs(report["dt"] - 1 / 60) < 1e-8):
        raise ValueError(f"{task} did not maintain the 60/30 Hz timeline")
    if not reference["same_phase_order"]:
        raise ValueError(f"{task} changed phase order")
    phases = metrics["phases"]
    expected = reference["phases"]
    if [name for _, name in phases] != [name for _, name in expected]:
        raise ValueError(f"{task} phase label mismatch")
    shifts = [t - t0 for (t, _), (t0, _) in zip(phases, expected, strict=True)]
    return dict(steps=report["steps"], frames=report["recorded_frames"], passed_checks=len(checks),
                phases=len(phases), max_phase_shift_steps=max(map(abs, shifts)), delta=reference["delta"])


def measured_digest(path):
    """Row-major little-endian float32, 14 arm joints, lift, then both grippers."""
    import h5py
    import numpy as np
    with h5py.File(path) as episode:
        state = episode["state"][:]
    joints = np.concatenate([state[:, :15], state[:, 29:31]], axis=1).astype("<f4", copy=False)
    return hashlib.sha256(joints.tobytes()).hexdigest()


def run(task, folder, strict=False):
    from verify_episode import verify

    print(f"Running {task}", flush=True)
    log = folder / f"{task}.log"
    report = folder / f"{task}.json"
    episode = folder / f"{task}.h5"
    cmd = ["bash", "run.sh", "auto", task, "--headless", "--record", str(episode), "--report", str(report)]
    with log.open("x") as stream:
        proc = subprocess.run(cmd, cwd=ROOT, env=dict(os.environ, FR3_PYTHON=sys.executable),
                              stdout=stream, stderr=subprocess.STDOUT, timeout=1200)
    text = log.read_text(errors="replace")
    if proc.returncode or "[Error]" in text or "Traceback (most recent call last)" in text:
        raise RuntimeError(f"{task} failed. Inspect {log}")
    result = json.loads(report.read_text())
    metrics = assess(task, result)
    series = verify(episode)
    if (series["scene"], series["control"], series["frames"]) != (task, "auto", metrics["frames"]):
        raise ValueError(f"{task} recording and report disagree")
    reference = result["automatic"]["reference"]
    digest = measured_digest(episode)
    metrics.update(measured_joints_sha256=digest, identical_measured_joints=(
        series["frames"] == reference["frames"] and digest == reference["measured_joints_sha256"]))
    if task == "kitchen":
        metrics["identical_body_poses"] = result["automatic"]["body_poses_sha256"] == reference["body_poses_sha256"]
    if strict and (not metrics["identical_measured_joints"] or metrics["max_phase_shift_steps"]
                   or not metrics.get("identical_body_poses", True)):
        raise ValueError(f"{task} completed but its measured trajectory or phase timing differs. Inspect {report}")
    print(json.dumps({task: metrics}, ensure_ascii=False), flush=True)
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="New folder for logs, JSON reports and HDF5 data")
    parser.add_argument("--strict", action="store_true",
                        help="Also require identical measured joints at 30 Hz and zero phase timing drift")
    args = parser.parse_args()
    folder = args.output.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    result = {}
    for task in TASKS:
        result[task] = run(task, folder, args.strict)
    (folder / "summary.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
