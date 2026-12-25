#!/usr/bin/env python3
"""Validate a portable fr3-duo/1 HDF5 recording offline with h5py and NumPy."""

import argparse
import json
from pathlib import Path

import h5py
import numpy as np

SIDES = ("left", "right")
PADS = [f"{s}_{f}" for s in SIDES for f in SIDES]
RGB = {f"rgb/{s}": (256, 256, 3) for s in ("head", *SIDES)}
TOUCH = {f"tactile/{pad}": (120, 160, 3) for pad in PADS}
# Independent specification of v1, also usable with just this script and one HDF5 file.
POSE = ["pos.x", "pos.y", "pos.z", "quat.x", "quat.y", "quat.z", "quat.w"]
STATE = (
    [f"{s}.joint{i}.pos" for s in SIDES for i in range(1, 8)] + ["spine.position"]
    + [f"{s}.ee.{k}" for s in SIDES for k in POSE] + [f"{s}.gripper.position" for s in SIDES]
    + [f"base.relative.{k}" for k in ("x", "y", "yaw")] + [f"base.velocity.{k}" for k in ("vx", "vy", "wz")]
    + [f"{s}_ft.{kind}.{axis}" for s in SIDES for kind in ("force", "torque") for axis in "xyz"]
    + [f"{s}_gripper.{f}_finger_force" for s in SIDES for f in SIDES]
)
ACTION = (
    [f"{s}.ee_target.{k}" for s in SIDES for k in POSE] + [f"{s}.gripper.target" for s in SIDES]
    + [f"base.cmd_vel.{k}" for k in ("vx", "vy", "wz")] + ["spine.position_target"]
)
JOINTS = (
    {"rocker_arm_joint", "franka_spine_vertical_joint"} | {f"tmrv0_2_joint_{i}" for i in range(4)}
    | {f"caster_{loc}{suffix}_joint" for loc in ("front_left", "rear_right") for suffix in ("", "_steering")}
    | {f"{s}_fr3v2_joint{i}" for s in SIDES for i in range(1, 8)}
    | {f"{s}_{kind}_joint" for s in SIDES for kind in ("outer_knuckle", "right_finger")}
    | {f"{pad}_inner_finger{suffix}_joint" for pad in PADS for suffix in ("", "_knuckle")}
)


def require(condition, message):
    if not condition:
        raise ValueError(message)


def dataset(file, key, shape, dtype):
    require(isinstance(file.get(key, getlink=True), h5py.HardLink), f"Missing or non-local {key}")
    ds = file[key]
    require(isinstance(ds, h5py.Dataset) and not ds.is_virtual and not ds.external, f"Non-local dataset {key}")
    require(ds.shape == shape and ds.dtype == dtype, f"Invalid {key} shape or dtype: {ds.shape} {ds.dtype}")
    return ds


def verify(path, seven=False, probe=None):
    """Read only. '--probe' applies specifically to the brief contact from --probe in the demo."""
    with h5py.File(path, "r") as f:
        meta = f.attrs
        require(meta["version"] == "fr3-duo/1", "Unknown schema")
        require(isinstance(meta["complete"], (bool, np.bool_)) and meta["complete"], "Incomplete episode")
        require(meta["scene"] in ("door", "warehouse", "kitchen", "kitchen_vr", "kitchen_plate_vr_ready"),
                "Unknown scene")
        require(meta["control"] in ("demo", "hold", "rmpflow", "vr", "auto"), "Unknown control")
        if meta["control"] == "auto":
            require(isinstance(meta.get("task_success"), (bool, np.bool_)) and meta["task_success"], "Automatic task did not succeed")
        require(meta["physics_hz"] == 60 and meta["fps"] == 30, "Incorrect rates")
        require(isinstance(meta["frames"], np.integer) and meta["frames"] > 0, "Invalid frame count")
        n = int(meta["frames"])
        require(json.loads(meta["state_names"]) == STATE, "Invalid state_names")
        require(json.loads(meta["action_names"]) == ACTION, "Invalid action_names")
        joints = json.loads(meta["joint_names"])
        require(isinstance(joints, list) and len(joints) == 36 and set(joints) == JOINTS, "Invalid joint_names")
        keys = json.loads(meta["image_keys"])
        require(isinstance(keys, list) and len(set(keys)) == len(keys) and
                set(keys) in (set(), set(RGB), set(TOUCH), set(RGB | TOUCH)), "Invalid image_keys")
        require(not seven or len(keys) == 7, "Expected three RGB and four tactile streams")
        require(probe is None or f"tactile/{probe}" in keys, "Missing probe image stream")
        groups = {key.split("/")[0] for key in keys}
        signals = {"state": 53, "action": 20, "position_target": 36, "velocity_target": 36}
        require(set(f) == set(signals) | {"time_s", "step"} | groups, "Unexpected or missing datasets")
        for group in groups:
            require(isinstance(f.get(group, getlink=True), h5py.HardLink) and isinstance(f[group], h5py.Group)
                    and set(f[group]) == {key.split("/")[1] for key in keys if key.startswith(group + "/")},
                    f"Invalid {group} group")

        step = dataset(f, "step", (n,), np.int64)[:]
        times = dataset(f, "time_s", (n,), np.float64)[:]
        require(np.array_equal(step, 2 * np.arange(1, n + 1)), "Incorrect step sequence")
        require(np.allclose(times, step / 60, atol=1e-10, rtol=0), "Incorrect time_s timeline")
        data = {}
        for name, size in signals.items():
            data[name] = dataset(f, name, (n, size), np.float32)[:]
            require(np.isfinite(data[name]).all(), f"Non-finite {name}")
        for name, start in (("state", 18), ("state", 25), ("action", 3), ("action", 10)):
            norms = np.linalg.norm(data[name][:, start:start + 4], axis=1)
            require(np.allclose(norms, 1, atol=1e-4, rtol=0), f"Invalid {name} quaternion at column {start}")
        require((data["state"][:, -4:] >= 0).all(), "Negative pad force magnitude")
        ids = [joints.index(k) for k in ("left_right_finger_joint", "right_right_finger_joint",
                                        "franka_spine_vertical_joint")]
        require(np.array_equal(data["position_target"][:, ids], data["action"][:, [14, 15, 19]]),
                "Gripper or lift action disagrees with position_target")

        report = dict(ok=True, scene=meta["scene"], control=meta["control"], frames=n,
                      duration_s=float(times[-1]), image_keys=keys)
        for key in keys:
            ds = dataset(f, key, (n, *(RGB | TOUCH)[key]), np.uint8)
            for i in range(0, n, 16):  # Read every compressed frame without loading the video into RAM.
                frames = ds[i:i+16]
                ok = (frames != frames[:, :1, :1]).any(axis=(1, 2, 3))
                if not ok.all():
                    raise ValueError(f"Uniform image in {key} at frame {i + np.argmin(ok)}")

        if probe is not None:
            # Physics steps 2, 4, 6 are baseline, contact and release in the probe routine.
            require(n >= 3, "Probe requires baseline, contact and release")
            force = data["state"][:, 49 + PADS.index(probe)]
            baseline, contact = f["tactile/" + probe][:2]
            changed = int((contact != baseline).any(axis=2).sum())
            require(force[0] == 0 and force[1] > 0 and changed > 0, "Expected probe force and image change at step 4")
            report["probe"] = dict(pad=probe, step=4, force_n=float(force[1]), changed_pixels=changed)
        return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    parser.add_argument("--seven", action="store_true", help="Require three RGB and four tactile streams")
    parser.add_argument("--probe", choices=PADS, help="Require simultaneous pad image change and force in a probe run")
    args = parser.parse_args()
    try:
        print(json.dumps(verify(args.path, args.seven, args.probe), allow_nan=False))
    except (ValueError, TypeError, KeyError, OSError, OverflowError, RuntimeError) as exc:
        parser.exit(1, f"Invalid episode {args.path}: {exc}\n")


if __name__ == "__main__":
    main()
