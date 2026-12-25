"""Append-only HDF5 episodes with explicit field names and physics timestamps."""
import json

import h5py
import numpy as np

SIDES = ("left", "right")
PADS = [f"{s}_{f}" for s in SIDES for f in SIDES]
POSE = ("pos.x", "pos.y", "pos.z", "quat.x", "quat.y", "quat.z", "quat.w")
STATE = (
    [f"{s}.joint{i}.pos" for s in SIDES for i in range(1, 8)] + ["spine.position"]
    + [f"{s}.ee.{field}" for s in SIDES for field in POSE]
    + [f"{s}.gripper.position" for s in SIDES]
    + [f"base.relative.{k}" for k in ("x", "y", "yaw")]
    + [f"base.velocity.{k}" for k in ("vx", "vy", "wz")]
    + [f"{s}_ft.{part}.{axis}" for s in SIDES for part in ("force", "torque") for axis in "xyz"]
    + [f"{s}_gripper.{f}_finger_force" for s in SIDES for f in SIDES]
)
ACTION = (
    [f"{s}.ee_target.{field}" for s in SIDES for field in POSE]
    + [f"{s}.gripper.target" for s in SIDES]
    + [f"base.cmd_vel.{k}" for k in ("vx", "vy", "wz")] + ["spine.position_target"]
)


class Episode:
    """One new file per run. A failed or interrupted recording stays incomplete."""
    def __init__(self, path, scene, control, joint_names, rgb=False, tactile=False):
        self.path = path
        self.frames = 0
        self.images = {}
        if rgb:
            self.images.update({f"rgb/{key}": (256, 256, 3) for key in ("head", *SIDES)})
        if tactile:
            self.images.update({f"tactile/{key}": (120, 160, 3) for key in PADS})
        self.meta = dict(scene=scene, control=control, joint_names=json.dumps(joint_names),
                         state_names=json.dumps(STATE), action_names=json.dumps(ACTION),
                         image_keys=json.dumps(list(self.images)), version="fr3-duo/1",
                         complete=False, physics_hz=60, fps=30, frames=0)

    def __enter__(self):
        self.path.parent.mkdir(exist_ok=True, parents=True)
        self.file = h5py.File(self.path, "x")
        self.file.attrs.update(self.meta)
        return self

    def append(self, step, state, action, targets, velocities, images):
        if step != 2 * (self.frames + 1) or set(images) != set(self.images):
            raise ValueError("Incomplete or mistimed observation")
        row = {"step": np.int64(step), "time_s": np.float64(step / 60)}
        for key, data, size in [("state", state, len(STATE)), ("action", action, len(ACTION)),
                                ("position_target", targets, 36), ("velocity_target", velocities, 36)]:
            values = np.asarray(data, dtype=np.float32)
            if values.shape != (size,) or not np.isfinite(values).all():
                raise ValueError(f"Invalid {key} at step {step}")
            row[key] = values
        for key, shape in self.images.items():
            if images[key].shape != shape or images[key].dtype != np.uint8:
                raise ValueError(f"Invalid {key} at step {step}")
            row[key] = images[key]
        for key, arr in row.items():
            if self.frames == 0:
                kwargs = {"compression": "lzf", "chunks": (1, *arr.shape)} if key in images else {}
                self.file.create_dataset(key, shape=(0, *arr.shape), maxshape=(None, *arr.shape),
                                         dtype=arr.dtype, **kwargs)
            ds = self.file[key]
            ds.resize(self.frames + 1, axis=0)
            ds[self.frames] = arr
        self.frames += 1
        if self.frames % 30 == 0:
            self.file.flush()

    def __exit__(self, error, *_):
        try:
            self.file.attrs["frames"] = self.frames
            self.file.attrs["complete"] = (error is None and self.frames > 0
                                           and self.file.attrs.get("task_success", True))
        finally:
            self.file.close()
        if error is None and not self.frames and self.meta["control"] != "auto":
            raise RuntimeError("No frames recorded")
