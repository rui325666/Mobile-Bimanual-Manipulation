"""Check the portable task assets, launch policy and failure handling without starting Kit."""
from pathlib import Path
import json
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import h5py
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from isaaclab_fr3_duo.automatic import STEP_LIMIT
from isaaclab_fr3_duo.episode import Episode
from isaaclab_fr3_duo.launch import options
from scripts.pack_runtime import copy_runtime
from scripts.validate_automatic import assess
from scripts.verify_episode import JOINTS, verify


class AutomaticTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name) / "install with spaces"
        self.folder.mkdir()

    def test_portable_inputs(self):
        copy_runtime(ROOT, self.folder)
        root = self.folder / "isaaclab_fr3_duo/automatic"
        for task in STEP_LIMIT:
            source = root / task
            self.assertTrue((source / "task.py").is_file())
            ref = json.loads((source / "reference.json").read_text())
            self.assertTrue(ref["phases"])
            self.assertTrue(ref["metrics"])
        self.assertEqual(len(list((root / "robot_description").glob("*.yaml"))), 2)
        self.assertEqual(len(list((root / "robot_description").glob("*.urdf"))), 1)
        self.assertTrue((root / "warehouse/left_reference.usda").is_file())
        self.assertTrue((root / "warehouse/spawn.json").is_file())
        self.assertEqual(len(list(root.rglob("*.npz"))), 6)
        with np.load(root / "pad_precision.npz") as data:
            for key in ("left_left", "left_right", "right_left", "right_right"):
                self.assertEqual(data[key].shape, (10250, 3))
                self.assertEqual(data[key].dtype.kind, "i")
                self.assertNotEqual(data[key + "_source"], data[key + "_target"])
        for plan in root.rglob("*.npz"):
            with np.load(plan, allow_pickle=False) as data:
                self.assertTrue(data.files)
                for key in data.files:
                    self.assertFalse(data[key].dtype.hasobject)

    def test_step_limit(self):
        for name in STEP_LIMIT:
            (self.folder / (name + ".usda")).touch()
            argv = ["launch", "--assets", str(self.folder), "--headless"]
            with patch.object(sys, "argv", argv):
                self.assertEqual(options(name).steps, 120)
            with patch.object(sys, "argv", argv + ["--control", "auto"]):
                self.assertEqual(options(name).steps, STEP_LIMIT[name])
            with patch.object(sys, "argv", argv + ["--control", "auto", "--steps", "60"]):
                self.assertEqual(options(name).steps, 60)

    def test_unsuccessful_auto_stays_incomplete(self):
        path = self.folder / "truncated.h5"
        with Episode(path, "door", "auto", sorted(JOINTS)) as episode:
            episode.append(2, np.zeros(53), np.zeros(20), np.zeros(36), np.zeros(36), {})
            episode.file.attrs["task_success"] = False
        with h5py.File(path) as f:
            self.assertFalse(f.attrs["complete"])
        with self.assertRaisesRegex(ValueError, "Incomplete"):
            verify(path)

    def test_no_false_success(self):
        ref = dict(same_phase_order=True, phases=[[1, "start"], [5, "end"]], delta={})
        result = dict(success=True, failure=None, checks={"physical": True},
                      reference=ref, phases=[[1, "start"], [6, "end"]])
        report = dict(scene="door", control="auto", ok=True, steps=6, dofs=36,
                      dt=1 / 60, recorded_frames=3, automatic=result)
        self.assertEqual(assess("door", report)["max_phase_shift_steps"], 1)
        with self.assertRaisesRegex(ValueError, "timeline"):
            assess("door", dict(report, recorded_frames=2))
        with self.assertRaisesRegex(ValueError, "physical"):
            assess("door", dict(report, automatic=dict(result, checks={"physical": False})))
        with self.assertRaisesRegex(ValueError, "phase"):
            assess("door", dict(report, automatic=dict(result, phases=[[1, "start"]])))


if __name__ == "__main__":
    unittest.main()
