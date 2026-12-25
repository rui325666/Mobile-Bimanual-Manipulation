"""Round trips and deliberate corruption of temporary HDF5 fixtures. No Kit required."""

import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

import h5py
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from isaaclab_fr3_duo.episode import Episode
from scripts.verify_episode import JOINTS, verify


class EpisodeTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / "sample with spaces.h5"

    def record(self, images=False):
        state, action = np.zeros(53), np.zeros(20)
        state[[21, 28]] = action[[6, 13]] = 1  # left/right xyzw
        with Episode(self.path, "door", "hold", sorted(JOINTS), images, images) as episode:
            for step in (2, 4, 6):
                frames = {k: np.zeros(shape, dtype=np.uint8) for k, shape in episode.images.items()}
                for frame in frames.values():
                    frame[0, 0] = 150
                if images and step == 4:
                    frames["tactile/right_left"][1:5, 1:5] = 20
                state[51] = 2 if step == 4 else 0
                episode.append(step, state, action, np.zeros(36), np.zeros(36), frames)

    def test_numeric_only(self):
        self.record()
        self.assertEqual(verify(self.path)["frames"], 3)
        with self.assertRaisesRegex(ValueError, "three RGB"):
            verify(self.path, seven=True)
        with self.assertRaises(FileExistsError):
            self.record()

    def test_probe_requires_same_pad_and_frame(self):
        self.record(images=True)
        result = verify(self.path, seven=True, probe="right_left")
        self.assertEqual(result["probe"]["changed_pixels"], 16)
        with self.assertRaisesRegex(ValueError, "probe force"):
            verify(self.path, probe="left_left")
        with h5py.File(self.path, "r+") as f:
            f["state"][:, 51] = [0, 0, 2]
        with self.assertRaisesRegex(ValueError, "probe force"):
            verify(self.path, probe="right_left")

    def test_bad_images(self):
        self.record(images=True)
        with h5py.File(self.path, "r+") as f:
            f["rgb/head"][1] = 0
        with self.assertRaisesRegex(ValueError, "Uniform image"):
            verify(self.path)
        with h5py.File(self.path, "r+") as f:
            del f["rgb/head"]
        with self.assertRaisesRegex(ValueError, "rgb group"):
            verify(self.path)

    def test_incomplete(self):
        with self.assertRaisesRegex(ValueError, "mistimed"):
            with Episode(self.path, "door", "demo", sorted(JOINTS)) as episode:
                episode.append(4, [], [], [], [], {})
        with self.assertRaisesRegex(ValueError, "Incomplete"):
            verify(self.path)

    def test_bad_numeric_or_metadata(self):
        self.record()
        for key, index, bad, reason in [
            ("time_s", 1, 0.1, "timeline"), ("step", 2, 4, "sequence"),
            ("velocity_target", (1, 0), np.inf, "Non-finite"),
            ("action", (0, 13), 0, "quaternion"), ("state", (0, 21), 2, "quaternion"),
            ("action", (1, 19), 0.7, "position_target"),
        ]:
            with self.subTest(key=key, issue=reason):
                with h5py.File(self.path, "r+") as f:
                    original = f[key][index]
                    f[key][index] = bad
                with self.assertRaisesRegex(ValueError, reason):
                    verify(self.path)
                with h5py.File(self.path, "r+") as f:
                    f[key][index] = original
        with h5py.File(self.path, "r+") as f:
            f.attrs["joint_names"] = json.dumps(["same"] * 36)
        with self.assertRaisesRegex(ValueError, "joint_names"):
            verify(self.path)


if __name__ == "__main__":
    unittest.main()
