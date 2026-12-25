"""Regression checks for the USD and MDL graph. Run in a Python environment with pxr."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from check_assets import dependencies, check_hashes, digest


class PortabilityTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name) / "nested directory"
        self.root.mkdir()

    def root_layer(self, ref):
        (self.root / "robot.usda").write_text(
            '#usda 1.0\n\ndef Shader "Look" {\n    uniform asset info:mdl:sourceAsset = @'
            + ref + '@\n}\n'
        )

    def test_mdl_imports_and_textures(self):
        self.root_layer("./local.mdl")
        (self.root / "local.mdl").write_text('using .::Helper import *;\n// texture_2d("./unused.png")\n')
        (self.root / "Helper.mdl").write_text('uniform texture_2d x = texture_2d("./map.png");')
        with self.assertRaisesRegex(ValueError, "map.png"):
            dependencies(self.root, "robot")
        (self.root / "map.png").write_bytes(b"texture")
        self.assertEqual(dependencies(self.root, "robot")[0],
                         ["Helper.mdl", "local.mdl", "map.png", "robot.usda"])

    def test_rejects_external_reference(self):
        foreign = self.root.parent / "foreign.mdl"
        foreign.write_text("mdl 1.5;")
        for ref in ("../foreign.mdl", str(foreign), "https://example.invalid/foreign.mdl"):
            self.root_layer(ref)
            with self.assertRaises(ValueError):
                dependencies(self.root, "robot")

    def test_tampering(self):
        self.root_layer("OmniPBR.mdl")
        path = self.root / "robot.usda"
        (self.root / "manifest.json").write_text(json.dumps({
            "format": 1, "scenes": {"robot": ["robot.usda"]}, "sha256": {"robot.usda": digest(path)}
        }))
        check_hashes(self.root, ["robot"])
        path.write_text("#usda 1.0\n")
        with self.assertRaisesRegex(ValueError, "robot.usda"):
            check_hashes(self.root, ["robot"])


if __name__ == "__main__":
    unittest.main()
