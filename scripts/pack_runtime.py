#!/usr/bin/env python3
"""Assemble an isolated, local runtime from a trusted asset pack and optional TacEx source tree."""
import argparse
import hashlib
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import zipfile

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = "isaaclab_fr3_duo"
SIM = Path("source/tacex/tacex/simulation_approaches/gpu_taxim/sim")
CALIB = Path("source/tacex_assets/tacex_assets/data/Sensors/GelSight_Mini/calibs/640x480")


def copy_file(source, dest):
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source, dest)


def copy_runtime(root, out):
    """Allowlist portable code. Never copy recordings, editable installs, git data or local input maps."""
    for pattern in ("run.sh", "scripts/*.py", "tests/test_*.py", PACKAGE + "/*.py",
                    PACKAGE + "/*/*.py", "docs/0[5-9]_*.md", "docs/1[0-2]_*.md", "docs/runtime_checks.json"):
        for f in root.glob(pattern):
            if "assets" not in f.relative_to(root).parts:
                copy_file(f, out / f.relative_to(root))
    for f in (root / PACKAGE / "automatic").rglob("*"):
        if f.is_file() and f.suffix in {".py", ".npz", ".json", ".yaml", ".urdf", ".usda"}:
            copy_file(f, out / f.relative_to(root))
    guide = root / "RUNTIME.md"
    if not guide.is_file():
        guide = root / "README.md"
    if guide.is_file():
        copy_file(guide, out / "README.md")


def copy_optics(root, out):
    """Include only the local optical code and Mini calibration (local use, retain upstream notice)."""
    for name in ("LICENSE", "__init__.py", "calibration.py", "taxim.py", "taxim_impl.py", "taxim_torch.py"):
        copy_file(root / SIM / name, out / SIM / name)
    for name in ("0.png", "dataPack.npz", "gelmap.npy", "params.json", "polycalib.npz", "shadowTable.npz"):
        copy_file(root / CALIB / name, out / CALIB / name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--assets", type=Path, default=ROOT / PACKAGE / "assets")
    parser.add_argument("--tacex", type=Path, help="Optional trusted local distribution with Mini calibration")
    parser.add_argument("--output", type=Path, required=True, help="New runtime folder")
    parser.add_argument("--zip", action="store_true", help="Also create an archive next to the folder")
    args = parser.parse_args()
    output = args.output.resolve()
    archive = Path(str(output) + ".zip")
    if output.exists() or (args.zip and archive.exists()):
        parser.error("Select a new output name")
    if output.is_relative_to(args.assets.resolve()):
        parser.error("The destination cannot be inside the input pack")
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as tmp:
        bundle = Path(tmp) / output.name
        copy_runtime(ROOT, bundle)
        subprocess.run([sys.executable, "-B", str(ROOT / "scripts/prepare_assets.py"),
                        "--source", str(args.assets.resolve()), "--output", str(bundle / PACKAGE / "assets")], check=True)
        if args.tacex:
            copy_optics(args.tacex.resolve(), bundle / "optional/TacEx")
        with (bundle / "SHA256SUMS").open("x") as manifest:
            for f in sorted(bundle.rglob("*")):
                if f.is_file() and f != bundle / "SHA256SUMS":
                    with f.open("rb") as stream:
                        sha = hashlib.file_digest(stream, "sha256").hexdigest()
                    manifest.write(f"{sha}  {f.relative_to(bundle)}\n")
        bundle.rename(output)
    if args.zip:
        with zipfile.ZipFile(archive, "x", compression=zipfile.ZIP_DEFLATED, compresslevel=4) as z:
            for f in sorted(output.rglob("*")):
                if f.is_file():
                    z.write(f, f.relative_to(output.parent))
    print(f"Runtime ready in {output}")


if __name__ == "__main__":
    main()
