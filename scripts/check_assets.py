#!/usr/bin/env python3
"""Check portable Mobile FR3 Duo layers, authored physics and local material dependencies."""

import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import re
import sys

ROOTS = ("robot", "door", "warehouse", "kitchen", "kitchen_vr", "kitchen_plate_vr_ready")
DEFAULT = Path(__file__).resolve().parents[1] / "isaaclab_fr3_duo" / "assets"
KIT_MODULES = {"OmniPBR", "OmniPBR_Opacity", "OmniGlass"}
STD_MODULES = {"df", "base", "state", "anno", "math", "tex"}


def enable_usd():
    """Use the pip distribution's own USD without importing Kit into the shell."""
    spec = importlib.util.find_spec("isaacsim")
    sim = Path(spec.origin).parent if spec and spec.origin else None
    if sim:
        mdl = sim / "kit/mdl/core/Base"
        if mdl.is_dir():
            os.environ["PXR_AR_DEFAULT_SEARCH_PATH"] = str(mdl)
    if importlib.util.find_spec("pxr"):
        return
    if sim and not os.environ.get("FR3_USD_BOOTSTRAPPED"):
        libs = sorted((sim / "extscache").glob("omni.usd.libs-*/pxr"))
        if len(libs) == 1:
            ext = libs[0].parent
            env = dict(os.environ, FR3_USD_BOOTSTRAPPED="1")
            for name, paths in (("PYTHONPATH", [ext]),
                                ("LD_LIBRARY_PATH", [ext/"bin", sim/"kit", sim/"kit/kernel/plugins",
                                                     Path(sys.prefix)/"lib"])):
                env[name] = os.pathsep.join([*map(str, paths)] + ([env[name]] if env.get(name) else []))
            os.execve(sys.executable, [sys.executable, "-B", *sys.argv], env)
    raise RuntimeError("Use the Isaac Sim 5.1 Python environment or a separate OpenUSD Python with pxr.")


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1048576), b""):
            h.update(chunk)
    return h.hexdigest()


def mdl_links(path, builtin):
    """Follow the local MDL imports and texture literals used by these assets."""
    raw = path.read_text(encoding="utf-8-sig")
    code = re.sub(r'/\*.*?\*/|//[^\n]*', '', raw, flags=re.S)
    for module in re.findall(r'^\s*using\s+(\S+)\s+import', code, re.M):
        if module.startswith("::"):
            name = module[2:]
            if name not in KIT_MODULES:
                raise ValueError(f"Unknown MDL module {name} in {path}")
            builtin.add(name + ".mdl")
        else:
            yield module.replace("::", "/") + ".mdl"
    for module in re.findall(r'^\s*import\s+(\S+?)::[^;]+;', code, re.M):
        if not module.startswith("::"):
            yield module.replace("::", "/") + ".mdl"
        elif module[2:] in KIT_MODULES:
            builtin.add(module[2:] + ".mdl")
        elif module[2:] not in STD_MODULES:
            raise ValueError(f"Unknown MDL import {module} in {path}")
    yield from re.findall(r'\btexture_(?:2d|3d|cube)\s*\(\s*"([^"]+)"', code)


def dependencies(root, scene):
    """Traverse references, sublayers, payloads, asset attributes and MDL inputs."""
    from pxr import UsdUtils
    root = root.resolve()
    todo = [root / (scene + ".usda")]
    seen, builtin = set(), set()
    while todo:
        f = todo.pop()
        if f in seen:
            continue
        if not f.is_relative_to(root) or not f.is_file() or not f.stat().st_size:
            raise ValueError(f"{scene}: missing, empty or external file {f}")
        with f.open("rb") as stream:
            if stream.read(48).startswith(b"version https://git-lfs.github.com/spec/"):
                raise ValueError(f"Git LFS pointer instead of content: {f}")
        seen.add(f)
        if f.suffix == ".mdl":
            links = mdl_links(f, builtin)
        elif f.suffix in (".usd", ".usda", ".usdc"):
            links = (v for group in UsdUtils.ExtractExternalReferences(str(f)) for v in group)
        else:
            continue
        for raw in links:
            if not raw:
                continue
            if raw in {v + ".mdl" for v in KIT_MODULES}:
                builtin.add(raw)
                continue
            if Path(raw).is_absolute() or ":" in raw or "\\" in raw or "$" in raw:
                raise ValueError(f"Nonportable reference in {f.name}: {raw}")
            target = (f.parent / raw).resolve()
            if not target.is_relative_to(root) or not target.is_file():
                raise ValueError(f"{f.relative_to(root)} -> {raw}: missing or outside the pack")
            todo.append(target)
    return sorted(f.relative_to(root).as_posix() for f in seen), sorted(builtin)


def verify(root, scenes):
    from pxr import Usd
    from scene_contract import check_stage
    root = root.resolve()
    if not root.is_dir() or any(p.is_symlink() for p in root.rglob("*")):
        raise ValueError("Expected a directory with no symlinks")
    results = {}
    for scene in scenes:
        files, builtin = dependencies(root, scene)
        paths = set(files)
        if scene == "warehouse" and any(p.startswith(("vendor/kitchen/", "vendor/gate/")) for p in paths):
            raise ValueError("Warehouse must load independently of the kitchen and door")
        stage = Usd.Stage.Open(str(root / (scene + ".usda")), Usd.Stage.LoadAll)
        if not stage or not stage.GetDefaultPrim():
            raise ValueError(f"{scene}: missing stage or default prim")
        if str(stage.GetDefaultPrim().GetPath()) != ("/mobile_fr3_duo_v0_2" if scene == "robot" else "/World"):
            raise ValueError(f"{scene}: unexpected default prim")
        for layer in stage.GetUsedLayers():
            if layer.anonymous:
                continue
            p = Path(layer.realPath).resolve()
            if not p.is_relative_to(root) or p.relative_to(root).as_posix() not in paths:
                raise ValueError(f"{scene}: layer outside dependency graph {p}")
        errors = stage.GetCompositionErrors() if hasattr(stage, "GetCompositionErrors") else []
        if errors:
            raise ValueError(f"{scene}: {errors[:3]}")
        result = check_stage(stage, scene)
        result.update(files=files, kit_materials=builtin, prims=sum(1 for _ in stage.Traverse()),
                      bytes=sum((root / f).stat().st_size for f in files))
        results[scene] = result
        print(f"PASS {scene}: {result['prims']} prims, {len(files)} local files, {result['bytes']/1048576:.2f} MiB")
        del stage
    return results


def catalog(root, results):
    files = sorted(set().union(*(x["files"] for x in results.values())))
    return {"format": 1, "scenes": {s: info["files"] for s, info in results.items()},
            "sha256": {f: digest(root / f) for f in files}}


def check_hashes(root, scenes):
    data = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
    if data["format"] != 1:
        raise ValueError("Unsupported manifest format")
    for name in set().union(*(data["scenes"][s] for s in scenes)):
        f = (root / name).resolve()
        if not f.is_relative_to(root) or not f.is_file() or digest(f) != data["sha256"][name]:
            raise ValueError(f"Missing or modified asset: {name}")
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--assets", type=Path, default=DEFAULT)
    parser.add_argument("--scene", choices=ROOTS, action="append", help="Repeat to check specific entries")
    parser.add_argument("--report", type=Path, help="Write JSON with prim checks and dependency lists")
    args = parser.parse_args()
    enable_usd()
    root = args.assets.expanduser().resolve()
    scenes = args.scene or [s for s in ROOTS if (root / (s + ".usda")).is_file()]
    if not scenes:
        parser.error(f"No entry points in {root}")
    data = check_hashes(root, scenes)
    if not args.scene and set(scenes) != set(data["scenes"]):
        raise ValueError("Installed entries differ from manifest")
    results = verify(root, scenes)
    for name, result in results.items():
        if data["scenes"][name] != result["files"]:
            raise ValueError(f"{name}: resolved dependency set changed")
    if args.report:
        args.report.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
