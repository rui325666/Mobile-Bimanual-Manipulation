#!/usr/bin/env python3
"""Install a trusted private pack, or assemble USD layers from local licensed inputs."""
import argparse
import json
import os
from pathlib import Path
import shutil
import tempfile

from check_assets import DEFAULT, ROOTS, digest, verify, catalog, check_hashes, enable_usd

ASSETS = Path(__file__).resolve().parents[1] / "isaaclab_fr3_duo" / "asset_sources"


def source_map(config):
    mapping = json.loads(config.read_text())
    return {name: (config.parent / Path(path).expanduser()).resolve()
            for name, path in mapping.items()}


def collect_inputs(config, tasks):
    roots = source_map(config)
    manifest = json.loads((ASSETS / "vendor_manifest.json").read_text())
    files, missing = {}, []
    for name, metadata in manifest.items():
        if tasks.isdisjoint(metadata["tasks"]):
            continue
        key, rel = metadata.get("source", name).split("/", 1)
        if key not in roots or not (roots[key] / rel).is_file():
            missing.append(name)
            continue
        source = roots[key] / rel
        if digest(source) != metadata["sha256"]:
            missing.append(f"{name} (different SHA-256)")
            continue
        files[name] = (source, metadata.get("map", {}))
    if missing:
        raise SystemExit("Missing or incompatible input(s). See docs/05_assets.md.\n  "
                         + "\n  ".join(missing))
    return files


def localize(source, dest, mapping, vendor):
    """Reanchor old absolute and Nucleus paths, preserving authored layer boundaries."""
    from pxr import Sdf, UsdUtils
    # Re-serialize the shelf to drop obsolete, unreferenced path tokens from its crate.
    repack = source.name == "HeavyDutySteelShelving_A06_PR_NVD_01_physics.usd"
    if not mapping and not repack:
        shutil.copyfile(source, dest)
        return
    layer = Sdf.Layer.OpenAsAnonymous(str(source))
    if not layer:
        raise ValueError(f"Could not read {source}")

    def rewrite(value):
        if not value:
            return value
        if value in mapping:
            key = value
        elif "://" in value:
            key = value.split("amazonaws.com/")[-1]
        elif value.startswith("/"):
            key = Path(value).name
        else:
            return value
        return Path(os.path.relpath(vendor / mapping[key], dest.parent)).as_posix()

    UsdUtils.ModifyAssetPaths(layer, rewrite)
    if layer.documentation.startswith("Generated from Composed Stage"):
        layer.documentation = "Localized USD layer for the Mobile FR3 Duo experiments."
    if repack:
        clean = Sdf.Layer.CreateAnonymous("shelf.usdc")
        clean.TransferContent(layer)
        layer = clean
    if not layer.Export(str(dest)):
        raise RuntimeError(f"Could not export {dest}")


def align_pads(root):
    """Apply measured registration and mirrored face order to the local TacEx mesh."""
    import numpy as np
    from pxr import Usd, UsdGeom, Vt
    config = json.loads((ASSETS / "pad_alignment.json").read_text())
    model = Usd.Stage.Open(str(root / "robot.usda"))
    for path, params in config.items():
        mesh = UsdGeom.Mesh.Get(model, path)
        if not mesh:
            raise ValueError(f"Expected a GelSight mesh at {path}")
        vertices = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float64)
        counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
        faces = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
        if not np.all(counts == 3) or len(vertices) != 10248:
            raise ValueError("Expected the low-resolution triangulated gel pad")
        xyz = np.column_stack([vertices, np.ones(len(vertices))]) @ np.array(params["matrix"])
        xyz = np.asarray(xyz, dtype=np.float32, order="C")
        indices = faces.reshape(-1, 3)[:, params["winding"]].flatten().astype(np.int32)
        mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(xyz))
        mesh.GetExtentAttr().Set(Vt.Vec3fArray.FromNumpy(np.array([xyz.min(0), xyz.max(0)])))
        mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(counts.astype(np.int32)))
        mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(indices))
    model.GetRootLayer().Save()


def prepare_gate(root):
    """Preserve the original experiment's rest pose and dynamic lever contact."""
    import numpy as np
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
    stage = Usd.Stage.Open(str(root / "door.usda"))
    gate = stage.GetPrimAtPath("/World/model_door001_vali_gate_welded")
    gate_scale = gate.GetAttribute("xformOp:scale")
    factors = np.asarray(gate_scale.Get())
    links = [gate.GetChild(link) for link in ("E_bodyM1_1", "E_leaf_2", "E_handle_4")]
    cache = UsdGeom.XformCache()
    initial = [np.asarray(cache.GetLocalToWorldTransform(link)) for link in links]
    # Match the task's door_contact_geometry.py before PhysX starts. Nonuniform
    # parent scaling would otherwise shear the door as its hinge turns.
    gate_scale.Set(Gf.Vec3d(1.0))
    for link, before in zip(links, initial):
        xyz = link.GetAttribute("xformOp:translate")
        scale = link.GetAttribute("xformOp:scale")
        xyz.Set(Gf.Vec3d(*(np.asarray(xyz.Get()) * factors)))
        scale.Set(Gf.Vec3f(*(np.asarray(scale.Get()) * factors)))
        after = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(link))
        if not np.allclose(before, after, rtol=0, atol=2e-6):
            raise ValueError(f"Gate rest pose changed: {link.GetPath()}")

    # Author the same hulls PhysX had to infer for dynamic triangle meshes.
    count = 0
    for prim in Usd.PrimRange(links[0].GetChild("gate").GetChild("gate")):
        if not prim.IsA(UsdGeom.Mesh) or not prim.GetAttribute("physics:collisionEnabled").Get():
            continue
        if prim.GetAttribute("physics:approximation").Get() in ("none", "meshSimplification"):
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr("convexHull")
            count += 1
    if count != 19:
        raise ValueError(f"Expected 19 gate frame colliders, found {count}")
    lever = links[2].GetChild("E_Component3_6").GetChild("P_cb4c2acd9b5c2981")
    if not lever.IsA(UsdGeom.Mesh) or "PhysxSDFMeshCollisionAPI" not in lever.GetMetadata("apiSchemas").GetAppliedItems():
        raise ValueError("Expected the SDF-enabled front lever")
    UsdPhysics.MeshCollisionAPI.Apply(lever).CreateApproximationAttr("sdf")
    lever.CreateAttribute("physxSDFMeshCollision:sdfResolution", Sdf.ValueTypeNames.Int,
                          custom=False, variability=Sdf.VariabilityUniform).Set(128)
    stage.GetRootLayer().Save()


def assemble(files, tasks, dest):
    from pxr import UsdUtils
    vendor = dest / "vendor"
    for name, (src, mapping) in files.items():
        target = vendor / name
        target.parent.mkdir(parents=True, exist_ok=True)
        localize(src, target, mapping, vendor)
    overlays = ASSETS / "overlays"

    def include(name):
        target = dest / name
        if target.exists():
            return
        shutil.copyfile(overlays / name, target)
        for deps in UsdUtils.ExtractExternalReferences(str(target)):
            for rel in deps:
                if rel.endswith(".usda"):
                    include(Path(rel).name)
    for task in sorted(tasks):
        include(f"{task}.usda")
    align_pads(dest)
    if "door" in tasks:
        prepare_gate(dest)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--source", type=Path, help="Unpacked, trusted portable pack directory")
    source.add_argument("--inputs", type=Path, help="JSON mapping of licensed source directories")
    parser.add_argument("--output", type=Path, default=DEFAULT)
    parser.add_argument("--scene", choices=ROOTS, action="append",
                        help="Select scene(s) to install, repeatable. Robot is always included.")
    parser.add_argument("--portable", action="store_true", help="Include the offline tools and README with the USD files")
    parser.add_argument("--audit", action="store_true", help="Only check source hashes (--inputs)")
    args = parser.parse_args()
    if not args.audit:
        enable_usd()
    dst = args.output.expanduser().resolve()
    if args.source and args.audit:
        parser.error("--audit requires --inputs")
    tasks = set(args.scene or ROOTS) | {"robot"}
    if args.inputs:
        if not (ASSETS / "vendor_manifest.json").is_file():
            parser.error("Run --inputs from the source checkout. Use --source with a portable pack.")
        files = collect_inputs(args.inputs.resolve(), tasks)
        print(f"Matched {len(files)} source files against the reference hashes.")
        if args.audit:
            return
    else:
        root = args.source.expanduser().resolve()
        if not (root / "robot.usda").is_file() or dst.is_relative_to(root):
            parser.error("Use a separate trusted input directory with robot.usda")
        if any(p.is_symlink() for p in root.rglob("*")):
            parser.error("Portable packs must contain regular files and directories only")
        if not args.scene:
            tasks = set(json.loads((root / "manifest.json").read_text())["scenes"])
        if not tasks.issubset(ROOTS) or "robot" not in tasks:
            parser.error("Invalid scene set in source manifest")
        data = check_hashes(root, tasks)
    if dst.exists():
        parser.error("Output already exists. Choose a new directory with --output.")
    dst.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=dst.parent) as temp:
        stage = Path(temp) / "bundle"
        stage.mkdir()
        if args.inputs:
            assemble(files, tasks, stage)
        else:
            for name in sorted(set().union(*(data["scenes"][s] for s in tasks))):
                if Path(name).is_absolute() or ".." in Path(name).parts:
                    raise ValueError(f"Nonportable manifest path: {name}")
                out = stage / name
                out.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(root / name, out)
        results = verify(stage, [name for name in ROOTS if name in tasks])
        index = catalog(stage, results)
        if args.source:
            for name in tasks:
                if index["scenes"][name] != data["scenes"][name]:
                    raise ValueError(f"{name}: unexpected dependency change")
        (stage / "manifest.json").write_text(json.dumps(index, indent=2) + "\n")
        if args.portable:
            repo = Path(__file__).resolve().parents[1]
            for name in ("run.sh", "isaaclab_fr3_duo/view_stage.py", "scripts/scene_contract.py",
                         "scripts/check_assets.py", "scripts/prepare_assets.py"):
                (stage / name).parent.mkdir(exist_ok=True)
                shutil.copy2(repo / name, stage / name)
            if (repo / "scripts/pack_runtime.py").is_file():
                from pack_runtime import copy_runtime
                copy_runtime(repo, stage)
            guide = repo / "docs/05_assets.md"
            shutil.copyfile(guide if guide.is_file() else repo / "README.md", stage / "README.md")
        stage.rename(dst)
    print(f"Installed {len(tasks)} scene(s) in {dst}")


if __name__ == "__main__":
    main()
