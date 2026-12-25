"""TacEx's calibrated TaximTorch backend, independent of the Isaac Sim process.

Run this module directly for a CPU calibration test. Live frames come only
from the four depth cameras registered in gelsight.py.
"""
from functools import lru_cache
import importlib.util
import os
from pathlib import Path
import sys

import torch


def _package(name):
    root = os.getenv("TACEX_ROOT")
    if root:
        return Path(root).expanduser().resolve() / "source" / name / name
    local = Path(__file__).resolve().parents[2] / "optional/TacEx/source" / name / name
    if local.is_dir():
        return local
    spec = importlib.util.find_spec(name)
    if spec and spec.origin:
        return Path(spec.origin).resolve().parent
    raise ImportError(f"Cannot locate {name}. Set TACEX_ROOT to a trusted TacEx checkout (docs/07_gelsight.md).")


@lru_cache(maxsize=1)
def _engine():
    # Loading only the optical backend avoids TacEx's version-specific Kit UI,
    # robot/sensor registrations and optional soft-body dependencies.
    directory = _package("tacex") / "simulation_approaches/gpu_taxim/sim"
    entry = directory / "__init__.py"
    if not entry.is_file():
        raise FileNotFoundError(f"Missing TacEx GPU Taxim package: {entry}")
    key = "_fr3_duo_taxim"
    spec = importlib.util.spec_from_file_location(key, entry, submodule_search_locations=[str(directory)])
    module = importlib.util.module_from_spec(spec)
    sys.modules[key] = module
    try:
        spec.loader.exec_module(module)
    except (ImportError, OSError) as exc:
        raise ImportError("Cannot load TaximTorch. Verify torchvision and torch-scatter match PyTorch "
                          "and CUDA (docs/07_gelsight.md).") from exc
    return module.TaximTorch


@lru_cache(maxsize=2)
def optical_model(device):
    calibration = _package("tacex_assets") / "data/Sensors/GelSight_Mini/calibs/640x480"
    for name in ("dataPack.npz", "gelmap.npy", "params.json", "polycalib.npz", "shadowTable.npz"):
        path = calibration / name
        if not path.is_file():
            raise FileNotFoundError(f"Missing TacEx GelSight Mini calibration: {path}")
        with path.open("rb") as stream:
            if stream.read(48).startswith(b"version https://git-lfs.github.com/spec/"):
                raise ValueError(f"Missing Git LFS content for {path}. Run git lfs pull in TacEx.")
    return _engine()(calib_folder=calibration, device=device)


@torch.no_grad()
def render_depth(depth_m, device):
    """Convert optical-axis depth [N,H,W] metres to RGB8 [N,H,W,3] and peak indentation [N] mm."""
    if depth_m.ndim != 3:
        raise ValueError("Expected a batch of single-channel depth frames")
    depth = depth_m.to(device=device, dtype=torch.float32)
    # 24 mm near plane + 4.5 mm nominal gel height. Out-of-range rays are unloaded.
    valid = torch.isfinite(depth) & (depth >= 0.024) & (depth <= 0.034)
    height_mm = torch.where(valid, (depth * 1000.0 - 28.5).clamp(-4.5, 0.0), 0.0)
    press = -height_mm.amin(dim=(-2, -1))
    rgb = optical_model(device).render_direct(height_mm, with_shadow=False, press_depth=press)
    if rgb.shape != (len(depth), 3, *depth.shape[1:]) or not torch.isfinite(rgb).all():
        raise RuntimeError("Invalid tactile image returned by TaximTorch")
    if rgb.dtype != torch.uint8:
        rgb = rgb.mul(255).round().clamp(0, 255).to(torch.uint8)
    return rgb.movedim(1, -1).contiguous().cpu().numpy(), press.cpu().numpy()


if __name__ == "__main__":
    torch.set_num_threads(2)
    depth = torch.full((4, 120, 160), torch.inf)
    depth[:, 30:90, 55:105] = torch.tensor([0.034, 0.028, 0.027, 0.026])[:, None, None]
    rgb, indentation = render_depth(depth, "cpu")
    torch.testing.assert_close(torch.as_tensor(indentation), torch.tensor([0., 0.5, 1.5, 2.5]), atol=1e-5, rtol=0)
    if not all((rgb[0] != image).any() for image in rgb[1:]):
        raise RuntimeError("Synthetic indentations failed to change the calibrated image")
    print(f"CPU optical test with synthetic depths passed: RGB {rgb.shape}, {rgb.dtype}, mm {indentation}")
