"""Export one LeRobot v2.1 episode as a frame-aligned, browser-readable preview.

Run with Python 3.10+, numpy, pyarrow and FFmpeg (AV1 decoder and libx264).
The source is read-only. Use --output in a separate directory for experiments.
"""
import argparse
import json
from pathlib import Path
import subprocess

import numpy as np
import pyarrow.parquet as parquet

CAMERAS = ["head_camera", "left_wrist_camera", "right_wrist_camera"]
PADS = ["left_left", "left_right", "right_left", "right_right"]


def channel(name):
    return "observation.images." + name


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=("door", "warehouse", "kitchen"))
    parser.add_argument("episode", type=Path, help="Folder containing meta/info.json, data and videos")
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parents[1])
    args = parser.parse_args()
    root, task = args.episode, args.task
    out = args.output
    info = json.loads((root / "meta" / "info.json").read_text())
    if info["total_episodes"] != 1 or info["fps"] != 30:
        raise ValueError("Expected one 30 Hz episode.")
    source = "episode_000000"
    table = parquet.read_table(root / "data" / "chunk-000" / (source + ".parquet"))
    n = len(table)
    if n != info["total_frames"] or not np.array_equal(table["frame_index"].to_numpy(), np.arange(n)):
        raise ValueError("Source frame index mismatch")
    np.testing.assert_allclose(table["timestamp"].to_numpy(), np.arange(n)/30, atol=1e-5)
    names = info["features"]["observation.state"]["names"]
    raw = np.asarray(table["observation.state"].to_pylist())
    channels = {}
    def columns(keys):
        return raw[:, [names.index(k) for k in keys]]
    for key in ("force", "torque"):
        values = [np.linalg.norm(columns([f"{side}_ft.{key}.{axis}" for axis in "xyz"]), axis=1)
                  for side in ("left", "right")]
        channels[key] = np.stack(values, axis=1)
    channels["fingers"] = columns([f"{s}_gripper.{p}_finger_force"
                                   for s in ("left", "right") for p in ("left", "right")])
    channels["grip"] = columns([s + ".gripper.position" for s in ("left", "right")])
    channels["arm"] = columns([f"{s}.joint{i}.pos" for s in ("left", "right") for i in range(1, 8)])
    channels["lift"] = raw[:, names.index("spine.position")]
    data = {"fps": 30, "frames": n, **{k:v.round(4).tolist() for k,v in channels.items()}}
    (out / "data").mkdir(parents=True, exist_ok=True)
    (out / "media").mkdir(parents=True, exist_ok=True)
    target = out / "media" / f"{task}-sensors.mp4"
    cmd = ["ffmpeg", "-nostdin", "-loglevel", "error", "-y", "-filter_complex_threads", "3"]
    for camera in CAMERAS:
        cmd += ["-threads", "2", "-i", str(root / "videos" / "chunk-000" / channel(camera) / (source + ".mp4"))]
    # The pipe carries four PNGs per recorded frame. Tile them in source order.
    cmd += ["-f", "image2pipe", "-framerate", "120", "-vcodec", "png", "-i", "pipe:0",
            "-filter_complex",
            "[0:v][1:v][2:v]hstack=inputs=3:shortest=1[rgb];"
            "[3:v]tile=4x1,scale=768:144:flags=bicubic,format=yuv420p[pads];"
            "[rgb][pads]vstack=inputs=2:shortest=1[all]",
            "-map", "[all]", "-an", "-map_metadata", "-1", "-threads", "4", "-c:v", "libx264",
            "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p", "-g", "15", "-r", "30",
            "-movflags", "+faststart", str(target)]
    sensors = [table[channel("gelsight_" + pad)] for pad in PADS]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
        for i in range(n):
            for sensor in sensors:
                png = sensor[i]["bytes"].as_py()
                if not png or not png.startswith(b"\x89PNG"):
                    raise ValueError(f"Expected embedded PNG at frame {i}")
                proc.stdin.write(png)
        proc.stdin.close()
        if proc.wait() != 0:
            raise RuntimeError("FFmpeg failed")
    check = subprocess.check_output(["ffprobe", "-v", "error", "-select_streams", "v:0",
                                     "-show_entries", "stream=nb_frames,r_frame_rate,width,height",
                                     "-of", "json", str(target)])
    stream = json.loads(check)["streams"][0]
    if (int(stream["nb_frames"]),stream["r_frame_rate"],stream["width"],stream["height"]) != (n,"30/1",768,400):
        raise ValueError(f"Export mismatch: {stream}")
    payload = json.dumps(data, separators=(",", ":"), allow_nan=False)
    (out / "data" / f"{task}.js").write_text(f'window.replays.{task}={payload};\n')
    print(f"{task}: {n} synchronized frames, {target.stat().st_size/1e6:.1f} MB")


if __name__ == "__main__":
    main()
