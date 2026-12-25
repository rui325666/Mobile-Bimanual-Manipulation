"""Check the published statistics, sensor traces and replay files with Python 3.9+.

Run python test_dataset.py for the offline checks or add --ffprobe to inspect video streams.
"""

import argparse
import csv
import json
import math
import shutil
import subprocess
from fractions import Fraction
from pathlib import Path


REPLAY = Path(__file__).resolve().parent / "replay"
POLICIES = ("pi05", "forcevla", "lingbot_vla_touch")
# Accepted demonstrations, recorded frames, then successful trials in policy order.
TASKS = {
    "door": (100, 91936, (4, 8, 12)),
    "warehouse": (120, 458355, (3, 5, 6)),
    "kitchen": (100, 323100, (1, 2, 2)),
}
STAGES = {
    "door": ("open", "handoff", "passage"),
    "warehouse": ("grasp", "extract", "carry", "place"),
    "kitchen": ("open_door", "pull_rack", "secure_lift", "close_door", "completion"),
}
CHANNELS = {"force": 2, "torque": 2, "grip": 2, "arm": 14, "fingers": 4, "lift": 1}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def table(name, *keys):
    path = REPLAY / "data" / f"{name}.csv"
    rows = {}
    with path.open(encoding="utf-8", newline="") as source:
        for line, row in enumerate(csv.DictReader(source), 2):
            key = tuple(row[k] for k in keys)
            require(key not in rows, f"{path.name} line {line}: duplicate entry {key}")
            rows[key] = row
    return rows


def check_tables():
    dataset = table("dataset", "task")
    trials = table("trials", "task", "policy")
    stages = table("stages", "task", "stage")
    require(len(dataset) == 3, "dataset.csv: expected three tasks")
    require(len(trials) == 9, "trials.csv: expected nine task and policy pairs")
    require(len(stages) == 12, "stages.csv: expected twelve task stages")
    previews = {}
    for task, (episodes, frames, successes) in TASKS.items():
        row = dataset[task,]
        require(int(row["accepted_demonstrations"]) == episodes and int(row["recorded_frames"]) == frames,
                f"dataset.csv: {task} should have {episodes} demonstrations and {frames} frames")
        n = int(row["preview_frames"])
        filename = f"{task}-sensors.mp4"
        require(row["preview_file"] == filename and int(row["fps"]) == 30 and 0 < n <= frames,
                f"dataset.csv: invalid preview metadata for {task}")
        previews[filename] = n
        check_trace(task, n)
        for policy, expected in zip(POLICIES, successes):
            result = trials[task, policy]
            total, done = int(result["trials"]), int(result["completed"])
            require((done, total) == (expected, 20) and float(result["completion_percent"]) == done * 100 / total,
                    f"trials.csv: expected {expected}/20 and {expected * 5}% for {task} / {policy}")
            previous = total
            for stage in STAGES[task]:
                entry = stages[task, stage]
                count = int(entry[policy])
                measure = "successive_stage"
                if task == "kitchen":
                    # Kitchen events can occur independently, even after a failed lift.
                    measure = "whole_task" if stage == "completion" else "independent_event"
                require(entry["measure"] == measure and int(entry["reported_starts_per_policy"]) == total
                        and 0 <= count <= total and (task == "kitchen" or count <= previous),
                        f"stages.csv: inconsistent stage {task} / {stage} / {policy}")
                previous = count
            require(previous == done, f"Final stage disagrees with trials.csv for {task} / {policy}")
    print("Tables: 320 demonstrations, 873,391 frames, 9 evaluation groups, 12 stages")
    return previews


def check_trace(task, frames):
    path = REPLAY / "data" / f"{task}.js"
    prefix = f"window.replays.{task}="
    text = path.read_text(encoding="utf-8").strip()
    require(text.startswith(prefix) and text.endswith(";"), f"{path.name}: invalid replay assignment")
    trace = json.loads(text[len(prefix):-1])
    require(isinstance(trace, dict) and trace.get("frames") == frames and trace.get("fps") == 30,
            f"{path.name}: expected {frames} frames at 30 Hz")
    for name, width in CHANNELS.items():
        samples = trace.get(name)
        require(isinstance(samples, list) and len(samples) == frames,
                f"{path.name}: expected {frames} samples for {name}")
        for index, sample in enumerate(samples):
            values = [sample] if width == 1 else sample
            require(isinstance(values, list) and len(values) == width
                    and all(type(x) in (float, int) and math.isfinite(x) for x in values),
                    f"{path.name}: invalid {name} at frame {index}, expected {width} finite values")
    print(f"{path.name}: {frames} frames, {len(CHANNELS)} channels")


def check_media(previews, probe):
    videos = ["rack.mp4", "retry.mp4"]
    posters = []
    for task in TASKS:
        videos.extend([f"{task}.mp4", f"{task}-exterior.mp4", f"{task}-sensors.mp4"])
        for policy in ("pi05", "force", "touch"):
            key = f"{task}-{policy}"
            posters.append(f"posters/{key}.jpg")
            videos.append("passage.mp4" if key == "door-force" else f"policies/{key}.mp4")
    for name in videos + posters:
        path = REPLAY / "media" / name
        require(path.is_file() and path.stat().st_size > 0, f"Missing or empty media file: {name}")
    print(f"Media: {len(videos)} videos and {len(posters)} posters")
    if not probe:
        return
    require(shutil.which("ffprobe"), "ffprobe is missing from PATH. Omit --ffprobe for basic checks.")
    for name in videos:
        raw = subprocess.check_output([
            "ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
            "stream=codec_name,nb_frames,avg_frame_rate", "-of", "json", str(REPLAY / "media" / name),
        ])
        streams = json.loads(raw).get("streams")
        require(streams and streams[0].get("codec_name") == "h264", f"{name}: expected H.264 video")
        if name in previews:
            stream = streams[0]
            require(stream.get("nb_frames") == str(previews[name]) and Fraction(stream["avg_frame_rate"]) == 30,
                    f"{name}: expected {previews[name]} frames at 30 Hz")
    print("Video metadata: all streams are H.264 and all three previews match the traces")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ffprobe", action="store_true", help="also check video codecs, frame counts and rates")
    args = parser.parse_args()
    try:
        check_media(check_tables(), args.ffprobe)
    except KeyError as exc:
        raise SystemExit(f"Missing row or field: {exc}") from None
    except (OSError, ValueError, TypeError, ArithmeticError, subprocess.CalledProcessError) as exc:
        raise SystemExit(f"Check failed: {exc}") from None
