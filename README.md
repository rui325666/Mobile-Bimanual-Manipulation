<h1 align="center">Force and Tactile Feedback<br>in Mobile Bimanual Manipulation</h1>
<p align="center"><strong>Rui Xue</strong> &nbsp; · &nbsp; Mobile FR3 Duo &nbsp; · &nbsp; Isaac Sim &amp; Isaac Lab</p>
<p align="center">
  <a href="README.md">English</a> &nbsp; · &nbsp; <a href="README.zh-CN.md">中文</a> &nbsp; · &nbsp; <a href="code_structure.md">File index</a> &nbsp; · &nbsp; <a href="https://github.com/rui325666/Mobile-Bimanual-Manipulation/archive/refs/heads/main.zip">Source + replay ZIP</a> &nbsp; · &nbsp; <a href="https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/download/v2.1.0/FR3-Duo-Runtime-v2.1.zip"><strong>Full runtime v2.1</strong></a><br><br>
  <a href="docs/04_environment_setup.md"><img src="img/readme/replay.svg" height="33" alt="Offline sensor replay"></a>
  <a href="#results"><img src="img/readme/results.svg" height="33" alt="Results"></a>
  <a href="docs/recordings.md"><img src="img/readme/videos.svg" height="33" alt="Recordings"></a>
  <a href="#system"><img src="img/readme/system.svg" height="33" alt="System"></a>
</p>

<p align="center">
  <a href="docs/recordings.md"><img width="1064" src="img/readme/overview.gif" alt="Simulated FR3 Duo opening a door, carrying a blue bin between shelves and unloading a dishwasher"></a><br>
  <em>Accelerated demonstrations · 320 accepted demonstrations · 873,391 frames · 3 VLA policies</em><br>
  <a href="replay/media/door.mp4">Door traversal</a> &nbsp; · &nbsp; <a href="replay/media/warehouse.mp4">Bin transfer</a> &nbsp; · &nbsp; <a href="replay/media/kitchen.mp4">Dishwasher unloading</a>
</p>

**Both grippers have closed on a bin. Is the robot carrying it, or is the shelf still taking the weight?**

The wrist cameras show the rim between the fingers. The four tactile images show where the pads touch. Watch the bin as the arms lift. If one side slips, the bin can tilt while both grippers remain closed.

We studied these transitions in three simulated tasks. At the doorway, one hand takes over the push from the other. At the shelf, both hands take the weight of the bin. At the dishwasher, one hand holds a plate while the other closes the door.

[Run in Isaac Lab](#isaac-lab-runtime) · [Explore the data](#sensor-replay) · [System](#system) · [Results](#results) · [Watch the policies](#policy-recordings)

## Isaac Lab runtime

**[Download the full runtime · v2.1 · 842 MiB](https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/download/v2.1.0/FR3-Duo-Runtime-v2.1.zip)** · [SHA-256](https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/download/v2.1.0/FR3-Duo-Runtime-v2.1.zip.sha256) · [Release notes](https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/tag/v2.1.0) · [Third-party notices](THIRD_PARTY_NOTICES.txt)

Choose `FR3-Duo-Runtime-v2.1.zip` to run the robot. It includes the Mobile FR3 Duo, three USD scenes, task controllers and optional TacEx code and GelSight calibration. GitHub’s **Source code** archives and **Code → Download ZIP** omit the scene assets and calibration. For browser playback, use [sensor replay](#sensor-replay).

**1. Check the installation.** We tested Ubuntu 24.04 with an NVIDIA driver, Python 3.11, Isaac Sim 5.1 and Isaac Lab 2.3. Install these separately. Activate the Isaac Lab environment with NumPy, SciPy and PyYAML. Save the ZIP and its [checksum](https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/download/v2.1.0/FR3-Duo-Runtime-v2.1.zip.sha256) in the same folder, then run the following commands there.

```bash
sha256sum -c FR3-Duo-Runtime-v2.1.zip.sha256
unzip -q FR3-Duo-Runtime-v2.1.zip
cd FR3-Duo-Runtime-v2.1
bash run.sh check
```

**2. Pick one experiment.** Each command starts a fresh simulation and exits when the controller finishes. The four pads participate in collisions. These runs require no headset, ROS 2, optical rendering or policy weights.

| Experiment | Command | What to watch |
| --- | --- | --- |
| Door traversal | `bash run.sh auto door` | One hand takes over from the other as the base clears the frame. |
| Bin transfer | `bash run.sh auto warehouse` | Both arms lift the bin, carry it to the opposite shelf and release it on the second level. |
| Dishwasher unloading | `bash run.sh auto kitchen` | The robot opens the door, pulls out the upper rack, takes a plate, closes the dishwasher and places the plate on the counter. |

Append `--headless` to run without a window. A short step limit will interrupt the experiment. For a brief joint exercise, use `bash run.sh demo door`.

**3. Verify all three runs (optional).** Install `h5py` and choose a new output directory. The [validator](scripts/validate_automatic.py) runs each task headlessly and saves logs, JSON reports and 30 Hz HDF5 trajectories.

```bash
python scripts/validate_automatic.py --output outputs/three_tasks
```

Add `--strict` to compare phase timing and measured trajectories against the original runs. Results can vary across hardware and solver versions. [Reference checks](docs/automatic_checks.json) · [Experiment guide](docs/12_automatic.md#english-quick-start) · [Use a source checkout](docs/05_assets.md#source-checkout)

[Scenes](docs/06_interactive_scene.md) · [GelSight](docs/07_gelsight.md) · [RMPflow](docs/08_rmpflow.md) · [VR](docs/09_vr.md) · [Recording](docs/10_recording.md) · [Validation](docs/11_validation.md)

## Sensor replay

**[Download the source and replay ZIP](https://github.com/rui325666/Mobile-Bimanual-Manipulation/archive/refs/heads/main.zip), extract it and open `replay/index.html` in a browser.** The player runs offline with JavaScript and H.264 video support. It reads the bundled recordings and traces directly. You can leave Isaac Sim, ROS 2 and the headset switched off.

1. Select **Bin transfer** and jump to **Rim contact**. Compare the left and right fingertip images.
2. Choose **Gripper angle**. Scrub from 24 to 30 seconds, then switch to **Wrist force** at the same frame.
3. Jump to **Release** and check whether the bin stays on the destination shelf as the grippers open.

The time marks belong to the sensor replay. The multi-view videos above use separate exports.

| Task | Accepted demonstrations | Recorded frames | Replay one episode | Task diagram |
| --- | ---: | ---: | --- | --- |
| Door traversal | 100 | 91,936 | [22.1 s](replay/media/door-sensors.mp4) | [Handoff and passage](img/scenes/task-1.png) |
| Bin transfer | 120 | 458,355 | [122.2 s](replay/media/warehouse-sensors.mp4) | [Shelf layout and path](img/scenes/task-2.png) |
| Dishwasher unloading | 100 | 323,100 | [107.7 s](replay/media/kitchen-sensors.mp4) | [Rack and plate](img/scenes/task-3.png) |
| **Total** | **320** | **873,391** | **30 Hz** | [Dataset counts](replay/data/dataset.csv) |

Each replay aligns three camera views and four simulated GelSight images with both wrist readings, gripper angles, arm joints and lift height. The wrist curves show the magnitude of reaction forces or torques, including gravity and inertia. PhysX reports the four pad contact forces separately.

## System

[![From VR demonstrations and synchronized observations through policy training to closed-loop evaluation](replay/media/system.png)](replay/media/system.png)

**Demonstrations.** An operator used VR controllers to show key motions. ROS 2 relayed hand targets to two RMPflow controllers. Separate commands drove the grippers, mobile base and lift. A coding agent helped turn the reference movements into task programs. We reviewed the replays and varied the starting poses to collect the demonstrations.

**Recording.** The physics step was 1/60 s. Every second step, the recorder paired the images and a 53-value state with a 20-value command. Each command specifies two tool poses, two gripper targets, base velocity and lift height. The task instruction stays fixed within an episode.

**Policy execution.** We fine-tuned each vision-language-action policy separately for each task. At each update, the robot executed the first part of a predicted action sequence, then observed the scene again. The diagram shows the bin-transfer input configuration. For door traversal, the touch policy used fingertip history from the right hand only.

## Results

Opening the door leaves a second challenge. One arm has to keep pushing while the base clears the frame. ForceVLA and LingBot-VLA + Touch each completed the handoff 16 times. In those trials the robot then cleared the frame eight times with ForceVLA and twelve with LingBot-VLA + Touch.

| Policy | Door traversal | Bin transfer | Dishwasher unloading |
| --- | ---: | ---: | ---: |
| π₀.₅ | 4/20 (20%) | 3/20 (15%) | 1/20 (5%) |
| ForceVLA | 8/20 (40%) | 5/20 (25%) | **2/20 (10%)** |
| LingBot-VLA + Touch | **12/20 (60%)** | **6/20 (30%)** | **2/20 (10%)** |

*Reported in Chapter 7 of the master’s thesis (v17). Counts follow the reported tables. The recording archive covers separate runs. [Read the provenance notes](docs/03_evaluation.md#evidence) · [Completion CSV](replay/data/trials.csv) · [Stages CSV](replay/data/stages.csv)*

All three policies received wrist force and torque. They also differed in pretraining, input representation and action decoding. These results compare complete policies and cannot isolate the contribution of fingertip sensing.

## Policy recordings

Follow a link to view or download the corresponding MP4. The checkpoints and starting conditions vary. The kitchen clips share the moment when the plate first touches the counter, three seconds into each clip.

| Task | π₀.₅ | ForceVLA | LingBot-VLA + Touch |
| --- | --- | --- | --- |
| Door | [Timed out](replay/media/policies/door-pi05.mp4) | [Cleared the frame](replay/media/passage.mp4) | [Cleared the frame](replay/media/policies/door-touch.mp4) |
| Bin | [Missed the rim](replay/media/policies/warehouse-pi05.mp4) | [Placed the bin](replay/media/policies/warehouse-force.mp4) | [Dropped the bin](replay/media/policies/warehouse-touch.mp4) |
| Plate | [Release · 40k](replay/media/policies/kitchen-pi05.mp4) | [Release · 40k](replay/media/policies/kitchen-force.mp4) | [Release · 60k](replay/media/policies/kitchen-touch.mp4) |

**Did the object move after the robot tried again?** In the [bin comparison](replay/media/retry.mp4), one robot opens its grippers for a second attempt. The bin stays on the shelf. In the [rack comparison](replay/media/rack.mp4), the same policy moves the rack at most 22 mm in one trial and more than 240 mm in another. A renewed movement, effective contact and task completion are distinct events.

[Recording guide](docs/recordings.md) · [Offline setup](docs/04_environment_setup.md)

## Documentation and release scope

| Question | Guide |
| --- | --- |
| How did the two arms follow operator targets? | [01 · Teleoperation and recording](docs/01_teleoperation.md) |
| How do the tactile images line up with wrist and joint readings? | [02 · Data pipeline](docs/02_data_pipeline.md) |
| Which stages count toward success? | [03 · Evaluation](docs/03_evaluation.md) |
| How can I play and verify the download? | [04 · Offline setup](docs/04_environment_setup.md) |

`docs/` holds the guides and recording index. `img/` contains the animations and task diagrams. `replay/` contains the offline website, 20 videos, three synchronized demonstrations and the CSV tables. See the [file index](code_structure.md) for the code behind each view.

The collection contains 320 demonstrations. The offline player includes one synchronized example per task. The full training set and policy weights are separate.
