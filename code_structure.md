# Repository guide · 文件索引

[English](README.md) · [中文](README.zh-CN.md) · [Recordings · 录像](docs/recordings.md) · [Offline setup · 离线回放](docs/04_environment_setup.md)

## From a recorded episode to a frame on screen

```text
Single 30 Hz LeRobot episode (external)
    │
    └── replay/tools/export_replay.py
        ├── three RGB views + four GelSight views → replay/media/<task>-sensors.mp4
        └── wrist, finger, arm and lift readings  → replay/data/<task>.js
                                                       │
                                  replay/index.html + replay/app.js
                                                       │
                                 video frame i ↔ signal sample i

Thesis tables → replay/data/*.csv         Archived policy runs → replay/media/
```

离线查看从 `replay/zh.html` 开始。每个任务有一段七画面视频和一个信号文件，靠同一帧编号对齐。论文统计与历史策略录像分别提供，不能从入选片段反推成功率。

## Where to start · 从哪里读

| Step | File | What to look for · 阅读重点 |
| --- | --- | --- |
| 01 | [Teleoperation](docs/01_teleoperation.md) | VR, ROS 2, RMPflow and recording · 目标如何送到两条机械臂 |
| 02 | [Data pipeline](docs/02_data_pipeline.md) | LeRobot export and signal units · 七路图像与信号如何同步 |
| 03 | [Evaluation](docs/03_evaluation.md) | Stage definitions and evidence · 如何区分阶段与整项成功 |
| 04 | [Offline setup](docs/04_environment_setup.md) | Download and controls · 离线打开、逐帧查看与校验 |

## Implementation · 代码入口

| File | Entry points |
| --- | --- |
| [replay/index.html](replay/index.html) · [中文入口](replay/zh.html) | The HTML loads the three local signal files before the player. 下载后在本地浏览器打开。 |
| [replay/app.js](replay/app.js) | `loadTask` pairs a trace and video. `jump` seeks to a sample. `onVideoFrame` and `renderFrame` update the plot and readings. 按这个顺序读回放链路。 |
| [replay/app.js](replay/app.js) | `stats`, `showTotals` and `showStages` render the reported counts. `loadClips` selects three archived policy clips. 页面内置统计，CSV 供下载。 |
| [replay/style.css](replay/style.css) | Responsive video, plot and comparison layouts · 录像、曲线与移动端布局 |
| [replay/tools/export_replay.py](replay/tools/export_replay.py) | `main` converts a compatible source episode · 单回合数据导出 |
| [test_dataset.py](test_dataset.py) | `check_tables`, `check_trace`, `check_media` · 检查汇总表、样例维度与媒体文件 |

## Task files · 按场景查找

| Task key | Motion plan | Finger pads | Video | Trace |
| --- | --- | --- | --- | --- |
| `door` | [开门通行](img/scenes/task-1.png) | [Handle](img/scenes/door-touch.png) | [663 frames](replay/media/door-sensors.mp4) | [door.js](replay/data/door.js) |
| `warehouse` | [跨架搬箱](img/scenes/task-2.png) | [Bin rim](img/scenes/warehouse-touch.png) | [3,665 frames](replay/media/warehouse-sensors.mp4) | [warehouse.js](replay/data/warehouse.js) |
| `kitchen` | [洗碗机取盘](img/scenes/task-3.png) | [Rack](img/scenes/kitchen-touch.png) | [3,231 frames](replay/media/kitchen-sensors.mp4) | [kitchen.js](replay/data/kitchen.js) |

The guide numbering, separate image directory and root file index follow the organization of [HumanoidArena](https://github.com/RL2-humanoid-VLA/HumanoidArena). The player runs independently.

## Isaac Lab assets · 场景资产

The [asset guide](docs/05_assets.md) covers a supplied local pack and rebuilding from matching originals. Get the USD assets in the [complete runtime](https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/tag/v2.1.0). 源码 ZIP 包含回放和代码，运行仿真请下载完整运行包。

| Step | Source | Purpose · 用途 |
| --- | --- | --- |
| 1 | [Input map](isaaclab_fr3_duo/asset_sources/sources.example.json) · [File list](isaaclab_fr3_duo/asset_sources/vendor_manifest.json) | Match local sources by SHA-256 · 定位与校验本地原件 |
| 2 | [Assembly](scripts/prepare_assets.py) · [Overlays](isaaclab_fr3_duo/asset_sources/overlays) | Rebuild relative references, register the four pads and prepare the gate contacts · 相对引用、指垫对齐、门的碰撞设置 |
| 3 | [Dependency checks](scripts/check_assets.py) · [Physics checks](scripts/scene_contract.py) | Walk local USD and MDL dependencies, validate joint targets and task objects · 检查图层、材质、主从关节与任务物体 |
| 4 | [Launcher](run.sh) · [Isaac Lab viewer](isaaclab_fr3_duo/view_stage.py) | Open the stage in Isaac Lab and step physics at 60 Hz · 打开场景并推进物理仿真 |

The raw overlays are assembly inputs. Open the resulting root layers in the installed pack. 初次装配前，请勿直接打开 `asset_sources/overlays/` 中的草稿层。安装目录是 `isaaclab_fr3_duo/assets/`。

## Live runtime · 实时仿真

| Source | What to look for · 阅读重点 |
|---|---|
| [Entry](isaaclab_fr3_duo/launch.py) · [Walkthrough](docs/06_interactive_scene.md) | AppLauncher, CLI and scene selection · 启动与参数 |
| [Automatic](isaaclab_fr3_duo/automatic) · [Guide](docs/12_automatic.md) · [Validation](scripts/validate_automatic.py) | Full door, shelf and plate experiments · 三个自动实验与历史对照 |
| [Scenes](isaaclab_fr3_duo/scenes) · [Demos](isaaclab_fr3_duo/demos) · [Loop](isaaclab_fr3_duo/runtime.py) | InteractiveSceneCfg, motion profiles and physics · 关节动作与仿真步进 |
| [Optics](docs/07_gelsight.md) · [Arms](docs/08_rmpflow.md) · [Commands](docs/09_vr.md) | Four pads, two arms and a mobile base · 触觉、手柄与底盘 |
| [Data](docs/10_recording.md) · [Validation](docs/11_validation.md) | 30 Hz HDF5 and test suite · 录制与复现 |
