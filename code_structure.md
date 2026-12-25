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
