# Experiment recordings · 实验录像

[English overview](../README.md) · [中文首页](../README.zh-CN.md) · [Playback guide](04_environment_setup.md) · [并排播放指南](04_environment_setup.md#中文)

All recordings show the simulated Mobile FR3 Duo. The three loops below show demonstrations at edited speeds. Open a task diagram to see the order of motions and the path of the base.

以下为仿真录像。三张动图是加速示教，点击动图可查看或下载多视角录像。任务图标出了动作顺序和底盘路径。

| Door traversal · 开门 | Bin transfer · 搬箱 | Dishwasher · 取盘 |
|:---:|:---:|:---:|
| [![Door demonstration](../img/readme/door.gif)](../replay/media/door.mp4) | [![Bin demonstration](../img/readme/warehouse.gif)](../replay/media/warehouse.mp4) | [![Dishwasher demonstration](../img/readme/kitchen.gif)](../replay/media/kitchen.mp4) |
| [Task diagram](../img/scenes/task-1.png) · [指垫特写](../img/scenes/door-touch.png) | [Task diagram](../img/scenes/task-2.png) · [指垫特写](../img/scenes/warehouse-touch.png) | [Task diagram](../img/scenes/task-3.png) · [指垫特写](../img/scenes/kitchen-touch.png) |

## Sensor recordings · 同步示教

| Task | Camera and fingertip video | Frames at 30 Hz | Where to look |
| --- | --- | ---: | --- |
| Door | [Seven views](../replay/media/door-sensors.mp4) | 663 | Frame 242 · right hand on the handle |
| Bin | [Seven views](../replay/media/warehouse-sensors.mp4) | 3,665 | Frame 758 · fingers meeting the rim |
| Dishwasher | [Seven views](../replay/media/kitchen-sensors.mp4) | 3,231 | Frame 1,260 · left hand on the rack |

The [offline player](04_environment_setup.md) pairs each video with a frame-indexed signal file. Frame indices start at zero. The upper row shows the head camera and left and right wrists. The lower row shows the two pads of the left hand followed by those of the right hand. The [export utility](../replay/tools/export_replay.py) describes how each preview was assembled from a single-episode LeRobot export.

回放按帧索引同步，第一帧编号为零。上排依次为头部、左腕与右腕相机，下排依次为左手的两块指垫和右手的两块指垫。示教样例与首页外部视角的时间轴独立。

## Archived policy runs · 自主策略实录

The links open individual MP4 files. Step counts identify training checkpoints. The clips start at different moments. See the [playback guide](04_environment_setup.md) to watch all three side by side.

| Task | π₀.₅ | ForceVLA | LingBot-VLA + Touch |
| --- | --- | --- | --- |
| Door | [30k · timeout](../replay/media/policies/door-pi05.mp4) | [30k · passage](../replay/media/passage.mp4) | [35k + 5k · passage](../replay/media/policies/door-touch.mp4) |
| Bin | [60k · missed grasp](../replay/media/policies/warehouse-pi05.mp4) | [60k · placed](../replay/media/policies/warehouse-force.mp4) | [60k · dropped](../replay/media/policies/warehouse-touch.mp4) |
| Plate | [40k · trial 13](../replay/media/policies/kitchen-pi05.mp4) | [40k · trial 03](../replay/media/policies/kitchen-force.mp4) | [60k · trial 02](../replay/media/policies/kitchen-touch.mp4) |

The plate excerpts are 4.6 seconds long. Each plate touches the counter at 3.0 seconds. The π₀.₅ and LingBot runs started with the dishwasher door open. These excerpts show release timing only.

厨房三段均以触台时刻对齐，前 3 秒看机器人如何接近台面，后 1.6 秒看它如何松爪。π₀.₅ 和 LingBot 两组从预开门状态开始。不能据此判断完整取盘任务是否完成。

### When contact changes · 接触变化

- [Grasp retry · 空抓后重试](../replay/media/retry.mp4) — ForceVLA reopens and closes the fingers again. The bin stays on the shelf. The other policy maintains its closing command.
- [Rack handle · 拉篮把手](../replay/media/rack.mp4) — In two LingBot-VLA + Touch runs, the rack travels at most 22 mm and over 240 mm, respectively. Check the position of the rack after the fingers touch.

[Evaluation and provenance · 评测与来源](03_evaluation.md#evidence) · [Sensor channels · 信号通道](02_data_pipeline.md)
