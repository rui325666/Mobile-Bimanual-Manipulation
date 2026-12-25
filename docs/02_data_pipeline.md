# 02 · Data pipeline

[Home](../README.md) · [中文](#中文) · [File index](../code_structure.md) · [Next · Evaluation](03_evaluation.md)

The [dataset table](../replay/data/dataset.csv) describes 320 accepted demonstrations. This release includes **three synchronized examples**, one per task. Each example pairs a seven-view H.264 video with a JavaScript file containing its measurements. The camera row runs from head to left wrist to right wrist. The four simulated GelSight pads below follow the order in the table.

| Field | Values per frame | Order and units · 顺序与单位 |
| --- | ---: | --- |
| `force` | 2 | Left / right wrist force magnitude · 左右腕合力，N |
| `torque` | 2 | Left / right wrist torque magnitude · 左右腕合力矩，N·m |
| `grip` | 2 | Left / right gripper angle · 左右夹爪关节角，rad |
| `arm` | 14 | Left J1–J7, right J1–J7 · 左臂在前，rad |
| `fingers` | 4 | Left L, left R, right L, right R · 左手两指、右手两指，N |
| `lift` | 1 | Lift height · 升降柱高度，m |

The exporter reduces each three-axis wrist measurement to its Euclidean norm. Gravity and inertia contribute to these readings. The four contact forces come from PhysX. The traces preserve selected measurements rounded to four decimal places. They omit other state fields and the original action sequence.

At 30 Hz, zero-based frame 758 corresponds to 758 / 30 ≈ 25.27 s. Compare [the warehouse trace](../replay/data/warehouse.js) and [the warehouse video](../replay/media/warehouse-sensors.mp4) at that index. The player reads local scripts directly, so no web server is required.

## Optional export

[export_replay.py](../replay/tools/export_replay.py) expects one compatible LeRobot v2.1 episode with 30 Hz timestamps, the project’s state field names, three 256 × 256 camera streams and four embedded PNG fields. Supply your own source directory with `meta/info.json`, `data/chunk-000/episode_000000.parquet` and `videos/chunk-000/`. Use Python 3.10+, NumPy, PyArrow, FFmpeg with AV1 decoding and libx264, and ffprobe.

```bash
python3 replay/tools/export_replay.py warehouse /path/to/episode --output exported
```

Use a separate output folder to preserve the bundled examples. The exporter writes `exported/data/warehouse.js` and `exported/media/warehouse-sensors.mp4`. The browser’s chapter markers refer to the original recordings.

## 中文

[示教统计](../replay/data/dataset.csv)覆盖 320 条验收入库的示教。包里每个场景各有一组视频和信号，合计 3 条。上排是头部、左腕和右腕相机，下排是四块仿真 GelSight 指垫。信号文件只保存表中列出的测量值，保留四位小数。原始 53 维状态和 20 维动作没有完整随包提供。

左右腕的三轴分量分别取向量模长，重力和惯性都会影响读数。四块指垫的接触力由 PhysX 单独提供。帧号从 0 开始，搬箱第 758 帧对应约 25.27 秒。打开回放点「夹住箱沿」，即可同时看这一帧的视频与读数。

只查看录像无需 Python。重新导出需要另备符合该项目字段定义的单回合 LeRobot v2.1 源数据和上述依赖。示例命令把结果写入单独的 `exported/`，避免覆盖已有回放。换用其他示教时，也要按新的时间轴更新章节标记。

[下一篇 · 评测方法](03_evaluation.md#中文)
